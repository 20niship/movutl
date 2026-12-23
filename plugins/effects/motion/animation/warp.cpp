// 画像内の変形: 衝撃波・ケンバーンズ・スクロール
#include "canvas.hpp"

namespace anim {
namespace {

bool shockwave(void*, FilterInData* f, const Prop& p) {
  float t              = fx::time_sec(f) - num(p, "delay", 0);
  const float interval = num(p, "interval", 1.5f);
  if(t < 0) return true;
  if(interval > 0) t = std::fmod(t, interval);
  const float R = t * num(p, "speed", 500), W = std::max(num(p, "width", 120), 1.0f);
  const float S = num(p, "strength", 40) * std::exp(-t * num(p, "decay", 1));
  if(std::abs(S) < 0.1f) return true;
  const cv::Mat src = premultiply(fx::view(f->img));
  const int pad     = flag(p, "expand", true) ? (int)std::ceil(std::min(std::abs(S), 500.0f)) : 0;
  const int w = src.cols + 2 * pad, h = src.rows + 2 * pad;
  const float cx = w / 2.0f + num(p, "center_x", 0) / 100 * src.cols, cy = h / 2.0f + num(p, "center_y", 0) / 100 * src.rows;
  const float light = num(p, "light", 30) / 100;
  cv::Mat mx(h, w, CV_32FC1), my(h, w, CV_32FC1), ring(h, w, CV_32FC1);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < h; y++) {
    for(int x = 0; x < w; x++) {
      const float ux = x + 0.5f - cx, uy = y + 0.5f - cy;
      const float d = std::sqrt(ux * ux + uy * uy), q = (d - R) / W * 2;
      float off = 0, k = 0;
      if(std::abs(q) < 1 && d > 0.5f) {
        off = S * std::sin(PI * q) / d;
        k   = 0.5f + 0.5f * std::cos(PI * q);
      }
      mx.at<float>(y, x)   = x - pad - ux * off;
      my.at<float>(y, x)   = y - pad - uy * off;
      ring.at<float>(y, x) = k;
    }
  }
  cv::Mat out;
  cv::remap(src, out, mx, my, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0, 0));
  if(light > 0) {
#pragma omp parallel for schedule(static)
    for(int y = 0; y < h; y++) {
      auto* row = out.ptr<cv::Vec4b>(y);
      for(int x = 0; x < w; x++) {
        const float k = ring.at<float>(y, x) * light;
        if(k > 0)
          for(int i = 0; i < 3; i++) row[x][i] = (uint8_t)(row[x][i] + (row[x][3] - row[x][i]) * std::min(k, 1.0f));
      }
    }
  }
  store(f->img, out);
  return true;
}

bool ken_burns(void*, FilterInData* f, const Prop& p) {
  float dur = num(p, "duration", 0);
  if(dur <= 0) dur = clip_sec(f) > 0 ? clip_sec(f) : 4.0f;
  const float e     = ease(sel(p, "ease", 1), fx::time_sec(f) / dur);
  auto mix          = [&](const char* a, float da, const char* b, float db) { return num(p, a, da) * (1 - e) + num(p, b, db) * e; };
  const float zoom  = std::max(mix("start_scale", 110, "end_scale", 140), 1.0f) / 100;
  const cv::Mat src = fx::view(f->img).clone();
  const float w = (float)src.cols, h = (float)src.rows;
  const float fx0 = w / 2 + mix("start_x", -5, "end_x", 5) / 100 * w - 0.5f, fy0 = h / 2 + mix("start_y", 0, "end_y", -3) / 100 * h - 0.5f; // 画面中央に写す元画像の点
  const cv::Matx23f m(zoom, 0, (w / 2 - 0.5f) - zoom * fx0, 0, zoom, (h / 2 - 0.5f) - zoom * fy0);
  cv::Mat dst = fx::view(f->img);
  cv::warpAffine(src, dst, m, src.size(), cv::INTER_CUBIC, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0, 0));
  if(zoom < 1 || std::abs(mix("start_x", -5, "end_x", 5)) > 0) f->img->has_alpha = true;
  return true;
}

bool scroll(void*, FilterInData* f, const Prop& p) {
  const float t = fx::time_sec(f);
  const int gx = std::clamp((int)num(p, "gap_x", 0), 0, 8192), gy = std::clamp((int)num(p, "gap_y", 0), 0, 8192);
  const cv::Mat src = fx::view(f->img).clone();
  const int W = src.cols + gx, H = src.rows + gy;
  auto wrap    = [](float v, int n) { return (int)(((long long)std::llround(std::fmod(v, (float)n)) % n + n) % n); };
  const int ox = wrap(num(p, "offset_x", 0) + num(p, "speed_x", 200) * t, W), oy = wrap(num(p, "offset_y", 0) + num(p, "speed_y", 0) * t, H);
  if(ox == 0 && oy == 0) return true;
  cv::Mat dst = fx::view(f->img);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < src.rows; y++) {
    const int sy = (y - oy + H) % H;
    auto* d      = dst.ptr<cv::Vec4b>(y);
    for(int x = 0; x < src.cols; x++) {
      const int sx = (x - ox + W) % W;
      d[x]         = sx < src.cols && sy < src.rows ? src.ptr<cv::Vec4b>(sy)[sx] : cv::Vec4b(0, 0, 0, 0);
    }
  }
  if(gx || gy) f->img->has_alpha = true;
  return true;
}

} // namespace

void register_warp(mu::ABIContext* abi) {
  using fx::check;
  using fx::choice;
  using fx::num;
  add(abi, "衝撃波", "輪が広がりながら画像を歪ませる",
      {num("speed", "広がる速さ(px/秒)", 500, 0, 10000), num("width", "輪の太さ(px)", 120, 1, 2000), num("strength", "歪み(px)", 40, -500, 500), num("decay", "減衰", 1, 0, 30, 0.1f), num("light", "輪の明るさ(%)", 30, 0, 100), num("interval", "繰り返し(秒)", 1.5f, 0, 60, 0.05f),
       num("delay", "開始の遅れ(秒)", 0, 0, 60, 0.01f), num("center_x", "中心X(%)", 0, -200, 200), num("center_y", "中心Y(%)", 0, -200, 200), check("expand", "はみ出しを許す", true)},
      &shockwave);
  add(abi, "ケンバーンズ", "静止画をゆっくり寄り引き・移動する",
      {num("start_scale", "開始の拡大(%)", 110, 10, 1000), num("end_scale", "終了の拡大(%)", 140, 10, 1000), num("start_x", "開始の中心X(%)", -5, -100, 100), num("start_y", "開始の中心Y(%)", 0, -100, 100), num("end_x", "終了の中心X(%)", 5, -100, 100), num("end_y", "終了の中心Y(%)", -3, -100, 100),
       num("duration", "時間(秒, 0=全体)", 0, 0, 600, 0.05f), choice("ease", "緩急", 1, ANIM_EASE_ITEMS)},
      &ken_burns);
  add(
    abi, "スクロール", "画像を流し続けて端でつなぐ",
    {num("speed_x", "横の速さ(px/秒)", 200, -5000, 5000), num("speed_y", "縦の速さ(px/秒)", 0, -5000, 5000), num("offset_x", "横のずらし(px)", 0, -10000, 10000), num("offset_y", "縦のずらし(px)", 0, -10000, 10000), num("gap_x", "横の間隔(px)", 0, 0, 8192), num("gap_y", "縦の間隔(px)", 0, 0, 8192)},
    &scroll);
}

} // namespace anim
