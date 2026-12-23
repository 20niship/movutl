// ノイズ・汚れ
#include "blur_util.hpp"

namespace blur {
namespace {

using cutil::Prop;
using mu::FilterInData;

bool proc_rgb_noise(void*, FilterInData* f, const Prop& p) {
  const float hue = fx::get(p, "hue", 20) / 100.0f, light = fx::get(p, "light", 20) / 100.0f;
  const float sat = fx::get(p, "sat", 0) / 100.0f, alpha = fx::get(p, "alpha", 0) / 100.0f;
  const int seed = fx::get_check(p, "animate", true) ? f->frame : 0;
  Mat m          = fx::view(f->img), rgb, hls;
  cv::cvtColor(m, rgb, cv::COLOR_RGBA2RGB);
  cv::cvtColor(rgb, hls, cv::COLOR_RGB2HLS_FULL);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* h = hls.ptr<cv::Vec3b>(y);
    for(int x = 0; x < m.cols; x++) {
      auto n  = [&](int k) { return fx::hash01(x, y, seed * 4 + k) * 2 - 1; };
      h[x][0] = (uint8_t)((int)std::lround(h[x][0] + n(0) * hue * 128) & 255);
      h[x][1] = cv::saturate_cast<uint8_t>(h[x][1] + n(1) * light * 128);
      h[x][2] = cv::saturate_cast<uint8_t>(h[x][2] + n(2) * sat * 255);
    }
  }
  cv::cvtColor(hls, rgb, cv::COLOR_HLS2RGB_FULL);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* d       = m.ptr<cv::Vec4b>(y);
    const auto* s = rgb.ptr<cv::Vec3b>(y);
    for(int x = 0; x < m.cols; x++) {
      for(int c = 0; c < 3; c++) d[x][c] = s[x][c];
      if(alpha > 0) d[x][3] = cv::saturate_cast<uint8_t>(d[x][3] * (1 - alpha * fx::hash01(x, y, seed * 4 + 3)));
    }
  }
  return true;
}

bool proc_dust(void*, FilterInData* f, const Prop& p) {
  const float amount = std::clamp(fx::get(p, "amount", 40), 0.0f, 500.0f);
  const float size   = std::clamp(fx::get(p, "size", 4), 0.5f, 50.0f);
  const float speed  = std::clamp(fx::get(p, "speed", 100) / 100.0f, 0.0f, 10.0f);
  const int mode     = fx::get_choice(p, "mode", 0); // 傷を加える|小さな傷を除く
  Mat m              = fx::view(f->img);
  if(mode == 1) {
    const int n = std::clamp((int)size, 1, 10) * 2 + 1;
    Mat med, diff, gray;
    cv::medianBlur(m, med, n);
    cv::absdiff(m, med, diff);
    cv::cvtColor(diff, gray, cv::COLOR_RGBA2GRAY);
    med.copyTo(m, gray > std::max(2.0f, 100.0f - amount));
    return true;
  }
  const int tick = (int)std::floor(fx::time_sec(f) * 24 * speed);
  const float w = (float)m.cols, h = (float)m.rows, unit = w / 1280.0f;
  Mat layer(m.size(), CV_8UC1, cv::Scalar(128));
  const int count = (int)amount;
  for(int i = 0; i < count; i++) {
    auto rnd        = [&](int k) { return fx::hash01(i, tick, k); };
    const int shade = rnd(0) < 0.5f ? 10 : 245;
    const cv::Point pos((int)(rnd(1) * w), (int)(rnd(2) * h));
    if(i % 8 == 0) { // 縦の引っかき傷
      const int len = (int)(h * (0.2f + 0.8f * rnd(3)));
      cv::line(layer, pos, {pos.x + (int)((rnd(4) - 0.5f) * 20 * unit), pos.y + len}, shade, std::max(1, (int)(size * unit / 3)), cv::LINE_AA);
    } else if(i % 8 == 1) { // 糸くず
      cv::Point q = pos;
      for(int s = 0; s < 6; s++) {
        const cv::Point n(q.x + (int)((fx::hash01(i, s, tick + 5) - 0.5f) * size * 8 * unit), q.y + (int)((fx::hash01(i, s, tick + 6) - 0.5f) * size * 8 * unit));
        cv::line(layer, q, n, shade, std::max(1, (int)(unit)), cv::LINE_AA);
        q = n;
      }
    } else { // 粒
      cv::ellipse(layer, pos, {std::max(1, (int)(size * unit * rnd(3))), std::max(1, (int)(size * unit * rnd(4)))}, rnd(5) * 180, 0, 360, shade, -1, cv::LINE_AA);
    }
  }
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* d          = m.ptr<cv::Vec4b>(y);
    const uint8_t* l = layer.ptr<uint8_t>(y);
    for(int x = 0; x < m.cols; x++) {
      if(l[x] == 128) continue;
      const float a = std::abs(l[x] - 128) / 118.0f;
      const int to  = l[x] > 128 ? 255 : 0;
      for(int c = 0; c < 3; c++) d[x][c] = cv::saturate_cast<uint8_t>(d[x][c] + (to - d[x][c]) * std::min(1.0f, a) * 0.85f);
    }
  }
  return true;
}

bool proc_alpha_noise(void*, FilterInData* f, const Prop& p) {
  const float amount = std::clamp(fx::get(p, "amount", 60) / 100.0f, 0.0f, 1.0f);
  const int type     = fx::get_choice(p, "type", 0); // ランダム|ディザ|走査線
  const int size     = std::clamp((int)fx::get(p, "size", 3), 1, 256);
  const int tick     = fx::get_check(p, "animate", false) ? f->frame : 0;
  Mat m              = fx::view(f->img);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* d = m.ptr<cv::Vec4b>(y);
    for(int x = 0; x < m.cols; x++) {
      const int bx = x / size, by = y / size;
      float n;
      if(type == 1)
        n = (bx + by + tick) & 1;
      else if(type == 2)
        n = (by + tick) & 1;
      else
        n = fx::hash01(bx, by, tick);
      d[x][3] = cv::saturate_cast<uint8_t>(d[x][3] * (1 - amount * n));
    }
  }
  return true;
}

bool proc_lens_dirt(void*, FilterInData* f, const Prop& p) {
  const float amount = std::max(0.0f, fx::get(p, "amount", 120) / 100.0f);
  const float scale  = std::clamp(fx::get(p, "scale", 100) / 100.0f, 0.1f, 8.0f);
  const float th     = std::clamp(fx::get(p, "threshold", 50) / 100.0f, 0.0f, 0.999f);
  Mat m              = fx::view(f->img);
  // 汚れの模様(1/2解像度で描いてぼかす)
  const cv::Size half(std::max(1, m.cols / 2), std::max(1, m.rows / 2));
  Mat dirt(half, CV_8UC1, cv::Scalar(20));
  const float unit = half.width / 640.0f * scale;
  const int count  = std::clamp((int)(180 / (scale * scale)), 8, 600);
  for(int i = 0; i < count; i++) {
    const cv::Point pos((int)(fx::hash01(i, 0, 41) * half.width), (int)(fx::hash01(i, 1, 41) * half.height));
    const float u      = fx::hash01(i, 2, 41);
    const int r        = std::max(1, (int)((3 + 28 * u * u) * unit));
    const int v        = 70 + (int)(160 * fx::hash01(i, 3, 41));
    Mat one            = Mat::zeros(half, CV_8UC1);
    const cv::Rect box = cv::Rect(pos.x - r - 1, pos.y - r - 1, 2 * r + 3, 2 * r + 3) & cv::Rect({0, 0}, half);
    if(box.empty()) continue;
    cv::circle(one, pos, r, v, i % 3 ? -1 : std::max(1, r / 6), cv::LINE_AA);
    Mat dst = dirt(box);
    cv::max(dst, one(box), dst);
  }
  cv::GaussianBlur(dirt, dirt, {0, 0}, std::max(0.5f, 1.5f * unit));
  // 明部の光(1/8解像度で大きくぼかす)
  Mat light, glow;
  cv::resize(m, light, cv::Size(std::max(1, m.cols / 8), std::max(1, m.rows / 8)), 0, 0, cv::INTER_AREA);
  light.convertTo(light, CV_32F, 1.0 / 255);
  for(int y = 0; y < light.rows; y++) {
    auto* d = light.ptr<cv::Vec4f>(y);
    for(int x = 0; x < light.cols; x++) {
      const float w = std::clamp((luma(d[x][0], d[x][1], d[x][2]) - th) / (1 - th), 0.0f, 1.0f) * d[x][3];
      d[x]          = {d[x][0] * w, d[x][1] * w, d[x][2] * w, d[x][3]};
    }
  }
  cv::GaussianBlur(light, light, {0, 0}, 7);
  cv::resize(light, glow, m.size(), 0, 0, cv::INTER_LINEAR);
  cv::resize(dirt, dirt, m.size(), 0, 0, cv::INTER_LINEAR);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* d          = m.ptr<cv::Vec4b>(y);
    const auto* g    = glow.ptr<cv::Vec4f>(y);
    const uint8_t* t = dirt.ptr<uint8_t>(y);
    for(int x = 0; x < m.cols; x++)
      for(int c = 0; c < 3; c++) {
        const float add = std::min(1.0f, g[x][c] * amount * (0.3f + t[x] / 255.0f * 3.0f));
        d[x][c]         = cv::saturate_cast<uint8_t>(d[x][c] + (255 - d[x][c]) * add);
      }
  }
  return true;
}

} // namespace

void register_texture(mu::ABIContext* abi) {
  fx::add(abi, 0x21500, "RGB/HLSノイズ", "色相・明度・彩度・不透明度ごとにノイズを加える", {fx::num("hue", "色相", 20, 0, 100), fx::num("light", "明度", 20, 0, 100), fx::num("sat", "彩度", 0, 0, 100), fx::num("alpha", "不透明度", 0, 0, 100), fx::check("animate", "毎フレーム変化", true)},
          &proc_rgb_noise);
  fx::add(abi, 0x21501, "ゴミと傷", "フィルムの傷やゴミを加える/小さな傷を除く", {fx::num("amount", "量", 40, 0, 500), fx::num("size", "大きさ", 4, 0.5f, 50, 0.2f), fx::num("speed", "変化の速さ(%)", 100, 0, 1000), fx::choice("mode", "動作", 0, "傷を加える|小さな傷を除く")}, &proc_dust);
  fx::add(abi, 0x21502, "アルファノイズ", "不透明度にノイズを加えてざらつかせる", {fx::num("amount", "量", 60, 0, 100), fx::choice("type", "種類", 0, "ランダム|市松ディザ|走査線"), fx::num("size", "粒の大きさ", 3, 1, 256, 0.2f), fx::check("animate", "毎フレーム変化", false)}, &proc_alpha_noise);
  fx::add(abi, 0x21503, "レンズの汚れ", "明部に反応してレンズの汚れが浮かぶ", {fx::num("amount", "強さ", 120, 0, 1000), fx::num("scale", "汚れの大きさ", 100, 10, 800), fx::num("threshold", "反応する明るさ", 50, 0, 100)}, &proc_lens_dirt);
}

} // namespace blur
