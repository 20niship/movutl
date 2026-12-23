// 屈折する物体を通した見え方: 水滴、ガラス、プリズム
#include "distort.hpp"

namespace distort {
namespace {

bool water_drop(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int count = std::clamp((int)fx::get(p, "count", 40), 0, 400), seed = (int)fx::get(p, "seed", 1);
  const float size = std::max(1.0f, fx::get(p, "size", 45)), refr = fx::get(p, "refraction", 60) / 100;
  const cv::Mat src = fx::view(f->img).clone();
  cv::Mat dst       = fx::view(f->img);
  for(int k = 0; k < count; k++) {
    const float r  = size * (0.3f + 0.7f * fx::hash01(k, 2, seed));
    const float cx = fx::hash01(k, 0, seed) * dst.cols, cy = fx::hash01(k, 1, seed) * dst.rows;
    const int x0 = std::max(0, (int)(cx - r)), x1 = std::min(dst.cols, (int)(cx + r) + 2);
    const int y0 = std::max(0, (int)(cy - r)), y1 = std::min(dst.rows, (int)(cy + r) + 2);
    for(int y = y0; y < y1; y++)
      for(int x = x0; x < x1; x++) {
        const float u = (x + 0.5f - cx) / r, v = (y + 0.5f - cy) / r, d = std::hypot(u, v);
        if(d >= 1) continue;
        const float bend  = -refr * r * (0.5f + d * d * 1.5f); // 縁ほど強く屈折して像が反転する
        cv::Vec4f c       = fx::sample(src, cx + u * r + u * bend, cy + v * r + v * bend, fx::Edge::Clamp);
        const float shade = 1 - 0.45f * fx::smooth(0.65f, 1.0f, d);
        const float spec  = 255 * std::pow(fx::clamp01(1 - std::hypot(u + 0.35f, v + 0.4f) * 2.6f), 2.0f);
        for(int i = 0; i < 3; i++) c[i] = c[i] * shade + spec * c[3];
        const float a     = fx::clamp01((1 - d) * r);
        auto& o           = dst.at<cv::Vec4b>(y, x);
        const cv::Vec4b n = fx::unpremul(c);
        for(int i = 0; i < 4; i++) o[i] = cv::saturate_cast<uint8_t>(fx::mix((float)o[i], (float)n[i], a));
      }
  }
  f->img->has_alpha = true;
  return true;
}

bool glass(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float height = fx::get(p, "bump", 50) / 100, disp = fx::get(p, "displacement", 25), size = std::max(4.0f, fx::get(p, "size", 40));
  const float la    = rad(fx::get(p, "light_angle", 135));
  const int style   = fx::get_choice(p, "style", 0);
  const cv::Mat src = fx::view(f->img).clone();
  // 表面の高さ(0..1)
  auto surface = [=](float x, float y) {
    if(style == 0) return fx::fbm(x / size, y / size, 2, 31); // すりガラス状の凹凸
    if(style == 1) {                                          // 縦の溝
      float t = x / size;
      t -= std::floor(t);
      return std::sin(t * PI);
    }
    float tx = x / size, ty = y / size; // タイル
    tx -= std::floor(tx), ty -= std::floor(ty);
    return std::min(1.0f, std::min(std::sin(tx * PI), std::sin(ty * PI)) * 1.5f);
  };
  const int w = src.cols, h = src.rows;
  cv::Mat hm(h + 2, w + 2, CV_32F);
#pragma omp parallel for
  for(int y = 0; y < h + 2; y++)
    for(int x = 0; x < w + 2; x++) hm.at<float>(y, x) = surface((float)x, (float)y);
  cv::Mat dst = fx::view(f->img);
#pragma omp parallel for
  for(int y = 0; y < h; y++)
    for(int x = 0; x < w; x++) {
      const float gx = (hm.at<float>(y + 1, x + 2) - hm.at<float>(y + 1, x)) * size * 0.25f;
      const float gy = (hm.at<float>(y + 2, x + 1) - hm.at<float>(y, x + 1)) * size * 0.25f;
      cv::Vec4f c    = fx::sample(src, x + 0.5f + gx * disp * height * 2, y + 0.5f + gy * disp * height * 2, fx::Edge::Clamp);
      const float l  = -(gx * std::cos(la) - gy * std::sin(la)) * height * 90;
      for(int i = 0; i < 3; i++) c[i] = std::max(0.0f, c[i] + l * c[3]);
      dst.at<cv::Vec4b>(y, x) = fx::unpremul(c);
    }
  f->img->has_alpha = true;
  return true;
}

bool prism(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int n        = std::clamp((int)fx::get(p, "facets", 6), 2, 64);
  const float offset = fx::get(p, "offset", 60), disp = fx::get(p, "dispersion", 30) / 100;
  const float rot = rad(fx::get(p, "angle", 0) + fx::time_sec(f) * fx::get(p, "speed", 0));
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float core  = std::min(w, h) * fx::get(p, "core", 40) / 200;
  const cv::Mat src = fx::view(f->img).clone();
  cv::Mat dst       = fx::view(f->img);
#pragma omp parallel for
  for(int y = 0; y < dst.rows; y++)
    for(int x = 0; x < dst.cols; x++) {
      const float dx = x + 0.5f - w / 2, dy = y + 0.5f - h / 2;
      float ox = 0, oy = 0, edge = 0;
      if(std::hypot(dx, dy) > core) {
        float a       = (std::atan2(dy, dx) - rot) / (2 * PI) * n;
        const float i = std::floor(a), fr = a - i;
        const float mid = (i + 0.5f) / n * 2 * PI + rot;
        ox = std::cos(mid) * offset, oy = std::sin(mid) * offset;
        edge = 1 - fx::smooth(0.0f, 0.06f, std::min(fr, 1 - fr));
      }
      // 色ごとに屈折量を変えて分散させる
      cv::Vec4f out(0, 0, 0, 0);
      for(int c = 0; c < 3; c++) {
        const float k     = 1 + (c - 1) * disp;
        const cv::Vec4f s = fx::sample(src, x + 0.5f - ox * k, y + 0.5f - oy * k, fx::Edge::Mirror);
        out[c]            = s[c] + edge * 30 * s[3];
        out[3]            = std::max(out[3], s[3]);
      }
      dst.at<cv::Vec4b>(y, x) = fx::unpremul(out);
    }
  f->img->has_alpha = true;
  return true;
}

} // namespace

void add_glass(mu::ABIContext* abi, uint64_t g) {
  fx::add(abi, g++, "水滴レンズ", "画面に付いた水滴で屈折させる", {fx::num("count", "個数", 40, 0, 400), fx::num("size", "大きさ", 45, 1, 400), fx::num("refraction", "屈折", 60, -200, 200), fx::num("seed", "シード", 1, 0, 9999)}, &water_drop);
  fx::add(abi, g++, "ガラス屈折", "凹凸ガラス越しの屈折と光沢",
          {fx::choice("style", "表面", 0, "すりガラス|縦溝|タイル"), fx::num("bump", "凹凸の高さ", 50, 0, 200), fx::num("displacement", "ずれ量", 25, -200, 200), fx::num("size", "模様の大きさ", 40, 4, 500), fx::num("light_angle", "光の角度", 135, -360, 360)}, &glass);
  fx::add(abi, g++, "多面体ガラス", "面ごとに像がずれるプリズム",
          {fx::num("facets", "面の数", 6, 2, 64, 0.1f), fx::num("offset", "ずれ量", 60, -500, 500), fx::num("dispersion", "色分散", 30, 0, 200), fx::num("core", "中央の面の大きさ", 40, 0, 200), fx::num("angle", "角度", 0, -360, 360), fx::num("speed", "回転速度(度/秒)", 0, -720, 720)}, &prism);
}

} // namespace distort
