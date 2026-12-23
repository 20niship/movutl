// 画像や点を放出する: 連続放出、爆発、渦、群れ、液滴
#include "particle.hpp"

namespace particle {
namespace {

bool emitter(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float rate = std::clamp(fx::get(p, "rate", 25), 0.0f, 500.0f), life = std::clamp(fx::get(p, "life", 2), 0.05f, 20.0f);
  const float speed = fx::get(p, "speed", 260), dir = rad(fx::get(p, "direction", -90)), spread = rad(fx::get(p, "spread", 70));
  const float grav = fx::get(p, "gravity", 200), size = std::max(1.0f, fx::get(p, "size", 90)), margin = fx::get(p, "margin", 100);
  const float t     = fx::time_sec(f) + fx::get(p, "preroll", 2);
  const Rand r      = rand_of(p);
  const cv::Mat src = source(f), sp = sprite(src, size);
  cv::Mat dst = fx::padded(fx::get_check(p, "keep", false) ? src : blank(src.cols, src.rows), margin, margin);
  if(rate > 0) {
    const int last  = (int)std::floor(t * rate);
    const int first = std::max({0, (int)std::ceil((t - life) * rate), last - 1500});
    for(int k = first; k <= last; k++) {
      const float age = t - k / rate, a = dir + r.signed1(k, 0) * spread / 2, v = speed * r.range(k, 1, 0.5f, 1.0f);
      const float x = dst.cols / 2.0f + std::cos(a) * v * age, y = dst.rows / 2.0f + std::sin(a) * v * age + 0.5f * grav * age * age;
      stamp(dst, sp, x, y, r.range(k, 2, 0.5f, 1.0f), r.signed1(k, 3) * 180 * age, 1 - fx::smooth(0.6f, 1.0f, age / life));
    }
  }
  return fx::output(f, dst);
}

bool burst(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int count   = count_of(p, 300, 5000);
  const float speed = fx::get(p, "speed", 600), grav = fx::get(p, "gravity", 250), drag = std::max(0.01f, fx::get(p, "drag", 2));
  const float life = std::max(0.05f, fx::get(p, "life", 2)), size = fx::get(p, "size", 6), margin = fx::get(p, "margin", 100);
  const float period = std::max(life, fx::get(p, "period", 2));
  const float t      = fx::time_sec(f) + fx::get(p, "preroll", 0.3f);
  const mu::Vec4b c0 = fx::get_color(p, "color", mu::Vec4b(255, 240, 160, 255)), c1 = fx::get_color(p, "color_over_life", mu::Vec4b(255, 60, 30, 255));
  const float age = t - std::floor(t / period) * period;
  Rand r          = rand_of(p);
  r.seed += (int)std::floor(t / period);
  const cv::Mat src = source(f);
  cv::Mat dst       = fx::padded(fx::get_check(p, "keep", true) ? src : blank(src.cols, src.rows), margin, margin);
  if(age <= life) {
    const float u = age / life;
    const mu::Vec4b col(cv::saturate_cast<uint8_t>(fx::mix(c0[0], c1[0], u)), cv::saturate_cast<uint8_t>(fx::mix(c0[1], c1[1], u)), cv::saturate_cast<uint8_t>(fx::mix(c0[2], c1[2], u)), cv::saturate_cast<uint8_t>(fx::mix(c0[3], c1[3], u)));
    // 空気抵抗つきの移動距離
    const float travel = (1 - std::exp(-drag * age)) / drag, prev = (1 - std::exp(-drag * std::max(0.0f, age - 0.03f))) / drag;
    for(int k = 0; k < count; k++) {
      const float a = r(k, 0) * 2 * PI, v = speed * std::sqrt(r(k, 1));
      auto pos            = [&](float d, float tm) { return cv::Point2f(dst.cols / 2.0f + std::cos(a) * v * d, dst.rows / 2.0f + std::sin(a) * v * d + 0.5f * grav * tm * tm); };
      const cv::Point2f q = pos(travel, age), q0 = pos(prev, std::max(0.0f, age - 0.03f));
      fx::capsule(dst, q0.x, q0.y, q.x, q.y, size * r.range(k, 2, 0.4f, 1.0f) * (1 - u * 0.5f), col, 1 - u * u, 1.5f);
    }
  }
  return fx::output(f, dst);
}

bool vortex(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int count    = count_of(p, 400, 5000);
  const float radius = fx::get(p, "radius", 380), swirl = fx::get(p, "swirl", 2), speed = fx::get(p, "speed", 0.35f), size = fx::get(p, "size", 6);
  const mu::Vec4b col = fx::get_color(p, "color", mu::Vec4b(140, 210, 255, 255));
  const float t       = fx::time_sec(f);
  const Rand r        = rand_of(p);
  const cv::Mat src   = source(f);
  const float margin  = fx::get(p, "margin", 60);
  cv::Mat dst         = fx::padded(fx::get_check(p, "keep", true) ? src : blank(src.cols, src.rows), margin, margin);
  for(int k = 0; k < count; k++) {
    float u = r(k, 0) + t * speed;
    u -= std::floor(u);
    // 中心から外へ向かいながら回る。尾は少し前の位置
    auto pos = [&](float v) {
      const float a = r(k, 1) * 2 * PI + swirl * 2 * PI * v + t * 1.5f, d = radius * v * r.range(k, 2, 0.6f, 1.0f);
      return cv::Point2f(dst.cols / 2.0f + std::cos(a) * d, dst.rows / 2.0f + std::sin(a) * d);
    };
    const cv::Point2f q = pos(u), q0 = pos(std::max(0.0f, u - 0.04f));
    fx::capsule(dst, q0.x, q0.y, q.x, q.y, size * r.range(k, 3, 0.3f, 1.0f), col, std::sin(u * PI), 2.0f);
  }
  return fx::output(f, dst);
}

bool flock(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int count   = count_of(p, 40, 1000);
  const float speed = fx::get(p, "speed", 260), wander = fx::get(p, "noise", 120), size = std::max(1.0f, fx::get(p, "size", 70));
  const float t     = fx::time_sec(f);
  const Rand r      = rand_of(p);
  const cv::Mat src = source(f), sp = sprite(src, size);
  cv::Mat dst     = fx::get_check(p, "keep", false) ? src.clone() : blank(src.cols, src.rows);
  const float dir = rad(fx::get(p, "direction", 0)), dx = std::cos(dir), dy = std::sin(dir);
  const float w = dst.cols + size * 2, h = dst.rows + size * 2;
  for(int k = 0; k < count; k++) {
    const float v    = speed * r.range(k, 2, 0.8f, 1.2f);
    float x          = r(k, 0) * w + dx * v * t + (fx::noise(t * 0.8f, k * 7.3f, r.seed) - 0.5f) * 2 * wander;
    float y          = r(k, 1) * h + dy * v * t + (fx::noise(t * 0.8f, k * 3.1f, r.seed + 1) - 0.5f) * 2 * wander;
    x                = fx::fold(x, w, fx::Edge::Repeat) - size;
    y                = fx::fold(y, h, fx::Edge::Repeat) - size;
    const float flap = 1 + 0.25f * std::sin(t * 14 + k);
    fx::blit(dst, sp, fx::place(sp, x, y, r.range(k, 3, 0.6f, 1.0f), r.range(k, 3, 0.6f, 1.0f) * flap, (fx::noise(t, k * 1.7f, 5) - 0.5f) * 40), 1.0f);
  }
  return fx::output(f, dst);
}

bool metaball(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int count    = count_of(p, 40, 300);
  const float radius = std::max(1.0f, fx::get(p, "radius", 45)), grav = fx::get(p, "gravity", 500), speed = fx::get(p, "speed", 420);
  const float blob = std::clamp(fx::get(p, "blob", 50) / 100, 0.05f, 1.0f), life = std::max(0.1f, fx::get(p, "life", 1.8f));
  const mu::Vec4b col = fx::get_color(p, "color", mu::Vec4b(60, 170, 240, 255));
  const float t       = fx::time_sec(f) + 1.0f;
  const Rand r        = rand_of(p);
  const cv::Mat src   = source(f);
  cv::Mat dst         = fx::get_check(p, "keep", true) ? src.clone() : blank(src.cols, src.rows);
  // 密度場を半解像度で作ってしきい値で切ると、近い液滴どうしが融合する
  cv::Mat field((dst.rows + 1) / 2, (dst.cols + 1) / 2, CV_32F, cv::Scalar(0));
  for(int k = 0; k < count; k++) {
    float u = r(k, 0) + t / life;
    u -= std::floor(u);
    const float age = u * life, a = -PI / 2 + r.signed1(k, 1) * 0.8f, v = speed * r.range(k, 2, 0.5f, 1.0f);
    const float x = (dst.cols / 2.0f + std::cos(a) * v * age) / 2, y = (dst.rows * 0.75f + std::sin(a) * v * age + 0.5f * grav * age * age) / 2;
    const float R = radius * r.range(k, 3, 0.5f, 1.0f) * (1 - u * 0.4f) * (1 + blob) / 2;
    if(!std::isfinite(x + y + R)) continue;
    for(int py = std::max(0, (int)(y - R)); py < std::min(field.rows, (int)(y + R) + 1); py++)
      for(int px = std::max(0, (int)(x - R)); px < std::min(field.cols, (int)(x + R) + 1); px++) {
        const float q = 1 - ((px - x) * (px - x) + (py - y) * (py - y)) / (R * R);
        if(q > 0) field.at<float>(py, px) += q * q;
      }
  }
  cv::Mat full;
  cv::resize(field, full, dst.size(), 0, 0, cv::INTER_LINEAR);
  const float th = 0.15f + 0.35f * blob;
#pragma omp parallel for
  for(int y = 0; y < dst.rows; y++)
    for(int x = 0; x < dst.cols; x++) {
      const float v = full.at<float>(y, x);
      if(v < th - 0.04f) continue;
      const float a = fx::smooth(th - 0.04f, th + 0.04f, v), rim = 1 - fx::smooth(th, th + 0.5f, v);
      mu::Vec4b c = col;
      for(int i = 0; i < 3; i++) c[i] = cv::saturate_cast<uint8_t>(col[i] * (1 - 0.3f * rim) + 90 * (1 - rim) * fx::smooth(th + 0.5f, th + 1.2f, v));
      fx::over(dst.at<cv::Vec4b>(y, x), c, a);
    }
  return fx::output(f, dst);
}

} // namespace

void add_emit(mu::ABIContext* abi, uint64_t g) {
  const auto seed   = fx::num("seed", "シード", 1, 0, 9999);
  const auto margin = [](float d) { return fx::num("margin", "余白", d, 0, 1000); };
  fx::add(abi, g++, "パーティクル出力", "画像を粒子として連続放出する",
          {fx::num("rate", "放出数(個/秒)", 25, 0, 500), fx::num("life", "寿命(秒)", 2, 0.05f, 20, 0.05f), fx::num("speed", "速度", 260, 0, 3000), fx::num("direction", "向き", -90, -360, 360), fx::num("spread", "広がり", 70, 0, 360), fx::num("gravity", "重力", 200, -2000, 2000),
           fx::num("size", "粒の大きさ", 90, 1, 1000), fx::num("preroll", "先行時間(秒)", 2, 0, 30, 0.1f), margin(100), fx::check("keep", "元の画像を残す", false), seed},
          &emitter);
  fx::add(abi, g++, "爆発パーティクル", "一点から全方向へ弾ける",
          {fx::num("count", "個数", 300, 0, 5000), fx::num("speed", "速度", 600, 0, 3000), fx::num("gravity", "重力", 250, -2000, 2000), fx::num("drag", "空気抵抗", 2, 0.01f, 20, 0.05f), fx::num("size", "大きさ", 6, 0.5f, 100, 0.2f), fx::num("life", "寿命(秒)", 2, 0.05f, 20, 0.05f),
           fx::num("period", "繰り返し間隔(秒)", 2, 0.05f, 60, 0.05f), fx::num("preroll", "先行時間(秒)", 0.3f, 0, 30, 0.05f), fx::color("color", "開始色", 255, 240, 160), fx::color("color_over_life", "終了色", 255, 60, 30), margin(100), fx::check("keep", "元の画像を残す", true), seed},
          &burst);
  fx::add(abi, g++, "渦パーティクル", "中心を回りながら放出する",
          {fx::num("count", "個数", 400, 0, 5000), fx::num("radius", "半径", 380, 0, 3000), fx::num("swirl", "ねじれ(周)", 2, -10, 10, 0.05f), fx::num("speed", "放出速度", 0.35f, -5, 5, 0.01f), fx::num("size", "大きさ", 6, 0.5f, 100, 0.2f), fx::color("color", "色", 140, 210, 255), margin(60),
           fx::check("keep", "元の画像を残す", true), seed},
          &vortex);
  fx::add(abi, g++, "群れ", "画像の小さな複製が群れて飛ぶ",
          {fx::num("count", "個数", 40, 0, 1000), fx::num("speed", "速度", 260, -3000, 3000), fx::num("noise", "ふらつき", 120, 0, 1000), fx::num("size", "大きさ", 70, 1, 1000), fx::num("direction", "向き", 0, -360, 360), fx::check("keep", "元の画像を残す", false), seed}, &flock);
  fx::add(abi, g++, "メタボール液滴", "液滴が噴き出して融合する",
          {fx::num("count", "個数", 40, 0, 300), fx::num("radius", "半径", 45, 1, 500), fx::num("gravity", "重力", 500, -2000, 2000), fx::num("speed", "噴き出す速度", 420, 0, 3000), fx::num("blob", "融合の強さ", 50, 5, 100), fx::num("life", "寿命(秒)", 1.8f, 0.1f, 20, 0.05f),
           fx::color("color", "色", 60, 170, 240), fx::check("keep", "元の画像を残す", true), seed},
          &metaball);
}

} // namespace particle
