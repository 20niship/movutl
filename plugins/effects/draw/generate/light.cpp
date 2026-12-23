// 光と粒の描画
#include "gen_common.hpp"

namespace gen {
namespace {

cv::Point2f point_of(const cv::Mat& m, const Prop& p, const char* x, const char* y, float dx, float dy) { return {m.cols * get(p, x, dx) / 100.0f, m.rows * get(p, y, dy) / 100.0f}; }

bool proc_lens_flare(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m       = fx::view(f->img);
  const cv::Point2f src = point_of(m, p, "x", "y", 22, 25), center(m.cols * 0.5f, m.rows * 0.5f);
  const float bright = std::max(0.0f, get(p, "brightness", 100) / 100.0f), diag = std::hypot((float)m.cols, (float)m.rows);
  const float scale = std::max(1.0f, get(p, "scale", 100) / 100.0f * diag * 0.08f);
  const int type    = fx::get_choice(p, "type", 0);
  const Col tint    = col(p, "color", 255, 190, 120);
  struct Ghost {
    cv::Point2f pos;
    float r, k;
    Col c;
    bool ring;
  };
  std::vector<Ghost> ghosts;
  const int n = type == 2 ? 0 : 7;
  for(int i = 0; i < n; i++) {
    const float t = 0.35f + i * 0.27f + 0.1f * fx::hash01(i, 1);
    ghosts.push_back({src + (center - src) * t, scale * (0.18f + 0.75f * fx::hash01(i, 2)), 0.18f + 0.2f * fx::hash01(i, 3), hsv(0.05f + 0.6f * fx::hash01(i, 4), 0.6f, 1), fx::hash01(i, 5) > 0.65f});
  }
  const bool streak = type == 1, star = type != 1;
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        const float dx = x - src.x, dy = y - src.y, d = std::hypot(dx, dy) / scale;
                        float core = std::exp(-d * d * 6) * 1.6f, halo = std::exp(-d * 1.4f) * 0.7f;
                        float r = 255 * core + tint.r * halo, g = 255 * core + tint.g * halo, b = 255 * core + tint.b * halo;
                        if(star) {
                          const float a    = std::atan2(dy, dx);
                          const float rays = std::pow(std::fabs(std::cos(a * 3)), 60) * std::exp(-d * 0.55f) * 0.6f;
                          r += tint.r * rays, g += tint.g * rays, b += tint.b * rays;
                        }
                        if(streak) { // アナモルフィックの横筋
                          const float s = std::exp(-std::fabs(dy) / (scale * 0.04f)) * std::exp(-std::fabs(dx) / (scale * 7)) * 1.2f;
                          r += 90 * s, g += 160 * s, b += 255 * s;
                        }
                        for(const auto& gh : ghosts) {
                          const float gd = std::hypot(x - gh.pos.x, y - gh.pos.y) / gh.r;
                          if(gd > 1.1f) continue;
                          const float v = (gh.ring ? std::max(0.0f, 1 - std::fabs(gd - 0.9f) * 8) : (1 - smooth(0.85f, 1.0f, gd)) * (0.4f + 0.6f * gd * gd)) * gh.k;
                          r += gh.c.r * v, g += gh.c.g * v, b += gh.c.b * v;
                        }
                        r *= bright, g *= bright, b *= bright;
                        // 明るさをそのまま不透明度にする(透明部の上でも光だけが残る)
                        const float mx = std::min(255.0f, std::max({r, g, b}));
                        if(mx < 1) return cv::Vec4b(0, 0, 0, 0);
                        const float k = 255 / mx;
                        return cv::Vec4b(cv::saturate_cast<uint8_t>(r * k), cv::saturate_cast<uint8_t>(g * k), cv::saturate_cast<uint8_t>(b * k), (uint8_t)mx);
                      }),
                p, kScreen);
}

bool proc_beam(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m     = fx::view(f->img);
  const cv::Point2f a = point_of(m, p, "start_x", "start_y", 10, 80), b = point_of(m, p, "end_x", "end_y", 90, 20);
  const float length = std::max(0.0f, get(p, "length", 40) / 100.0f), thick = std::max(0.5f, get(p, "thickness", 30)), dur = get(p, "duration", 1);
  // 時間が0以下なら time で位置を直接指定する
  float t = get(p, "time", 50) / 100.0f;
  if(dur > 0) t = fract(fx::time_sec(f) / dur + t);
  const float head = t * (1 + length), tail = head - length;
  const float s0 = clamp01(tail), s1 = clamp01(head);
  const cv::Point2f d = b - a;
  const float len = std::max(1e-3f, std::hypot(d.x, d.y)), ux = d.x / len, uy = d.y / len;
  const Col c = col(p, "color", 60, 170, 255);
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        if(s1 <= s0) return cv::Vec4b(0, 0, 0, 0);
                        const float wx = x - a.x, wy = y - a.y, u = wx * ux + wy * uy, v = std::fabs(-wx * uy + wy * ux);
                        const float cu   = std::max(s0 * len, std::min(s1 * len, u));
                        const float k    = clamp01((cu - tail * len) / std::max(1.0f, length * len)); // 尾が細くなる
                        const float r    = thick * 0.5f * (0.25f + 0.75f * k);
                        const float dist = std::hypot(u - cu, v);
                        const float core = clamp01(r * 0.5f - dist + 0.5f), glow = std::exp(-dist * dist / (r * r * 2.5f));
                        const float al = clamp01(std::max(core, glow)) * c.a;
                        if(al < 1.0f / 255) return cv::Vec4b(0, 0, 0, 0);
                        return px(mix(c, Col{255, 255, 255, 1}, core), al);
                      }),
                p, kNormal);
}

// 中点変位で折れ線を作り、枝を分ける
void bolt(cv::Mat& mask, cv::Point2f a, cv::Point2f b, float jitter, float width, float branch, int seed, int depth) {
  std::vector<cv::Point2f> pts{a, b};
  const float len = std::hypot(b.x - a.x, b.y - a.y);
  float amp       = len * jitter * 0.3f;
  for(int level = 0; level < 7; level++, amp *= 0.5f) {
    std::vector<cv::Point2f> next{pts.front()};
    for(size_t i = 1; i < pts.size(); i++) {
      cv::Point2f mid = (pts[i - 1] + pts[i]) * 0.5f, d = pts[i] - pts[i - 1];
      const float l = std::max(1e-3f, std::hypot(d.x, d.y)), k = (fx::hash01((int)i, level, seed) - 0.5f) * 2 * amp;
      next.push_back(mid + cv::Point2f(-d.y / l, d.x / l) * k);
      next.push_back(pts[i]);
    }
    pts.swap(next);
  }
  for(size_t i = 1; i < pts.size(); i++) line_aa(mask, pts[i - 1], pts[i], std::max(1.0f, width * (depth ? 1 - 0.7f * i / pts.size() : 1.0f)), depth ? 190 : 255);
  if(depth >= 2) return;
  const int count = (int)std::round(branch * (depth ? 2 : 8));
  for(int i = 0; i < count; i++) {
    const size_t at = 1 + (size_t)(fx::hash01(i, 101, seed) * (pts.size() - 2));
    const float ang = (fx::hash01(i, 102, seed) - 0.5f) * 1.8f, k = (0.2f + 0.3f * fx::hash01(i, 103, seed));
    const cv::Point2f d   = (b - a) * k;
    const cv::Point2f end = pts[at] + cv::Point2f(d.x * std::cos(ang) - d.y * std::sin(ang), d.x * std::sin(ang) + d.y * std::cos(ang));
    bolt(mask, pts[at], end, jitter, width * 0.5f, branch, seed * 31 + i + 1, depth + 1);
  }
}

bool proc_lightning(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m     = fx::view(f->img);
  const cv::Point2f a = point_of(m, p, "start_x", "start_y", 20, 5), b = point_of(m, p, "end_x", "end_y", 70, 95);
  const float rate = std::max(0.0f, get(p, "rate", 10));
  const int seed   = (int)get(p, "seed", 1) + (int)std::floor(fx::time_sec(f) * rate) * 977;
  cv::Mat mask(m.size(), CV_8UC1, cv::Scalar(0));
  bolt(mask, a, b, std::max(0.0f, get(p, "jitter", 60) / 100.0f), std::max(1.0f, get(p, "width", 6)), clamp01(get(p, "branch", 50) / 100.0f), seed, 0);
  const Col glow = col(p, "glow_color", 90, 120, 255);
  return finish(f, colorize(mask, col(p, "color", 245, 245, 255), get(p, "glow", 20), glow), p, kNormal);
}

bool proc_starfield(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const int count = std::max(0, std::min(20000, (int)get(p, "count", 500))), seed = (int)get(p, "seed", 0), type = fx::get_choice(p, "type", 0);
  const float size = std::max(0.2f, get(p, "size", 3)), speed = get(p, "speed", 20), twinkle = clamp01(get(p, "twinkle", 60) / 100.0f), t = fx::time_sec(f);
  const Col c = col(p, "color", 230, 240, 255);
  cv::Mat mask(m.size(), CV_8UC1, cv::Scalar(0));
  const float cx = m.cols * 0.5f, cy = m.rows * 0.5f, R = std::hypot(cx, cy);
  for(int i = 0; i < count; i++) {
    auto rnd          = [&](int k) { return fx::hash01(i, k, seed); };
    const float depth = 0.25f + 0.75f * rnd(2) * rnd(2);
    const float lum   = 1 - twinkle * (0.5f + 0.5f * std::sin(t * (2 + 6 * rnd(3)) + rnd(4) * 2 * kPi));
    if(type == 1) { // 中心から飛び出す
      const float a = rnd(0) * 2 * kPi, z = fract(rnd(1) + t * speed / 100.0f);
      const float r = z * z * R * 1.1f, r0 = std::max(0.0f, r - z * speed * 2);
      line_aa(mask, {cx + std::cos(a) * r0, cy + std::sin(a) * r0}, {cx + std::cos(a) * r, cy + std::sin(a) * r}, size * (0.4f + z), (int)(255 * lum * clamp01(z * 3)));
    } else { // 横に流れる
      const float x = fract(rnd(0) + t * speed * depth / std::max(1, m.cols)) * m.cols, y = rnd(1) * m.rows;
      cv::circle(mask, fixed_pt(x, y), std::max(8, cvRound(size * depth * 16)), cv::Scalar((int)(255 * lum * (0.4f + 0.6f * depth))), cv::FILLED, cv::LINE_AA, 4);
    }
  }
  cv::Mat layer = colorize(mask, c, get(p, "glow", 6), c);
  const Col bg  = col(p, "bg", 0, 0, 0, 0);
  if(bg.a > 0) {
    cv::Mat back(m.size(), CV_8UC4, cv::Scalar(bg.r, bg.g, bg.b, bg.a * 255));
    composite(back, layer, kNormal, 1);
    layer = back;
  }
  return finish(f, layer, p, kNormal);
}

} // namespace

void reg_light(mu::ABIContext* abi) {
  fx::add(abi, 0x26400, "レンズフレア", "光源とゴーストを描く",
          {fx::num("x", "光源X(%)", 22, -100, 200), fx::num("y", "光源Y(%)", 25, -100, 200), fx::num("brightness", "明るさ", 100, 0, 500), fx::choice("type", "種類", 0, "標準|横長(アナモルフィック)|光源のみ"), fx::num("scale", "大きさ", 100, 1, 1000), fx::color("color", "色", 255, 190, 120),
           mode_param(kScreen), opacity_param()},
          &proc_lens_flare);
  fx::add(abi, 0x26401, "ビーム", "始点から終点へ伸びる光線",
          {fx::num("start_x", "始点X(%)", 10, -100, 200), fx::num("start_y", "始点Y(%)", 80, -100, 200), fx::num("end_x", "終点X(%)", 90, -100, 200), fx::num("end_y", "終点Y(%)", 20, -100, 200), fx::num("length", "光の長さ(%)", 50, 0, 100), fx::num("time", "進行(%)", 50, 0, 100),
           fx::num("duration", "1回の秒数(0で手動)", 1, 0, 60, 0.05f), fx::num("thickness", "太さ", 30, 0.5f, 500), fx::color("color", "色", 60, 170, 255), mode_param(kNormal), opacity_param()},
          &proc_beam);
  fx::add(abi, 0x26402, "稲妻", "枝分かれする電撃を描く",
          {fx::num("start_x", "始点X(%)", 20, -100, 200), fx::num("start_y", "始点Y(%)", 5, -100, 200), fx::num("end_x", "終点X(%)", 70, -100, 200), fx::num("end_y", "終点Y(%)", 95, -100, 200), fx::num("branch", "枝分かれ", 50, 0, 100), fx::num("jitter", "ぎざぎざ", 60, 0, 200),
           fx::num("width", "太さ", 6, 1, 100), fx::num("rate", "変化回数/秒", 10, 0, 60, 0.1f), fx::color("color", "芯の色", 245, 245, 255), fx::num("glow", "光彩", 20, 0, 100), fx::color("glow_color", "光彩の色", 90, 120, 255), fx::num("seed", "乱数の種", 1, 0, 9999), mode_param(kNormal),
           opacity_param()},
          &proc_lightning);
  fx::add(abi, 0x26403, "星空", "瞬く星や流れる星空",
          {fx::choice("type", "動き", 0, "横流れ|中心から"), fx::num("count", "星の数", 500, 0, 20000), fx::num("speed", "速度", 20, -1000, 1000), fx::num("twinkle", "瞬き", 60, 0, 100), fx::num("size", "大きさ", 3, 0.2f, 50, 0.1f), fx::color("color", "星の色", 230, 240, 255),
           fx::num("glow", "光彩", 6, 0, 100), fx::color("bg", "背景の色", 5, 8, 30, 255), fx::num("seed", "乱数の種", 0, 0, 9999), mode_param(kNormal), opacity_param()},
          &proc_starfield);
}

} // namespace gen
