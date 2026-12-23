// 規則的な模様
#include "gen_common.hpp"

namespace gen {
namespace {

struct Frame {
  float cx, cy, cs, sn;
  // 画面中心を原点に回転させた座標
  void at(int x, int y, float& u, float& v) const {
    const float dx = x + 0.5f - cx, dy = y + 0.5f - cy;
    u = dx * cs + dy * sn, v = -dx * sn + dy * cs;
  }
};
Frame frame_of(const cv::Mat& m, float deg) { return {m.cols * 0.5f, m.rows * 0.5f, std::cos(deg * kPi / 180), std::sin(deg * kPi / 180)}; }

// 周期periodの帯[0,len)の被覆率(アンチエイリアス付き)
float band(float u, float period, float len) {
  const float d = fract((u - len * 0.5f) / period + 0.5f) * period - period * 0.5f; // 帯の中心からの距離
  if(len >= period) return 1;
  return clamp01(len * 0.5f - std::fabs(d) + 0.5f);
}

bool proc_checker(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const float sx = std::max(1.0f, get(p, "size_x", 80)), sy = std::max(1.0f, get(p, "size_y", 80)), ox = get(p, "offset_x", 0), oy = get(p, "offset_y", 0);
  const Frame fr = frame_of(m, get(p, "angle", 0));
  const Col c1 = col(p, "color1", 255, 255, 255), c2 = col(p, "color2", 60, 60, 70);
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        float u, v;
                        fr.at(x, y, u, v);
                        // 1軸ごとの符号付き被覆率の積で境界を滑らかにする
                        auto wave = [](float a, float s) {
                          const float t = fract(a / (2 * s)) * 2 * s;
                          const float d = t < s ? std::min(t, s - t) : -std::min(t - s, 2 * s - t);
                          return std::max(-1.0f, std::min(1.0f, d * 2));
                        };
                        return px(mix(c2, c1, 0.5f + 0.5f * wave(u + ox, sx) * wave(v + oy, sy)));
                      }),
                p, kInside);
}

bool proc_grid(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const float sp = std::max(2.0f, get(p, "spacing", 80)), w = std::max(0.0f, get(p, "width", 3)), ox = get(p, "offset_x", 0), oy = get(p, "offset_y", 0);
  const int major = (int)get(p, "major", 4);
  const Frame fr  = frame_of(m, get(p, "angle", 0));
  const Col c = col(p, "color", 255, 255, 255, 220), bg = col(p, "bg", 0, 0, 0, 0);
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        float u, v;
                        fr.at(x, y, u, v);
                        u -= ox, v -= oy;
                        float a = std::max(band(u + w * 0.5f, sp, w), band(v + w * 0.5f, sp, w));
                        if(major > 1) a = std::max({a * 0.55f, band(u + w, sp * major, w * 2), band(v + w, sp * major, w * 2)});
                        return px(w > 0 ? mix(bg, c, a) : bg);
                      }),
                p, kNormal);
}

bool proc_stripes(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const float w = std::max(1.0f, get(p, "width", 50)), ratio = clamp01(get(p, "ratio", 50) / 100.0f), t = fx::time_sec(f) * get(p, "speed", 40);
  const Frame fr = frame_of(m, get(p, "angle", 45));
  const Col c1 = col(p, "color1", 250, 200, 30), c2 = col(p, "color2", 30, 30, 35);
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        float u, v;
                        fr.at(x, y, u, v);
                        return px(mix(c2, c1, band(u - t, w * 2, w * 2 * ratio)));
                      }),
                p, kInside);
}

bool proc_brick(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const float bw = std::max(4.0f, get(p, "brick_w", 140)), bh = std::max(4.0f, get(p, "brick_h", 60)), mortar = std::max(0.0f, get(p, "mortar", 6));
  const float vary = get(p, "variation", 30) / 100.0f, shift = get(p, "shift", 50) / 100.0f;
  const Col c = col(p, "color", 170, 70, 45), j = col(p, "mortar_color", 215, 205, 190);
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        const int row  = (int)std::floor(y / bh);
                        const float xs = x + (row & 1) * bw * shift;
                        const int cl   = (int)std::floor(xs / bw);
                        const float lx = xs - cl * bw, ly = y - row * bh;
                        const float d     = std::min({lx, bw - lx, ly, bh - ly}) - mortar * 0.5f;
                        const float k     = 1 + vary * (fx::hash01(cl, row, 3) - 0.5f) + vary * 0.4f * (vnoise(x * 0.15f, y * 0.15f, 0) - 0.5f);
                        const float bevel = d < 4 ? 0.85f + 0.15f * clamp01(d / 4) : 1.0f;
                        const Col brick{c.r * k * bevel, c.g * k * bevel, c.b * k * bevel, c.a};
                        return px(mix(j, brick, clamp01(d + 0.5f)));
                      }),
                p, kInside);
}

bool proc_truchet(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m  = fx::view(f->img);
  const float size = std::max(8.0f, get(p, "size", 80)), w = std::max(1.0f, get(p, "width", 12));
  const int seed = (int)get(p, "seed", 1), style = fx::get_choice(p, "style", 0);
  const float rate = get(p, "rate", 0);
  const int step   = rate > 0 ? (int)std::floor(fx::time_sec(f) * rate) : 0;
  const Col c = col(p, "color", 255, 255, 255), bg = col(p, "bg", 25, 40, 80);
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        const int ix = (int)std::floor(x / size), iy = (int)std::floor(y / size);
                        float u = (x + 0.5f) / size - ix, v = (y + 0.5f) / size - iy;
                        if(fx::hash01(ix, iy, seed + step * 31) > 0.5f) u = 1 - u;
                        float d;
                        if(style == 1) // 斜線
                          d = std::min({std::fabs(u - v), std::fabs(u - v - 1), std::fabs(u - v + 1)}) * 0.7071f;
                        else
                          d = std::min(std::fabs(std::hypot(u, v) - 0.5f), std::fabs(std::hypot(1 - u, 1 - v) - 0.5f));
                        return px(mix(bg, c, cover(d * size - w * 0.5f)));
                      }),
                p, kInside);
}

bool proc_color_bars(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const int type  = fx::get_choice(p, "type", 0);
  const float W = (float)m.cols, H = (float)m.rows;
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        const float u = (x + 0.5f) / W, v = (y + 0.5f) / H;
                        auto rgb       = [](int r, int g, int b) { return cv::Vec4b(r, g, b, 255); };
                        const int i    = std::min(6, (int)(u * 7));
                        const int bits = 7 - i; // 白黄シアン緑マゼンタ赤青
                        auto bar       = [&](int lv) { return rgb((bits & 2) ? lv : 0, (bits & 4) ? lv : 0, (bits & 1) ? lv : 0); };
                        switch(type) {
                          case 1: return bar(255);
                          case 2: { // グレーの段階とグラデーション
                            const int g = v < 0.5f ? (int)(std::min(10, (int)(u * 11)) * 25.5f) : (int)(u * 255);
                            return rgb(g, g, g);
                          }
                          case 3: { // 確認用パターン: 格子・円・色
                            const float dx = x - W * 0.5f, dy = y - H * 0.5f, r = std::hypot(dx, dy), R = std::min(W, H) * 0.45f;
                            const float cell = std::max(8.0f, H / 12);
                            if(std::fabs(r - R) < 2) return rgb(255, 255, 255);
                            if(r < R * 0.6f) {
                              if(std::fabs(dy) < R * 0.18f) return bar(255);
                              const int g = (int)(clamp01((dx / (R * 0.6f) + 1) * 0.5f) * 255);
                              return rgb(g, g, g);
                            }
                            if(std::fabs(std::remainder(dx, cell)) < 1 || std::fabs(std::remainder(dy, cell)) < 1) return rgb(220, 220, 220);
                            return rgb(80, 80, 80);
                          }
                          default: { // 75%カラーバー
                            if(v < 0.67f) return bar(191);
                            if(v < 0.75f) {
                              static const int rev[7][3] = {{0, 0, 191}, {19, 19, 19}, {191, 0, 191}, {19, 19, 19}, {0, 191, 191}, {19, 19, 19}, {191, 191, 191}};
                              return rgb(rev[i][0], rev[i][1], rev[i][2]);
                            }
                            const float s = u * 7;
                            if(s < 1.25f) return rgb(0, 33, 76);
                            if(s < 2.5f) return rgb(255, 255, 255);
                            if(s < 3.75f) return rgb(50, 0, 106);
                            if(s >= 5 && s < 6) return s < 5.33f ? rgb(9, 9, 9) : (s < 5.67f ? rgb(19, 19, 19) : rgb(29, 29, 29));
                            return rgb(19, 19, 19);
                          }
                        }
                      }),
                p, kInside);
}

bool proc_sunburst(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const int rays  = std::max(1, (int)get(p, "rays", 16));
  const float rot = (get(p, "rotation", 0) + fx::time_sec(f) * get(p, "speed", 20)) * kPi / 180, ratio = clamp01(get(p, "ratio", 50) / 100.0f), twist = get(p, "twist", 0) * kPi / 180;
  const float cx = m.cols * get(p, "center_x", 50) / 100, cy = m.rows * get(p, "center_y", 50) / 100;
  const Col c1 = col(p, "color1", 255, 90, 60), c2 = col(p, "color2", 255, 215, 90);
  const float period = 2 * kPi / rays, diag = std::max(1.0f, std::hypot((float)m.cols, (float)m.rows));
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        const float dx = x + 0.5f - cx, dy = y + 0.5f - cy, r = std::max(1.0f, std::hypot(dx, dy));
                        const float a = std::atan2(dy, dx) - rot + twist * r / diag;
                        return px(mix(c2, c1, band(a * r, period * r, period * r * ratio)));
                      }),
                p, kInside);
}

} // namespace

void reg_pattern(mu::ABIContext* abi) {
  fx::add(abi, 0x26100, "市松模様", "チェッカー柄を生成",
          {fx::num("size_x", "マスの幅", 80, 1, 2000), fx::num("size_y", "マスの高さ", 80, 1, 2000), fx::num("offset_x", "ずれX", 0, -4000, 4000), fx::num("offset_y", "ずれY", 0, -4000, 4000), fx::num("angle", "角度", 0, -360, 360), fx::color("color1", "色1", 255, 255, 255),
           fx::color("color2", "色2", 60, 60, 70), mode_param(kInside), opacity_param()},
          &proc_checker);
  fx::add(abi, 0x26101, "グリッド線", "格子線を描く",
          {fx::num("spacing", "間隔", 80, 2, 2000), fx::num("width", "線の太さ", 3, 0, 200, 0.5f), fx::num("major", "太線の間隔(本)", 4, 0, 20, 0.1f), fx::num("offset_x", "ずれX", 0, -4000, 4000), fx::num("offset_y", "ずれY", 0, -4000, 4000), fx::num("angle", "角度", 0, -360, 360),
           fx::color("color", "線の色", 255, 255, 255, 220), fx::color("bg", "背景の色", 0, 0, 0, 0), mode_param(kNormal), opacity_param()},
          &proc_grid);
  fx::add(
    abi, 0x26102, "ストライプ", "角度付きの縞模様",
    {fx::num("width", "縞の幅", 50, 1, 2000), fx::num("ratio", "色1の割合", 50, 0, 100), fx::num("angle", "角度", 45, -360, 360), fx::num("speed", "速度(px/秒)", 40, -2000, 2000), fx::color("color1", "色1", 250, 200, 30), fx::color("color2", "色2", 30, 30, 35), mode_param(kInside), opacity_param()},
    &proc_stripes);
  fx::add(abi, 0x26103, "レンガ模様", "レンガ積みの模様",
          {fx::num("brick_w", "レンガの幅", 140, 4, 2000), fx::num("brick_h", "レンガの高さ", 60, 4, 2000), fx::num("mortar", "目地の太さ", 6, 0, 100, 0.5f), fx::num("shift", "段のずれ", 50, 0, 100), fx::num("variation", "色むら", 30, 0, 100), fx::color("color", "レンガの色", 170, 70, 45),
           fx::color("mortar_color", "目地の色", 215, 205, 190), mode_param(kInside), opacity_param()},
          &proc_brick);
  fx::add(abi, 0x26104, "トリュシェタイル", "回転タイルが繋がる迷路模様",
          {fx::choice("style", "形", 0, "円弧|斜線"), fx::num("size", "タイルの大きさ", 80, 8, 1000), fx::num("width", "線の太さ", 12, 1, 500), fx::num("seed", "乱数の種", 1, 0, 9999), fx::num("rate", "切替回数/秒", 0, 0, 30, 0.1f), fx::color("color", "線の色", 255, 255, 255),
           fx::color("bg", "背景の色", 25, 40, 80), mode_param(kInside), opacity_param()},
          &proc_truchet);
  fx::add(abi, 0x26105, "カラーバー", "放送用カラーバーや検証用パターン", {fx::choice("type", "種類", 0, "75%カラーバー|100%カラーバー|グレー段階|確認用パターン"), mode_param(kInside), opacity_param()}, &proc_color_bars);
  fx::add(abi, 0x26106, "放射ストライプ", "中心から交互に広がる扇形模様",
          {fx::num("rays", "本数", 16, 1, 180, 0.2f), fx::num("ratio", "色1の割合", 50, 0, 100), fx::num("rotation", "回転", 0, -3600, 3600), fx::num("speed", "回転速度(度/秒)", 20, -720, 720), fx::num("twist", "ねじれ", 0, -720, 720), fx::num("center_x", "中心X(%)", 50, -100, 200),
           fx::num("center_y", "中心Y(%)", 50, -100, 200), fx::color("color1", "色1", 255, 90, 60), fx::color("color2", "色2", 255, 215, 90), mode_param(kInside), opacity_param()},
          &proc_sunburst);
}

} // namespace gen
