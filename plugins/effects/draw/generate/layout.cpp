// レイアウト用の模様: 多段/メッシュグラデーション、繰り返し同心円、放射目盛り、ドットパターン
#include "gen_common.hpp"

namespace gen {
namespace {

// 位置t(0..1)の色。stops[0..n-1]を等間隔ではなくpos順に線形補間する
Col sample(const Col* c, const float* pos, int n, float t) {
  if(t <= pos[0]) return c[0];
  for(int i = 1; i < n; i++)
    if(t <= pos[i]) return mix(c[i - 1], c[i], (t - pos[i - 1]) / std::max(1e-6f, pos[i] - pos[i - 1]));
  return c[n - 1];
}

bool proc_multi_gradient(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const int n     = 2 + std::max(0, std::min(3, fx::get_choice(p, "stops", 2)));
  Col c[5]        = {col(p, "color1", 30, 90, 200), col(p, "color2", 40, 200, 200), col(p, "color3", 240, 210, 60), col(p, "color4", 240, 90, 60), col(p, "color5", 130, 40, 160)};
  float pos[5];
  const char* names[5] = {"pos1", "pos2", "pos3", "pos4", "pos5"};
  for(int i = 0; i < n; i++) pos[i] = std::max(i ? pos[i - 1] : -10.0f, get(p, names[i], i * 100.0f / (n - 1)) / 100.0f);
  const float a = get(p, "angle", 0) * kPi / 180, cs = std::cos(a), sn = std::sin(a);
  const float len    = std::max(1.0f, std::fabs(cs) * m.cols + std::fabs(sn) * m.rows); // 角度方向の画像の長さ
  const float offset = get(p, "offset", 0) / 100.0f;
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        const float t = ((x + 0.5f - m.cols * 0.5f) * cs + (y + 0.5f - m.rows * 0.5f) * sn) / len + 0.5f - offset;
                        return px(sample(c, pos, n, t));
                      }),
                p, kInside);
}

bool proc_mesh_gradient(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  Col c[9];
  const char* names[9] = {"c00", "c10", "c20", "c01", "c11", "c21", "c02", "c12", "c22"};
  const int def[9][3]  = {{30, 80, 210}, {20, 110, 230}, {40, 150, 240}, {20, 200, 150}, {60, 190, 180}, {40, 130, 200}, {230, 215, 70}, {120, 200, 120}, {30, 160, 190}};
  for(int i = 0; i < 9; i++) c[i] = col(p, names[i], def[i][0], def[i][1], def[i][2]);
  const float mx = std::max(0.01f, std::min(0.99f, get(p, "center_x", 50) / 100.0f)), my = std::max(0.01f, std::min(0.99f, get(p, "center_y", 50) / 100.0f));
  const float warp = get(p, "warp", 0) / 100.0f, t = fx::time_sec(f) * get(p, "speed", 0.5f);
  return finish(f,
                shade_scaled(m.cols, m.rows, 4,
                             [&](int x, int y) {
                               float u = (x + 0.5f) / m.cols, v = (y + 0.5f) / m.rows;
                               if(warp > 0) {
                                 u = clamp01(u + warp * (vnoise(u * 3, v * 3, t, 1) - 0.5f));
                                 v = clamp01(v + warp * (vnoise(u * 3, v * 3, t, 2) - 0.5f));
                               }
                               // 中央の制御点(mx,my)が格子の中心になるように座標を区分線形で写す
                               const float gu = u < mx ? u / mx : 1 + (u - mx) / (1 - mx), gv = v < my ? v / my : 1 + (v - my) / (1 - my);
                               const int ix = std::min(1, (int)gu), iy = std::min(1, (int)gv);
                               const float a = gu - ix, b = gv - iy;
                               return px(mix(mix(c[iy * 3 + ix], c[iy * 3 + ix + 1], a), mix(c[(iy + 1) * 3 + ix], c[(iy + 1) * 3 + ix + 1], a), b));
                             }),
                p, kInside);
}

bool proc_rings(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const float cx = m.cols * 0.5f + get(p, "center_x", 0), cy = m.rows * 0.5f + get(p, "center_y", 0);
  const float gap = std::max(2.0f, get(p, "gap", 50)), ratio = std::max(1.0f, get(p, "growth", 1)), width = std::max(0.0f, get(p, "width", 8));
  const float inner = std::max(0.0f, get(p, "inner", 0)), fade = clamp01(get(p, "fade", 0) / 100.0f);
  const float phase = fract(fx::time_sec(f) * get(p, "speed", 0.5f) + get(p, "phase", 0) / 100.0f);
  const Col c       = col(p, "color", 255, 255, 255);
  const float rmax  = std::max(1.0f, std::hypot((float)m.cols, (float)m.rows) * 0.5f);
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        const float r = std::hypot(x + 0.5f - cx, y + 0.5f - cy) - inner;
                        if(r < -width) return cv::Vec4b(0, 0, 0, 0);
                        // k番目の輪の半径。growth>1なら間隔も線幅も等比で広がる
                        float k, radius, w = width;
                        if(ratio > 1.001f) {
                          const float base = gap / (ratio - 1);
                          k                = std::floor(std::log(std::max(0.0f, r) / base + 1) / std::log(ratio) - phase + 0.5f) + phase;
                          radius           = base * (std::pow(ratio, k) - 1);
                          w                = width * std::pow(ratio, k);
                        } else {
                          k      = std::floor(r / gap - phase + 0.5f) + phase;
                          radius = k * gap;
                        }
                        if(radius < 0) return cv::Vec4b(0, 0, 0, 0);
                        const float alpha = clamp01(w * 0.5f - std::fabs(r - radius) + 0.5f) * (1 - fade * clamp01(1 - (r + inner) / rmax));
                        return px(c, alpha);
                      }),
                p, kNormal);
}

bool proc_ticks(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const float cx = m.cols * 0.5f + get(p, "center_x", 0), cy = m.rows * 0.5f + get(p, "center_y", 0);
  const float r0 = std::max(0.0f, get(p, "r_inner", 220)), r1 = std::max(r0, get(p, "r_outer", 270));
  const int count = std::max(1, (int)get(p, "count", 60)), major = (int)get(p, "major", 5);
  const float duty = clamp01(get(p, "duty", 35) / 100.0f), extra = get(p, "major_extra", 20);
  const float rot = (get(p, "angle", 0) + fx::time_sec(f) * get(p, "speed", 20)) * kPi / 180;
  const Col c1 = col(p, "color", 255, 255, 255), c2 = col(p, "color2", 250, 120, 40);
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        const float dx = x + 0.5f - cx, dy = y + 0.5f - cy, r = std::hypot(dx, dy);
                        if(r < r0 - 1 || r > r1 + std::max(0.0f, extra) + 1) return cv::Vec4b(0, 0, 0, 0);
                        const float s    = fract((std::atan2(dy, dx) - rot) / (2 * kPi)) * count;
                        const int i      = (int)std::floor(s + 0.5f) % count;
                        const bool big   = major > 0 && i % major == 0;
                        const float step = 2 * kPi * r / count; // この半径での目盛り1区間の長さ(px)
                        const float side = clamp01((duty * 0.5f - std::fabs(s - std::floor(s + 0.5f))) * step + 0.5f);
                        const float rad  = clamp01(r - r0 + 0.5f) * clamp01((big ? r1 + extra : r1) - r + 0.5f);
                        return px(big ? c2 : c1, side * rad);
                      }),
                p, kNormal);
}

bool proc_dots(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const float sx = std::max(2.0f, get(p, "spacing_x", 40)), sy = std::max(2.0f, get(p, "spacing_y", 40));
  const float radius = std::max(0.0f, get(p, "radius", 7)), stagger = get(p, "stagger", 50) / 100.0f, grad = get(p, "size_gradient", 0) / 100.0f;
  const float a = get(p, "angle", 0) * kPi / 180, cs = std::cos(a), sn = std::sin(a);
  const float move = fx::time_sec(f) * get(p, "speed", 0);
  const Col c      = col(p, "color", 30, 30, 35);
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        const float dx = x + 0.5f - m.cols * 0.5f, dy = y + 0.5f - m.rows * 0.5f;
                        const float u = dx * cs + dy * sn - move, v = -dx * sn + dy * cs;
                        const float row = std::floor(v / sy + 0.5f);
                        const float uu  = u - (((int)row) & 1 ? stagger * sx : 0);
                        const float du = uu - std::floor(uu / sx + 0.5f) * sx, dv = v - row * sy;
                        const float rr = radius * std::max(0.0f, 1 + grad * (dx / std::max(1, m.cols)) * 2);
                        return px(c, clamp01(rr - std::hypot(du, dv) + 0.5f));
                      }),
                p, kInside);
}

} // namespace

void reg_layout(mu::ABIContext* abi) {
  fx::add(abi, 0x26700, "多段グラデーション", "最大5色を位置指定で並べる直線グラデーション",
          {fx::choice("stops", "色の数", 2, "2色|3色|4色|5色"), fx::num("angle", "角度", 0, -360, 360), fx::num("offset", "ずらし(%)", 0, -200, 200), fx::color("color1", "色1", 30, 90, 200), fx::num("pos1", "位置1(%)", 0, -100, 200), fx::color("color2", "色2", 40, 200, 200),
           fx::num("pos2", "位置2(%)", 33, -100, 200), fx::color("color3", "色3", 240, 210, 60), fx::num("pos3", "位置3(%)", 66, -100, 200), fx::color("color4", "色4", 240, 90, 60), fx::num("pos4", "位置4(%)", 100, -100, 200), fx::color("color5", "色5", 130, 40, 160),
           fx::num("pos5", "位置5(%)", 100, -100, 200), mode_param(kInside), opacity_param()},
          &proc_multi_gradient);
  fx::add(abi, 0x26701, "メッシュグラデーション", "3×3の格子点に色を置くグラデーション",
          {fx::color("c00", "左上", 30, 80, 210), fx::color("c10", "上", 20, 110, 230), fx::color("c20", "右上", 40, 150, 240), fx::color("c01", "左", 20, 200, 150), fx::color("c11", "中央", 60, 190, 180), fx::color("c21", "右", 40, 130, 200), fx::color("c02", "左下", 230, 215, 70),
           fx::color("c12", "下", 120, 200, 120), fx::color("c22", "右下", 30, 160, 190), fx::num("center_x", "中央の位置X(%)", 50, 1, 99), fx::num("center_y", "中央の位置Y(%)", 50, 1, 99), fx::num("warp", "ゆがみ(%)", 0, 0, 100), fx::num("speed", "ゆがみの速さ", 0.5f, 0, 10, 0.1f),
           mode_param(kInside), opacity_param()},
          &proc_mesh_gradient);
  fx::add(abi, 0x26702, "繰り返し同心円", "等間隔または等比で広がる輪",
          {fx::num("gap", "間隔", 50, 2, 2000), fx::num("growth", "広がる比率", 1, 1, 3, 0.01f), fx::num("width", "線の太さ", 8, 0, 500, 0.5f), fx::num("inner", "内側の空き", 0, 0, 2000), fx::num("fade", "中心を薄く(%)", 0, 0, 100), fx::num("phase", "位相(%)", 0, -100, 100),
           fx::num("speed", "広がる速さ(本/秒)", 0.5f, -10, 10, 0.1f), fx::num("center_x", "中心X", 0, -4000, 4000), fx::num("center_y", "中心Y", 0, -4000, 4000), fx::color("color", "色", 255, 255, 255), mode_param(kNormal), opacity_param()},
          &proc_rings);
  fx::add(abi, 0x26703, "放射目盛り", "円周に並ぶ目盛りや破線の輪",
          {fx::num("count", "本数", 60, 1, 720), fx::num("r_inner", "内側の半径", 220, 0, 4000), fx::num("r_outer", "外側の半径", 270, 0, 4000), fx::num("duty", "太さの割合(%)", 35, 0, 100), fx::num("major", "長い目盛りの間隔", 5, 0, 100), fx::num("major_extra", "長い目盛りの伸び", 20, 0, 500),
           fx::num("angle", "角度", 0, -360, 360), fx::num("speed", "回転(度/秒)", 20, -720, 720), fx::num("center_x", "中心X", 0, -4000, 4000), fx::num("center_y", "中心Y", 0, -4000, 4000), fx::color("color", "色", 255, 255, 255), fx::color("color2", "長い目盛りの色", 250, 120, 40),
           mode_param(kNormal), opacity_param()},
          &proc_ticks);
  fx::add(abi, 0x26704, "ドットパターン", "図形の内側を水玉で塗る",
          {fx::num("spacing_x", "横の間隔", 40, 2, 1000), fx::num("spacing_y", "縦の間隔", 40, 2, 1000), fx::num("radius", "点の半径", 7, 0, 500, 0.5f), fx::num("stagger", "段ごとのずれ(%)", 50, 0, 100), fx::num("size_gradient", "大きさの傾き(%)", 0, -100, 100),
           fx::num("angle", "角度", 0, -360, 360), fx::num("speed", "速度(px/秒)", 0, -2000, 2000), fx::color("color", "色", 30, 30, 35), mode_param(kInside), opacity_param()},
          &proc_dots);
}

} // namespace gen
