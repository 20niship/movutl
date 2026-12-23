// 図形の描画(SDF)
#include "gen_common.hpp"

namespace gen {
namespace {

// 図形共通の位置・塗り・線
struct Style {
  float cx, cy, cs, sn, width, soft;
  Col fill, line;
};
Style style_of(const cv::Mat& m, const Prop& p, float def_width) {
  const float a = get(p, "rotation", 0) * kPi / 180;
  return {m.cols * get(p, "center_x", 50) / 100, m.rows * get(p, "center_y", 50) / 100, std::cos(a), std::sin(a), std::max(0.0f, get(p, "line", def_width)), std::max(0.0f, get(p, "softness", 0)), col(p, "fill", 255, 200, 40), col(p, "line_color", 255, 255, 255)};
}
// sdf(u, v): 中心原点の座標に対する符号付き距離
template <class F> bool draw_sdf(FilterInData* f, const Prop& p, float def_width, F&& sdf) {
  const cv::Mat m = fx::view(f->img);
  const Style s   = style_of(m, p, def_width);
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        const float dx = x + 0.5f - s.cx, dy = y + 0.5f - s.cy;
                        return fill_line(sdf(dx * s.cs + dy * s.sn, -dx * s.sn + dy * s.cs), s.fill, s.line, s.width, s.soft);
                      }),
                p, kNormal);
}

// 閉じた多角形の符号付き距離
float sd_poly(const std::vector<cv::Point2f>& v, float x, float y) {
  float d = 1e20f;
  bool in = false;
  for(size_t i = 0, j = v.size() - 1; i < v.size(); j = i++) {
    const float ex = v[j].x - v[i].x, ey = v[j].y - v[i].y, wx = x - v[i].x, wy = y - v[i].y;
    const float t  = clamp01((wx * ex + wy * ey) / std::max(1e-6f, ex * ex + ey * ey));
    const float bx = wx - ex * t, by = wy - ey * t;
    d = std::min(d, bx * bx + by * by);
    if((v[i].y > y) != (v[j].y > y) && x < v[i].x + ex * (y - v[i].y) / ey) in = !in;
  }
  return in ? -std::sqrt(d) : std::sqrt(d);
}
std::vector<cv::Point2f> star_points(int n, float outer, float inner) {
  std::vector<cv::Point2f> v;
  const bool star = inner < outer;
  const int total = star ? n * 2 : n;
  for(int i = 0; i < total; i++) {
    const float a = -kPi / 2 + 2 * kPi * i / total, r = (star && (i & 1)) ? inner : outer;
    v.push_back({r * std::cos(a), r * std::sin(a)});
  }
  return v;
}
float radius_px(const FilterInData* f, const Prop& p, float def) { return std::max(0.0f, get(p, "radius", def)) / 100.0f * std::min(f->img->width, f->img->height) * 0.5f; }

bool proc_polygon(void*, FilterInData* f, const Prop& p) {
  const int n    = std::max(3, std::min(64, (int)get(p, "sides", 6)));
  const float rd = std::max(0.0f, get(p, "round", 0));
  const float r  = radius_px(f, p, 70);
  const auto pts = star_points(n, std::max(0.0f, r - rd), std::max(0.0f, r - rd));
  return draw_sdf(f, p, 8, [&](float u, float v) { return sd_poly(pts, u, v) - rd; });
}
bool proc_star(void*, FilterInData* f, const Prop& p) {
  const int n       = std::max(2, std::min(64, (int)get(p, "points", 5)));
  const float rd    = std::max(0.0f, get(p, "round", 0));
  const float r     = std::max(0.0f, radius_px(f, p, 80) - rd);
  const float ratio = std::max(0.01f, std::min(0.999f, get(p, "inner", 45) / 100.0f));
  const auto pts    = star_points(n, r, r * ratio);
  return draw_sdf(f, p, 8, [&](float u, float v) { return sd_poly(pts, u, v) - rd; });
}
bool proc_superellipse(void*, FilterInData* f, const Prop& p) {
  const float hw = std::max(0.5f, get(p, "width", 60) / 200.0f * f->img->width), hh = std::max(0.5f, get(p, "height", 60) / 200.0f * f->img->height);
  const float n = std::max(0.2f, get(p, "exponent", 4)), rad = get(p, "radius", 0);
  if(rad > 0) return draw_sdf(f, p, 8, [&](float u, float v) { return sd_round_box(u, v, hw, hh, rad); });
  return draw_sdf(f, p, 8, [&](float u, float v) {
    const float x = std::fabs(u) / hw, y = std::fabs(v) / hh;
    const float m = std::max(x, y);
    if(m <= 1e-6f) return -std::min(hw, hh);
    // k = (x^n + y^n)^(1/n)。勾配の大きさで割って距離に近似する
    const float a = std::pow(x / m, n), b = std::pow(y / m, n), s = std::pow(a + b, 1 / n), k = m * s;
    const float gx = std::pow(x / k, n - 1) / hw, gy = std::pow(y / k, n - 1) / hh;
    return (k - 1) / std::max(1e-4f, std::min(10.0f, std::hypot(gx, gy)));
  });
}
bool proc_sector(void*, FilterInData* f, const Prop& p) {
  const float unit  = std::min(f->img->width, f->img->height) * 0.5f;
  const float outer = std::max(0.0f, get(p, "outer", 80)) / 100 * unit, inner = std::max(0.0f, std::min(get(p, "inner", 40) / 100 * unit, outer));
  const float speed = get(p, "speed", 0) * fx::time_sec(f);
  const float start = (get(p, "start", -90) + speed) * kPi / 180, sweep = std::max(0.0f, std::min(360.0f, get(p, "sweep", 270))) * kPi / 180;
  const float mid = start + sweep * 0.5f, cm = std::cos(mid), sm = std::sin(mid), half = sweep * 0.5f;
  const float chs = std::cos(half), shs = std::sin(half);
  return draw_sdf(f, p, 6, [&](float u, float v) {
    const float r    = std::hypot(u, v);
    const float ring = std::max(r - outer, inner - r);
    if(half >= kPi - 1e-4f) return ring;
    // 扇の中心線を基準にした角度範囲の距離
    const float a = u * cm + v * sm, b = std::fabs(-u * sm + v * cm);
    const float edge = b * chs - a * shs; // 境界の直線からの距離(正が外側)
    const float t    = a * chs + b * shs;
    const float ang  = t < 0 ? (std::atan2(b, a) > half ? r : -r) : edge;
    return std::max(ring, ang);
  });
}
bool proc_ring(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m  = fx::view(f->img);
  const float unit = std::min(m.cols, m.rows) * 0.5f;
  const float rx = std::max(1.0f, get(p, "width", 70) / 100 * unit), ry = std::max(1.0f, get(p, "height", 70) / 100 * unit);
  const float th = std::max(0.0f, get(p, "thickness", 30)), soft = std::max(0.0f, get(p, "softness", 0));
  const float cx = m.cols * get(p, "center_x", 50) / 100, cy = m.rows * get(p, "center_y", 50) / 100;
  const Col c = col(p, "color", 90, 220, 255);
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        const float u = x + 0.5f - cx, v = y + 0.5f - cy;
                        const float k = std::hypot(u / rx, v / ry), g = std::hypot(u / (rx * rx), v / (ry * ry));
                        const float d = g > 1e-9f ? k * (k - 1) / g : -std::min(rx, ry);
                        const float a = cover(std::fabs(d) - th * 0.5f, soft);
                        return px(c, th > 0 ? a : 0);
                      }),
                p, kNormal);
}

// 対象の不透明部分の外接矩形の背面に図形を敷く。はみ出す場合は画像を広げる
bool proc_back_shape(void*, FilterInData* f, const Prop& p) {
  cv::Mat m          = fx::view(f->img);
  const cv::Rect box = cv::boundingRect(alpha_of(m));
  if(box.empty()) return true;
  const float pad = std::max(-500.0f, std::min(1000.0f, get(p, "padding", 30))), lw = std::max(0.0f, get(p, "line", 0)), rad = get(p, "radius", 30);
  const int shape = fx::get_choice(p, "shape", 0);
  float hw = std::max(1.0f, box.width * 0.5f + pad), hh = std::max(1.0f, box.height * 0.5f + pad);
  if(shape == 1) hw *= 1.414f, hh *= 1.414f; // 楕円・菱形は矩形を内包する大きさ
  if(shape == 2) hw *= 2, hh *= 2;
  const float cx = box.x + box.width * 0.5f, cy = box.y + box.height * 0.5f;
  const int ex = std::min(2000, std::max(0, (int)std::ceil(std::max(hw + lw - cx, cx + hw + lw - m.cols)))), ey = std::min(2000, std::max(0, (int)std::ceil(std::max(hh + lw - cy, cy + hh + lw - m.rows))));
  cv::Mat canvas;
  cv::copyMakeBorder(m, canvas, ey, ey, ex, ex, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0, 0));
  const Col fill = col(p, "fill", 30, 60, 130), line = col(p, "line_color", 255, 255, 255);
  const float ox = cx + ex, oy = cy + ey;
  const cv::Mat layer = shade(canvas.cols, canvas.rows, [&](int x, int y) {
    const float u = x + 0.5f - ox, v = y + 0.5f - oy;
    float d;
    if(shape == 1) {
      const float k = std::hypot(u / hw, v / hh), g = std::hypot(u / (hw * hw), v / (hh * hh));
      d = g > 1e-9f ? k * (k - 1) / g : -hh;
    } else if(shape == 2) {
      d = (std::fabs(u) * hh + std::fabs(v) * hw - hw * hh) / std::hypot(hw, hh);
    } else
      d = sd_round_box(u, v, hw, hh, rad);
    return fill_line(d, fill, line, lw);
  });
  composite(canvas, layer, kBehind, get(p, "opacity", 100) / 100.0f);
  // Image::set_cv_imgはimage.cpp経由でTracy(非PIC)を引き込みリンクできないので、インラインのresizeで書き戻す
  f->img->resize(canvas.cols, canvas.rows);
  canvas.copyTo(fx::view(f->img));
  f->img->has_alpha = true;
  return true;
}

bool proc_radio(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m  = fx::view(f->img);
  const float diag = std::hypot((float)m.cols, (float)m.rows) * 0.5f;
  const float freq = std::max(0.05f, get(p, "frequency", 2)), speed = std::max(1.0f, get(p, "speed", 200)), w = std::max(0.0f, get(p, "width", 10)), fade = clamp01(get(p, "fade", 80) / 100.0f);
  const float maxr = std::max(1.0f, get(p, "max_radius", 100) / 100.0f * diag), rot = get(p, "rotation", 0) * kPi / 180, t = fx::time_sec(f);
  const int sides = (int)get(p, "sides", 0);
  const float cx = m.cols * get(p, "center_x", 50) / 100, cy = m.rows * get(p, "center_y", 50) / 100, gap = speed / freq;
  const Col c = col(p, "color", 120, 230, 255);
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        const float u = x + 0.5f - cx, v = y + 0.5f - cy;
                        float r = std::hypot(u, v);
                        if(sides >= 3) { // 正多角形の「半径」
                          const float step = 2 * kPi / sides;
                          const float a    = std::atan2(v, u) - rot + kPi / 2;
                          r *= std::cos(a - step * std::floor(a / step) - step * 0.5f) / std::cos(step * 0.5f);
                        }
                        const float phase = fract((speed * t - r) / gap) * gap; // 直近の波面からの距離
                        const float d     = std::min(phase, gap - phase);
                        float a           = w > 0 ? cover(d - w * 0.5f) : 0;
                        a *= 1 - fade * clamp01(r / maxr);
                        if(r > maxr || r > speed * t + w * 0.5f + gap * freq) a = 0;
                        return px(c, a);
                      }),
                p, kNormal);
}

bool proc_random_shapes(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const int count = std::max(0, std::min(2000, (int)get(p, "count", 40))), seed = (int)get(p, "seed", 1), type = fx::get_choice(p, "type", 0);
  const float size = std::max(1.0f, get(p, "size", 80)), rate = std::max(0.0f, get(p, "rate", 4)), lw = get(p, "line", 0);
  const int step      = (int)std::floor(fx::time_sec(f) * rate);
  const Col base      = col(p, "color", 255, 255, 255, 200);
  const bool colorful = fx::get_check(p, "colorful", true);
  cv::Mat layer(m.size(), CV_8UC4, cv::Scalar(0, 0, 0, 0));
  for(int i = 0; i < count; i++) {
    auto rnd      = [&](int k) { return fx::hash01(i, step, seed * 16 + k); };
    const float x = rnd(0) * m.cols, y = rnd(1) * m.rows, s = size * (0.2f + 0.8f * rnd(2));
    const Col c = colorful ? hsv(rnd(3), 0.75f, 1, base.a) : base;
    const cv::Scalar sc(c.r, c.g, c.b, c.a * 255);
    const int kind  = type == 0 ? (int)(rnd(4) * 3) : type - 1;
    const int thick = lw >= 1 ? std::min(255, (int)lw) : cv::FILLED;
    if(kind == 0)
      cv::circle(layer, fixed_pt(x, y), cvRound(s * 0.5f * 16), sc, thick, cv::LINE_AA, 4);
    else if(kind == 1) {
      const cv::Point a = fixed_pt(x - s * 0.5f, y - s * 0.5f * rnd(5) - 2), b = fixed_pt(x + s * 0.5f, y + s * 0.5f * rnd(5) + 2);
      cv::rectangle(layer, a, b, sc, thick, cv::LINE_AA, 4);
    } else {
      const float ang = rnd(5) * kPi;
      cv::line(layer, fixed_pt(x - std::cos(ang) * s, y - std::sin(ang) * s), fixed_pt(x + std::cos(ang) * s, y + std::sin(ang) * s), sc, std::max(1, std::min(255, (int)(lw >= 1 ? lw : s * 0.08f))), cv::LINE_AA, 4);
    }
  }
  return finish(f, layer, p, kNormal);
}

} // namespace

#define SHAPE_PARAMS(width)                                                                                                                                                                                                                                                                                \
  fx::num("center_x", "中心X(%)", 50, -100, 200), fx::num("center_y", "中心Y(%)", 50, -100, 200), fx::num("rotation", "回転", 0, -3600, 3600), fx::color("fill", "塗りの色", 255, 200, 40), fx::color("line_color", "線の色", 255, 255, 255), fx::num("line", "線の太さ", width, 0, 500),                  \
    fx::num("softness", "ぼけ", 0, 0, 500), mode_param(kNormal), opacity_param()

void reg_shapes(mu::ABIContext* abi) {
  fx::add(abi, 0x26200, "多角形描画", "正多角形を描く", {fx::num("sides", "頂点数", 6, 3, 64, 0.1f), fx::num("radius", "半径(%)", 70, 0, 400), fx::num("round", "角の丸み", 0, 0, 500), SHAPE_PARAMS(8)}, &proc_polygon);
  fx::add(abi, 0x26201, "星形描画", "星型・星芒形を描く", {fx::num("points", "先端の数", 5, 2, 64, 0.1f), fx::num("radius", "半径(%)", 80, 0, 400), fx::num("inner", "内側の比率(%)", 45, 1, 100), fx::num("round", "角の丸み", 0, 0, 500), SHAPE_PARAMS(8)}, &proc_star);
  fx::add(abi, 0x26202, "スーパー楕円", "角の丸みを連続的に変える図形", {fx::num("width", "幅(%)", 60, 0, 400), fx::num("height", "高さ(%)", 60, 0, 400), fx::num("exponent", "指数", 4, 0.2f, 40, 0.05f), fx::num("radius", "角丸半径(0で指数を使う)", 0, 0, 2000), SHAPE_PARAMS(8)}, &proc_superellipse);
  fx::add(abi, 0x26203, "扇形描画", "開始角と角度を持つ扇形と弧",
          {fx::num("start", "開始角", -90, -3600, 3600), fx::num("sweep", "角度", 270, 0, 360), fx::num("speed", "回転速度(度/秒)", 0, -720, 720), fx::num("inner", "内半径(%)", 40, 0, 400), fx::num("outer", "外半径(%)", 80, 0, 400), SHAPE_PARAMS(6)}, &proc_sector);
  fx::add(abi, 0x26204, "リング描画", "太さと柔らかさを持つ輪を描く",
          {fx::num("center_x", "中心X(%)", 50, -100, 200), fx::num("center_y", "中心Y(%)", 50, -100, 200), fx::num("width", "幅(%)", 70, 0, 400), fx::num("height", "高さ(%)", 70, 0, 400), fx::num("thickness", "太さ", 30, 0, 1000), fx::num("softness", "ぼけ", 0, 0, 500),
           fx::color("color", "色", 90, 220, 255), mode_param(kNormal), opacity_param()},
          &proc_ring);
  fx::add(
    abi, 0x26205, "背景図形", "対象の背面に角丸矩形・楕円・菱形を敷く",
    {fx::choice("shape", "形", 0, "角丸矩形|楕円|菱形"), fx::num("padding", "余白", 30, -500, 1000), fx::num("radius", "角丸半径", 30, 0, 2000), fx::color("fill", "塗りの色", 30, 60, 130), fx::color("line_color", "線の色", 255, 255, 255), fx::num("line", "線の太さ", 6, 0, 200), opacity_param()},
    &proc_back_shape);
  fx::add(abi, 0x26206, "電波", "中心から円や多角形の波が広がる",
          {fx::num("center_x", "中心X(%)", 50, -100, 200), fx::num("center_y", "中心Y(%)", 50, -100, 200), fx::num("frequency", "波の数/秒", 2, 0.05f, 30, 0.05f), fx::num("speed", "広がる速さ(px/秒)", 300, 1, 5000), fx::num("sides", "角数(0で円)", 0, 0, 32, 0.1f),
           fx::num("rotation", "回転", 0, -360, 360), fx::num("width", "線の太さ", 10, 0, 500), fx::num("max_radius", "最大半径(%)", 100, 1, 400), fx::num("fade", "減衰", 80, 0, 100), fx::color("color", "色", 120, 230, 255), mode_param(kNormal), opacity_param()},
          &proc_radio);
  fx::add(abi, 0x26207, "ランダム図形", "時間で切り替わる乱数の図形や線",
          {fx::choice("type", "種類", 0, "混在|円|四角|線"), fx::num("count", "個数", 40, 0, 2000), fx::num("size", "大きさ", 80, 1, 2000), fx::num("rate", "切替回数/秒", 4, 0, 60, 0.1f), fx::num("line", "線の太さ(0で塗り)", 0, 0, 100), fx::check("colorful", "色をばらつかせる", true),
           fx::color("color", "色", 255, 255, 255, 200), fx::num("seed", "乱数の種", 1, 0, 9999), mode_param(kNormal), opacity_param()},
          &proc_random_shapes);
}

} // namespace gen
