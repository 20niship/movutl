// 線の描画
#include "gen_common.hpp"

namespace gen {
namespace {

int step_of(const FilterInData* f, float rate) { return (int)std::floor(fx::time_sec(f) * std::max(0.0f, rate)); }

bool proc_concentration(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const int count = std::max(1, std::min(1000, (int)get(p, "count", 90))), seed = (int)get(p, "seed", 0);
  const float cx = m.cols * get(p, "center_x", 50) / 100, cy = m.rows * get(p, "center_y", 50) / 100;
  const float inner = get(p, "inner", 45) / 100.0f, width = std::max(0.0f, get(p, "width", 40)), jitter = get(p, "jitter", 40) / 100.0f;
  const int step = step_of(f, get(p, "speed", 12));
  const float R  = std::hypot((float)m.cols, (float)m.rows);
  cv::Mat mask(m.size(), CV_8UC1, cv::Scalar(0));
  for(int i = 0; i < count; i++) {
    auto rnd       = [&](int k) { return fx::hash01(i, step, seed * 8 + k); };
    const float a  = 2 * kPi * (i + rnd(0)) / count;
    const float r0 = std::max(0.0f, inner * (1 + jitter * (rnd(1) - 0.5f) * 2)) * 0.5f;
    const float tx = cx + std::cos(a) * r0 * m.cols, ty = cy + std::sin(a) * r0 * m.rows; // 内側は画面比の楕円
    const float ux = std::cos(a), uy = std::sin(a), hw = width * 0.5f * (0.2f + rnd(2));
    const cv::Point pts[3] = {fixed_pt(tx, ty), fixed_pt(tx + ux * R - uy * hw, ty + uy * R + ux * hw), fixed_pt(tx + ux * R + uy * hw, ty + uy * R - ux * hw)};
    cv::fillConvexPoly(mask, pts, 3, cv::Scalar(255), cv::LINE_AA, 4);
  }
  return finish(f, colorize(mask, col(p, "color", 0, 0, 0)), p, kNormal);
}

bool proc_falling(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const int count = std::max(0, std::min(2000, (int)get(p, "count", 80))), seed = (int)get(p, "seed", 0);
  const float ang = get(p, "angle", 0) * kPi / 180, len = std::max(1.0f, get(p, "length", 250)), speed = get(p, "speed", 1500), width = std::max(1.0f, get(p, "width", 4));
  const float cs = std::cos(ang), sn = std::sin(ang), R = std::hypot((float)m.cols, (float)m.rows), t = fx::time_sec(f);
  const float span = R + len * 2;
  cv::Mat mask(m.size(), CV_8UC1, cv::Scalar(0));
  for(int i = 0; i < count; i++) {
    auto rnd      = [&](int k) { return fx::hash01(i, k, seed); };
    const float l = len * (0.3f + 0.7f * rnd(0)), off = (rnd(1) - 0.5f) * R;
    const float head = fract(rnd(2) + t * speed * (0.6f + 0.8f * rnd(3)) / span) * span - span * 0.5f;
    // 尾に向かって細く薄くする
    constexpr int kSeg = 8;
    for(int s = 0; s < kSeg; s++) {
      const float u0 = head - l * s / kSeg, u1 = head - l * (s + 1) / kSeg, k = 1 - (float)s / kSeg;
      line_aa(mask, {m.cols * 0.5f + cs * u0 - sn * off, m.rows * 0.5f + sn * u0 + cs * off}, {m.cols * 0.5f + cs * u1 - sn * off, m.rows * 0.5f + sn * u1 + cs * off}, width * k, (int)(255 * k));
    }
  }
  return finish(f, colorize(mask, col(p, "color", 255, 255, 255)), p, kNormal);
}

bool proc_waveform(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const int n = std::max(2, std::min(1024, (int)get(p, "points", 64))), style = fx::get_choice(p, "style", 0), seed = (int)get(p, "seed", 0);
  const float amp = get(p, "height", 40) / 100.0f * m.rows * 0.5f, width = std::max(1.0f, get(p, "width", 5)), t = fx::time_sec(f) * get(p, "speed", 1);
  const float cy = m.rows * get(p, "center_y", 50) / 100, len = get(p, "length", 90) / 100.0f * m.cols, x0 = (m.cols - len) * 0.5f, dx = len / n;
  auto level = [&](int i) { return fbm(i * 0.23f, t * 3, 0.5f, 3, 0.6f, seed) * 2 - 1; };
  cv::Mat mask(m.size(), CV_8UC1, cv::Scalar(0));
  cv::Point2f prev;
  for(int i = 0; i < n; i++) {
    const float x = x0 + (i + 0.5f) * dx, env = std::sin(kPi * (i + 0.5f) / n);
    const float v = clamp01(std::fabs(level(i)) * 2.2f) * env;
    if(style == 0) {
      const cv::Point2f q(x, cy - amp * level(i) * 2 * env);
      if(i > 0) line_aa(mask, prev, q, width);
      prev = q;
    } else if(style == 1) { // 上下対称の棒
      line_aa(mask, {x, cy - amp * v}, {x, cy + amp * v}, std::min(width, dx * 0.7f));
    } else if(style == 2) { // 下から伸びるスペクトラム
      const float bw = std::max(1.0f, dx * 0.7f);
      cv::rectangle(mask, fixed_pt(x - bw * 0.5f, cy - amp * v * 2), fixed_pt(x + bw * 0.5f, cy), cv::Scalar(255), cv::FILLED, cv::LINE_AA, 4);
    } else
      cv::circle(mask, fixed_pt(x, cy - amp * level(i) * 2 * env), cvRound(width * 16), cv::Scalar(255), cv::FILLED, cv::LINE_AA, 4);
  }
  const Col c = col(p, "color", 80, 255, 180);
  return finish(f, colorize(mask, c, get(p, "glow", 10), c), p, kNormal);
}

bool proc_lissajous(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const float a = get(p, "ratio_x", 3), b = get(p, "ratio_y", 4), t = fx::time_sec(f) * get(p, "speed", 30);
  const float phase = (get(p, "phase", 0) + t) * kPi / 180, sx = get(p, "size_x", 70) / 200.0f * m.cols, sy = get(p, "size_y", 70) / 200.0f * m.rows;
  const float width = std::max(1.0f, get(p, "width", 5)), draw = clamp01(get(p, "draw", 100) / 100.0f);
  constexpr int kN = 1500;
  cv::Mat mask(m.size(), CV_8UC1, cv::Scalar(0));
  std::vector<cv::Point> pts;
  for(int i = 0; i <= (int)(kN * draw); i++) {
    const float s = 2 * kPi * i / kN;
    pts.push_back(fixed_pt(m.cols * 0.5f + sx * std::sin(a * s + phase), m.rows * 0.5f + sy * std::sin(b * s)));
  }
  if(pts.size() > 1) cv::polylines(mask, pts, false, cv::Scalar(255), std::min(255, (int)width), cv::LINE_AA, 4);
  const Col c = col(p, "color", 255, 120, 220);
  return finish(f, colorize(mask, c, get(p, "glow", 15), c), p, kNormal);
}

// 輪郭に沿った点列。不透明部分の輪郭を使い、全面が不透明なら画像の縁を使う
struct Path {
  std::vector<cv::Point2f> pts;
  std::vector<float> len; // 先頭からの道のり
  float total() const { return len.empty() ? 0 : len.back(); }
  cv::Point2f at(float s) const {
    const size_t i = std::max<size_t>(1, std::min(len.size() - 1, (size_t)(std::lower_bound(len.begin(), len.end(), s) - len.begin())));
    const float k  = (s - len[i - 1]) / std::max(1e-6f, len[i] - len[i - 1]);
    return pts[i - 1] + (pts[i] - pts[i - 1]) * clamp01(k);
  }
};
std::vector<Path> contour_paths(const cv::Mat& m, float inset) {
  cv::Mat bin;
  cv::compare(alpha_of(m), 127, bin, cv::CMP_GT);
  std::vector<std::vector<cv::Point>> cs;
  cv::Mat padded;
  cv::copyMakeBorder(bin, padded, 1, 1, 1, 1, cv::BORDER_CONSTANT, cv::Scalar(0));
  cv::findContours(padded, cs, cv::RETR_LIST, cv::CHAIN_APPROX_TC89_L1, {-1, -1});
  std::vector<Path> out;
  const bool full = cs.size() == 1 && cv::countNonZero(bin) == (int)bin.total();
  for(auto& c : cs) {
    if(c.size() < 2) continue;
    Path path;
    for(auto& q : c) {
      cv::Point2f v(q.x + 0.5f, q.y + 0.5f);
      if(full) v.x = std::max(inset, std::min(m.cols - inset, v.x)), v.y = std::max(inset, std::min(m.rows - inset, v.y));
      path.pts.push_back(v);
    }
    path.pts.push_back(path.pts.front());
    float l = 0;
    for(size_t i = 0; i < path.pts.size(); i++) {
      if(i > 0) l += std::hypot(path.pts[i].x - path.pts[i - 1].x, path.pts[i].y - path.pts[i - 1].y);
      path.len.push_back(l);
    }
    if(l > 0) out.push_back(std::move(path));
    if(out.size() >= 500) break;
  }
  return out;
}
// 道のり[from, to]の部分を描く
void stroke_range(cv::Mat& mask, const Path& path, float from, float to, float width) {
  if(to <= from) return;
  const float step = 4;
  cv::Point2f prev = path.at(from);
  for(float s = from + step;; s += step) {
    const cv::Point2f q = path.at(std::min(s, to));
    line_aa(mask, prev, q, width);
    prev = q;
    if(s >= to) break;
  }
}

bool proc_stroke(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m   = fx::view(f->img);
  const float width = std::max(1.0f, get(p, "width", 12)), dash = std::max(0.0f, get(p, "dash", 0));
  const float progress = clamp01(get(p, "progress", 100) / 100.0f * (get(p, "duration", 1) > 0 ? clamp01(fx::time_sec(f) / get(p, "duration", 1)) : 1.0f));
  cv::Mat mask(m.size(), CV_8UC1, cv::Scalar(0));
  for(const auto& path : contour_paths(m, width * 0.5f)) {
    const float end = path.total() * progress;
    if(dash < 1) {
      stroke_range(mask, path, 0, end, width);
      continue;
    }
    for(float s = 0; s < end; s += dash * 2) stroke_range(mask, path, s, std::min(end, s + dash), width);
  }
  return finish(f, colorize(mask, col(p, "color", 255, 255, 255)), p, kNormal);
}

bool proc_vegas(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m    = fx::view(f->img);
  const int seg      = std::max(1, std::min(200, (int)get(p, "segments", 4)));
  const float length = clamp01(get(p, "length", 50) / 100.0f), width = std::max(1.0f, get(p, "width", 10));
  const float rot = get(p, "rotation", 0) / 360.0f + fx::time_sec(f) * get(p, "speed", 0.3f);
  cv::Mat mask(m.size(), CV_8UC1, cv::Scalar(0));
  for(const auto& path : contour_paths(m, width * 0.5f)) {
    const float total = path.total(), unit = total / seg, l = unit * length;
    for(int i = 0; i < seg; i++) {
      const float s = fract((i + 0.0f) / seg + rot) * total;
      stroke_range(mask, path, s, std::min(total, s + l), width);
      if(s + l > total) stroke_range(mask, path, 0, s + l - total, width);
    }
  }
  const Col c = col(p, "color", 255, 240, 120);
  return finish(f, colorize(mask, c, get(p, "glow", 16), col(p, "glow_color", 255, 140, 30)), p, kNormal);
}

bool proc_scribble(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const float ang = get(p, "angle", 45) * kPi / 180, sp = std::max(3.0f, get(p, "spacing", 18)), width = std::max(1.0f, get(p, "width", 8)), wig = get(p, "wiggle", 12);
  const int step = step_of(f, get(p, "rate", 8)), seed = (int)get(p, "seed", 0);
  const float cs = std::cos(ang), sn = std::sin(ang), R = std::hypot((float)m.cols, (float)m.rows) * 0.5f;
  const float seg = std::max(30.0f, sp * 2);
  cv::Mat mask(m.size(), CV_8UC1, cv::Scalar(0));
  const int rows = (int)std::min(2000.0f, 2 * R / sp) + 1;
  for(int r = 0; r < rows; r++) {
    const float v = -R + r * sp;
    cv::Point2f prev;
    int i = 0;
    for(float u = -R; u <= R + seg; u += seg, i++) {
      // 往復するジグザグを少し乱して手描き風にする
      const float jv = v + ((i & 1) ? sp * 0.6f : -sp * 0.2f) + (fx::hash01(i, r, seed + step * 13) - 0.5f) * wig * 2;
      const float ju = u + (fx::hash01(r, i, seed + step * 17 + 1) - 0.5f) * wig * 2;
      const cv::Point2f q(m.cols * 0.5f + cs * ju - sn * jv, m.rows * 0.5f + sn * ju + cs * jv);
      if(i > 0) line_aa(mask, prev, q, width);
      prev = q;
    }
  }
  const bool inside = fx::get_check(p, "inside", true);
  cv::Mat layer     = colorize(mask, col(p, "color", 40, 90, 255));
  if(inside) {
    cv::Mat a = alpha_of(layer), src = alpha_of(m);
    cv::multiply(a, src, a, 1.0 / 255);
    cv::insertChannel(a, layer, 3);
  }
  if(fx::get_check(p, "keep", false)) return finish(f, layer, p, kNormal);
  cv::Mat view = fx::view(f->img);
  composite(view, layer, kReplace, get(p, "opacity", 100) / 100.0f);
  return true;
}

} // namespace

void reg_lines(mu::ABIContext* abi) {
  fx::add(abi, 0x26300, "集中線", "周囲から中心へ向かう線",
          {fx::num("count", "本数", 90, 1, 1000), fx::num("inner", "空白の大きさ(%)", 60, 0, 200), fx::num("width", "線の太さ", 40, 0, 500), fx::num("jitter", "長さのばらつき(%)", 40, 0, 100), fx::num("speed", "切替回数/秒", 12, 0, 60, 0.1f), fx::num("center_x", "中心X(%)", 50, -100, 200),
           fx::num("center_y", "中心Y(%)", 50, -100, 200), fx::color("color", "色", 0, 0, 0), fx::num("seed", "乱数の種", 0, 0, 9999), mode_param(kNormal), opacity_param()},
          &proc_concentration);
  fx::add(abi, 0x26301, "流線", "一方向に流れるスピード線",
          {fx::num("angle", "向き", 0, -360, 360), fx::num("count", "本数", 80, 0, 2000), fx::num("length", "長さ", 250, 1, 3000), fx::num("speed", "速度(px/秒)", 1500, -10000, 10000), fx::num("width", "太さ", 4, 1, 100), fx::color("color", "色", 255, 255, 255),
           fx::num("seed", "乱数の種", 0, 0, 9999), mode_param(kNormal), opacity_param()},
          &proc_falling);
  fx::add(abi, 0x26302, "波形描画", "時間で動く擬似波形やスペクトラム状の線",
          {fx::choice("style", "形式", 1, "折れ線|対称バー|スペクトラム|点"), fx::num("points", "点の数", 64, 2, 1024), fx::num("height", "高さ(%)", 60, 0, 200), fx::num("length", "幅(%)", 90, 0, 100), fx::num("center_y", "位置Y(%)", 50, -100, 200), fx::num("width", "太さ", 8, 1, 100),
           fx::num("speed", "速度", 1, -20, 20, 0.05f), fx::color("color", "色", 80, 255, 180), fx::num("glow", "光彩", 10, 0, 100), fx::num("seed", "乱数の種", 0, 0, 9999), mode_param(kNormal), opacity_param()},
          &proc_waveform);
  fx::add(abi, 0x26303, "リサージュ曲線", "周波数比で描く曲線",
          {fx::num("ratio_x", "周波数比X", 3, 0, 50, 0.01f), fx::num("ratio_y", "周波数比Y", 4, 0, 50, 0.01f), fx::num("phase", "位相", 0, -3600, 3600), fx::num("speed", "位相の速度(度/秒)", 30, -720, 720), fx::num("size_x", "幅(%)", 70, 0, 200), fx::num("size_y", "高さ(%)", 70, 0, 200),
           fx::num("draw", "描画量(%)", 100, 0, 100), fx::num("width", "太さ", 5, 1, 200), fx::color("color", "色", 255, 120, 220), fx::num("glow", "光彩", 15, 0, 100), mode_param(kNormal), opacity_param()},
          &proc_lissajous);
  fx::add(abi, 0x26304, "ストローク描画", "輪郭に沿って線を描き進める",
          {fx::num("width", "太さ", 12, 1, 200), fx::num("progress", "進行(%)", 100, 0, 100), fx::num("duration", "描き切る秒数(0で即時)", 1, 0, 600, 0.05f), fx::num("dash", "破線の長さ(0で実線)", 0, 0, 1000), fx::color("color", "色", 255, 255, 255), mode_param(kNormal), opacity_param()},
          &proc_stroke);
  fx::add(abi, 0x26305, "輪郭を走る光", "輪郭に沿って線分が回る",
          {fx::num("segments", "線分の数", 4, 1, 200, 0.2f), fx::num("length", "線分の長さ(%)", 50, 0, 100), fx::num("rotation", "回転", 0, -3600, 3600), fx::num("speed", "回転数/秒", 0.3f, -20, 20, 0.01f), fx::num("width", "太さ", 10, 1, 200), fx::color("color", "色", 255, 240, 120),
           fx::num("glow", "光彩", 16, 0, 100), fx::color("glow_color", "光彩の色", 255, 140, 30), mode_param(kNormal), opacity_param()},
          &proc_vegas);
  fx::add(abi, 0x26306, "落書き塗り", "手描きの線で塗りつぶす",
          {fx::num("angle", "角度", 45, -360, 360), fx::num("spacing", "線の間隔", 18, 3, 500), fx::num("width", "線の太さ", 8, 1, 200), fx::num("wiggle", "揺らぎ", 12, 0, 200), fx::num("rate", "揺れる回数/秒", 8, 0, 60, 0.1f), fx::color("color", "色", 40, 90, 255),
           fx::check("inside", "図形の内側だけ", true), fx::check("keep", "元の画像を残す", false), fx::num("seed", "乱数の種", 0, 0, 9999), mode_param(kNormal), opacity_param()},
          &proc_scribble);
}

} // namespace gen
