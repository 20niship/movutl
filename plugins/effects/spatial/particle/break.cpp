// 画像そのものを分割して動かす: 破片化、点への分解、格子分割、三角ポリゴン
#include "particle.hpp"

namespace particle {
namespace {

inline float progress_of(mu::FilterInData* f, const cutil::Prop& p, float def) { return std::max(0.0f, (fx::get(p, "amount", def) + fx::get(p, "speed", 0) * fx::time_sec(f)) / 100); }

// 画像を三角形の網に分ける。格子点は乱数で少しずらす。fnは(番号, 三角形の3頂点)
template <class Fn> void triangles(const cv::Mat& src, float piece, const Rand& r, Fn fn) {
  const int nx = std::clamp((int)std::ceil(src.cols / piece), 1, 80), ny = std::clamp((int)std::ceil(src.rows / piece), 1, 80);
  auto at = [&](int i, int j) {
    cv::Point2f q((float)src.cols * i / nx, (float)src.rows * j / ny);
    if(i > 0 && i < nx) q.x += r.signed1(i + j * (nx + 1), 20) * 0.35f * src.cols / nx;
    if(j > 0 && j < ny) q.y += r.signed1(i + j * (nx + 1), 21) * 0.35f * src.rows / ny;
    return q;
  };
  int k = 0;
  for(int j = 0; j < ny; j++)
    for(int i = 0; i < nx; i++) {
      const cv::Point2f a = at(i, j), b = at(i + 1, j), c = at(i + 1, j + 1), d = at(i, j + 1);
      const bool flip         = r(i + j * nx, 22) < 0.5f;
      const cv::Point2f t1[3] = {a, b, flip ? c : d}, t2[3] = {flip ? a : b, c, d};
      fn(k++, t1);
      fn(k++, t2);
    }
}

bool pixel_polly(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float prog = progress_of(f, p, 30), piece = std::max(8.0f, fx::get(p, "piece", 90));
  const float grav = fx::get(p, "gravity", 500), force = fx::get(p, "force", 500), spin = fx::get(p, "spin", 3), margin = fx::get(p, "margin", 100);
  const Rand r      = rand_of(p);
  const cv::Mat src = source(f);
  cv::Mat dst       = fx::padded(blank(src.cols, src.rows), margin, margin);
  const cv::Point2f o((dst.cols - src.cols) * 0.5f, (dst.rows - src.rows) * 0.5f), center(src.cols * 0.5f, src.rows * 0.5f);
  triangles(src, piece, r, [&](int k, const cv::Point2f s[3]) {
    const cv::Point2f g    = (s[0] + s[1] + s[2]) * (1.0f / 3);
    cv::Point2f dir        = g - center;
    const float len        = std::max(1.0f, (float)cv::norm(dir));
    const cv::Point2f move = dir * (force * r.range(k, 0, 0.3f, 1.0f) * prog / len) + cv::Point2f(0, grav * prog * prog);
    const float a = spin * r.signed1(k, 1) * prog, flip = std::cos(r.range(k, 2, 1, 4) * PI * prog); // 回りながら裏返る
    cv::Point2f d[3];
    for(int i = 0; i < 3; i++) {
      const cv::Point2f q = s[i] - g;
      d[i]                = g + o + move + cv::Point2f(q.x * std::cos(a) - q.y * std::sin(a), (q.x * std::sin(a) + q.y * std::cos(a)) * flip);
    }
    fx::triangle(dst, src, d, s, 1.0f, prog > 0 ? 0.55f + 0.45f * std::abs(flip) : 1.0f);
  });
  return fx::output(f, dst);
}

bool scatterize(void*, mu::FilterInData* f, const cutil::Prop& p) {
  // 進行度が100を超えると戻り始め、200で元に戻る
  float prog       = fx::fold(progress_of(f, p, 40), 1.0f, fx::Edge::Mirror);
  const float dist = fx::get(p, "distance", 250), twist = fx::get(p, "twist", 90), grain = std::clamp(fx::get(p, "grain", 4), 1.0f, 100.0f);
  const Rand r      = rand_of(p);
  const cv::Mat src = source(f);
  const int g       = (int)grain;
  cv::Mat dst       = fx::padded(blank(src.cols, src.rows), dist * prog, dist * prog);
  const float ox = (dst.cols - src.cols) * 0.5f, oy = (dst.rows - src.rows) * 0.5f, cx = src.cols * 0.5f, cy = src.rows * 0.5f;
  for(int y = 0; y < src.rows; y += g)
    for(int x = 0; x < src.cols; x += g) {
      const cv::Vec4b c = src.at<cv::Vec4b>(std::min(y + g / 2, src.rows - 1), std::min(x + g / 2, src.cols - 1));
      if(c[3] == 0) continue;
      const int k = x / g + (y / g) * 8192;
      // 粒ごとに出発がずれる
      const float u = fx::smooth(0, 1, fx::clamp01(prog * 1.6f - r(k, 0) * 0.6f));
      const float a = r(k, 1) * 2 * PI, d = dist * std::sqrt(r(k, 2)) * u, tw = rad(twist) * u;
      const float px = x - cx, py = y - cy;
      const int dx = (int)std::lround(cx + px * std::cos(tw) - py * std::sin(tw) + std::cos(a) * d + ox), dy = (int)std::lround(cy + px * std::sin(tw) + py * std::cos(tw) + std::sin(a) * d + oy);
      const int size     = std::max(1, (int)std::lround(g * (1 - 0.4f * u)));
      const cv::Rect box = cv::Rect(dx, dy, size, size) & cv::Rect(0, 0, dst.cols, dst.rows);
      if(box.area() > 0) dst(box).setTo(cv::Scalar(c[0], c[1], c[2], c[3]));
    }
  return fx::output(f, dst);
}

bool object_split(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int cols = std::clamp((int)fx::get(p, "cols", 6), 1, 64), rows = std::clamp((int)fx::get(p, "rows", 4), 1, 64);
  const float spread = fx::get(p, "spread", 40) / 100, rot = fx::get(p, "rotate", 25), delay = fx::clamp01(fx::get(p, "delay", 0) / 100);
  const float prog   = progress_of(f, p, 100);
  const Rand r       = rand_of(p);
  const cv::Mat src  = source(f);
  const float margin = std::max(src.cols, src.rows) * std::abs(spread) / 2 + std::min(src.cols / cols, src.rows / rows) * 0.25f;
  cv::Mat dst        = fx::padded(blank(src.cols, src.rows), margin, margin);
  const float ox = (dst.cols - src.cols) * 0.5f, oy = (dst.rows - src.rows) * 0.5f;
  for(int j = 0; j < rows; j++)
    for(int i = 0; i < cols; i++) {
      const cv::Rect cell(src.cols * i / cols, src.rows * j / rows, src.cols * (i + 1) / cols - src.cols * i / cols, src.rows * (j + 1) / rows - src.rows * j / rows);
      if(cell.area() <= 0) continue;
      const int k   = j * cols + i;
      const float u = fx::clamp01((std::min(prog, 1.0f) - delay * k / (cols * rows)) / std::max(0.01f, 1 - delay));
      const float x = cell.x + cell.width * 0.5f, y = cell.y + cell.height * 0.5f;
      const cv::Mat part = src(cell);
      stamp(dst, part, x + ox + (x - src.cols * 0.5f) * spread * u, y + oy + (y - src.rows * 0.5f) * spread * u, 1.0f, rot * r.signed1(k, 0) * u);
    }
  return fx::output(f, dst);
}

bool random_tri(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float size = std::max(8.0f, fx::get(p, "size", 70)), rate = fx::clamp01(fx::get(p, "rate", 65) / 100), speed = fx::get(p, "speed", 2), shade = fx::clamp01(fx::get(p, "shade", 30) / 100);
  const float t     = fx::time_sec(f) * speed;
  const Rand r      = rand_of(p);
  const cv::Mat src = source(f);
  cv::Mat dst       = blank(src.cols, src.rows);
  triangles(src, size, r, [&](int k, const cv::Point2f s[3]) {
    const float u = r(k, 0) + t;
    const int gen = (int)std::floor(u); // 時間とともに出る面が入れ替わる
    if(fx::hash01(k, gen, r.seed + 5) >= rate) return;
    fx::triangle(dst, src, s, s, 1.0f, 1.0f + shade * (fx::hash01(k, gen, r.seed + 6) * 2 - 1));
  });
  return fx::output(f, dst);
}

} // namespace

void add_break(mu::ABIContext* abi, uint64_t g) {
  const auto seed  = fx::num("seed", "シード", 1, 0, 9999);
  auto amount      = [](float d) { return fx::num("amount", "進行度", d, 0, 200, 0.5f); };
  const auto speed = fx::num("speed", "自動で進む速さ(/秒)", 0, -500, 500);
  fx::add(abi, g++, "破片化", "三角の破片に割れて飛ぶ",
          {amount(30), speed, fx::num("piece", "破片の大きさ", 90, 8, 500), fx::num("gravity", "重力", 500, -3000, 3000), fx::num("force", "飛ぶ力", 500, -3000, 3000), fx::num("spin", "回転", 3, -20, 20, 0.05f), fx::num("margin", "余白", 100, 0, 1000), seed}, &pixel_polly);
  fx::add(abi, g++, "点に分解して散乱", "画素の粒になって散り、戻る", {amount(40), speed, fx::num("distance", "飛距離", 250, 0, 1000), fx::num("twist", "ねじれ", 90, -1440, 1440), fx::num("grain", "粒の大きさ", 4, 1, 100, 0.2f), seed}, &scatterize);
  fx::add(abi, g++, "オブジェクト分割", "縦横に分割して個別に動かす",
          {fx::num("cols", "横の分割数", 6, 1, 64, 0.1f), fx::num("rows", "縦の分割数", 4, 1, 64, 0.1f), fx::num("spread", "広がり", 40, -100, 300), fx::num("rotate", "回転", 25, -360, 360), fx::num("delay", "順番の遅れ", 0, 0, 100), amount(100), speed, seed}, &object_split);
  fx::add(abi, g++, "三角ポリゴン分解", "三角の面に分けてランダムに表示する", {fx::num("size", "面の大きさ", 70, 8, 500), fx::num("rate", "表示する割合", 65, 0, 100), fx::num("speed", "入れ替わる速さ(回/秒)", 2, 0, 60, 0.1f), fx::num("shade", "明るさのばらつき", 30, 0, 100), seed}, &random_tri);
}

} // namespace particle
