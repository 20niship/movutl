// 切ってずらす・引き伸ばす変形
#include "distort.hpp"
#include <map>
#include <mutex>

namespace distort {
namespace {

bool stretch_mid(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const cv::Mat src = fx::view(f->img).clone();
  const int w = src.cols, h = src.rows;
  const int cx = std::clamp((int)(w * fx::get(p, "cut_x", 50) / 100), 0, w - 1), cy = std::clamp((int)(h * fx::get(p, "cut_y", 50) / 100), 0, h - 1);
  const int aw = std::clamp((int)fx::get(p, "add_width", 200), 0, std::max(0, 4096 - w)), ah = std::clamp((int)fx::get(p, "add_height", 0), 0, std::max(0, 4096 - h));
  const int bw = std::max(1, std::min((int)fx::get(p, "band", 1), w - cx)), bh = std::max(1, std::min((int)fx::get(p, "band", 1), h - cy));
  cv::Mat dst(h + ah, w + aw, CV_8UC4);
  // 切る位置の帯を繰り返して挿入する
  auto map = [](int v, int cut, int add, int band) { return v < cut ? v : v < cut + add ? cut + (v - cut) % band : v - add; };
#pragma omp parallel for
  for(int y = 0; y < dst.rows; y++) {
    const auto* s = src.ptr<cv::Vec4b>(std::min(h - 1, map(y, cy, ah, bh)));
    auto* d       = dst.ptr<cv::Vec4b>(y);
    for(int x = 0; x < dst.cols; x++) d[x] = s[std::min(w - 1, map(x, cx, aw, bw))];
  }
  return fx::output(f, dst);
}

// 直線で2つに分けて、両側をそれぞれ移動する
bool split(mu::FilterInData* f, float cx, float cy, float deg, float shift, float gap) {
  const float a = rad(deg), tx = std::cos(a), ty = std::sin(a), nx = -ty, ny = tx;
  const cv::Mat src = fx::view(f->img).clone();
  const float ex    = std::abs(tx) * std::abs(shift) / 2 + std::abs(nx) * std::max(0.0f, gap) / 2;
  const float ey    = std::abs(ty) * std::abs(shift) / 2 + std::abs(ny) * std::max(0.0f, gap) / 2;
  cv::Mat dst       = fx::padded(cv::Mat(src.rows, src.cols, CV_8UC4, cv::Scalar(0, 0, 0, 0)), ex, ey);
  const float ox = (dst.cols - src.cols) * 0.5f, oy = (dst.rows - src.rows) * 0.5f;
#pragma omp parallel for
  for(int y = 0; y < dst.rows; y++)
    for(int x = 0; x < dst.cols; x++) {
      cv::Vec4f c(0, 0, 0, 0);
      for(int side = -1; side <= 1; side += 2) {
        const float px = x + 0.5f - ox - side * (tx * shift + nx * gap) / 2, py = y + 0.5f - oy - side * (ty * shift + ny * gap) / 2;
        const float d = ((px - cx) * nx + (py - cy) * ny) * side;
        if(d < -0.5f) continue;
        const cv::Vec4f s = fx::sample(src, px, py);
        const float k     = fx::clamp01(d + 0.5f) * (1 - c[3]);
        for(int i = 0; i < 4; i++) c[i] += s[i] * k;
      }
      dst.at<cv::Vec4b>(y, x) = fx::unpremul(c);
    }
  return fx::output(f, dst);
}

bool cut_shift(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height, a = rad(fx::get(p, "angle", -20));
  const float off = fx::get(p, "offset", 0);
  return split(f, w / 2 - std::sin(a) * off, h / 2 + std::cos(a) * off, fx::get(p, "angle", -20), fx::get(p, "shift", 80), fx::get(p, "gap", 10));
}

bool split_open(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float ax = w * fx::get(p, "ax", 50) / 100, ay = h * fx::get(p, "ay", 0) / 100;
  const float bx = w * fx::get(p, "bx", 50) / 100, by = h * fx::get(p, "by", 100) / 100;
  const float open = fx::get(p, "width", 120);
  const float vx = bx - ax, vy = by - ay, len = std::max(1.0f, std::hypot(vx, vy));
  const float tx = vx / len, ty = vy / len, nx = -ty, ny = tx;
  const cv::Mat src = fx::view(f->img).clone();
  cv::Mat dst       = fx::view(f->img);
  fx::warp(dst, src, [=](float x, float y, float& sx, float& sy) {
    const float t = ((x - ax) * tx + (y - ay) * ty) / len, d = (x - ax) * nx + (y - ay) * ny;
    // 線の中ほどが最も大きく開く
    const float half = t > 0 && t < 1 ? open / 2 * std::sin(t * PI) : 0.0f;
    if(std::abs(d) < half) return false;
    const float fall = half * std::exp(-(std::abs(d) - half) / std::max(1.0f, open));
    const float s    = d < 0 ? 1.0f : -1.0f;
    sx = x + nx * fall * s, sy = y + ny * fall * s;
    return true;
  });
  f->img->has_alpha = true;
  return true;
}

bool smear(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float ax = w * fx::get(p, "from_x", 30) / 100, ay = h * fx::get(p, "from_y", 50) / 100;
  const float bx = w * fx::get(p, "to_x", 70) / 100, by = h * fx::get(p, "to_y", 30) / 100;
  const float r = std::max(1.0f, fx::get(p, "radius", 150)), el = std::max(0.1f, fx::get(p, "elasticity", 1));
  return fx::warp_image(
    f,
    [=](float x, float y, float& sx, float& sy) {
      // 終点の近くほど始点側の画素を持ってくる
      const float vx = bx - ax, vy = by - ay, len2 = vx * vx + vy * vy;
      const float t = len2 > 0 ? fx::clamp01(((x - ax) * vx + (y - ay) * vy) / len2) : 1.0f;
      const float d = std::hypot(x - ax - vx * t, y - ay - vy * t) / r;
      if(d < 1) {
        const float k = std::pow(1 - d * d, el) * t;
        sx = x - vx * k, sy = y - vy * k;
      }
      return true;
    },
    fx::Edge::Clamp);
}

bool pixel_stretch(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float a = rad(fx::get(p, "angle", 0)), tx = std::cos(a), ty = std::sin(a);
  const float ext = (std::abs(tx) * w + std::abs(ty) * h) / 2;
  const float pos = fx::get(p, "position", 0) / 100 * 2 * ext;
  const float len = std::max(0.0f, fx::get(p, "length", 2000));
  return fx::warp_image(
    f,
    [=](float x, float y, float& sx, float& sy) {
      const float d = (x - w / 2) * tx + (y - h / 2) * ty - pos;
      if(d > 0) {
        const float back = std::min(d, len);
        sx = x - tx * back, sy = y - ty * back;
      }
      return true;
    },
    fx::Edge::Clamp);
}

bool squeeze(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width;
  const float c = std::clamp(fx::get(p, "center", 50) / 100, 0.01f, 0.99f), half = std::clamp(fx::get(p, "center_width", 30) / 200, 0.0f, 0.45f);
  const float k       = std::pow(2.0f, fx::get(p, "strength", 60) / 50);
  const bool vertical = fx::get_choice(p, "axis", 0) == 1;
  const float len     = vertical ? (float)f->img->height : w;
  // 中央の帯は等倍のまま、外側だけを非線形に伸縮する(両端は固定)
  auto side = [k, half](float d, float room) {
    if(d <= half || room <= half) return d;
    const float t = fx::clamp01((d - half) / (room - half));
    return half + (room - half) * std::pow(t, k);
  };
  return fx::warp_image(f, [=](float x, float y, float& sx, float& sy) {
    const float u        = (vertical ? y : x) / len - c;
    const float s        = (c + (u < 0 ? -side(-u, c) : side(u, 1 - c))) * len;
    (vertical ? sy : sx) = s;
    return true;
  });
}

// 過去フレームの入力を覚えておき、行/列ごとに違う時刻を出す。順に再生/書き出ししたときに効果が出る
bool slit_scan(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int dir   = fx::get_choice(p, "direction", 0);
  const int delay = std::clamp((int)fx::get(p, "max_delay", 20), 0, 60);
  static std::map<const void*, std::map<int, cv::Mat>> history;
  static std::mutex mtx;
  std::lock_guard lock(mtx);
  if(history.size() > 8) history.clear();
  auto& h           = history[f->entt];
  const cv::Mat cur = fx::view(f->img).clone();
  if(!h.empty() && h.begin()->second.size() != cur.size()) h.clear();
  h[f->frame] = cur;
  // 使わない範囲のフレームは捨てる
  for(auto it = h.begin(); it != h.end();) it = (it->first < f->frame - delay || it->first > f->frame) ? h.erase(it) : std::next(it);
  cv::Mat dst     = fx::view(f->img);
  const bool rows = dir < 2;
  const int n     = rows ? dst.rows : dst.cols;
  for(int i = 0; i < n; i++) {
    float t = n > 1 ? (float)i / (n - 1) : 0;
    if(dir == 1 || dir == 3) t = 1 - t;
    const int want = f->frame - (int)std::lround(t * delay);
    auto it        = h.upper_bound(want);
    if(it != h.begin()) --it;
    const cv::Mat& src = it == h.end() ? cur : it->second;
    if(rows)
      src.row(i).copyTo(dst.row(i));
    else
      src.col(i).copyTo(dst.col(i));
  }
  return true;
}

} // namespace

void add_cut(mu::ABIContext* abi, uint64_t g) {
  auto pc = [](const char* n, const char* l, float d) { return fx::num(n, l, d, -100, 200, 0.5f); };
  fx::add(abi, g++, "中間引き伸ばし", "中央の帯を繰り返して大きさを広げる",
          {fx::num("cut_x", "切る位置X", 50, 0, 100), fx::num("cut_y", "切る位置Y", 50, 0, 100), fx::num("add_width", "追加する幅", 200, 0, 3000), fx::num("add_height", "追加する高さ", 0, 0, 3000), fx::num("band", "繰り返す帯の幅", 1, 1, 500)}, &stretch_mid);
  fx::add(abi, g++, "カットずらし", "直線で切って両側をずらす", {fx::num("angle", "角度", -20, -360, 360), fx::num("offset", "切る位置", 0, -2000, 2000), fx::num("shift", "ずれ量", 80, -2000, 2000), fx::num("gap", "隙間", 10, 0, 1000)}, &cut_shift);
  fx::add(abi, g++, "裂け目", "線に沿って画像を割って開く", {pc("ax", "始点X", 50), pc("ay", "始点Y", 0), pc("bx", "終点X", 50), pc("by", "終点Y", 100), fx::num("width", "開き幅", 120, 0, 2000)}, &split_open);
  fx::add(abi, g++, "スミア", "始点から終点へ絵を引き延ばす", {pc("from_x", "始点X", 30), pc("from_y", "始点Y", 50), pc("to_x", "終点X", 70), pc("to_y", "終点Y", 30), fx::num("radius", "半径", 150, 1, 2000), fx::num("elasticity", "しなり", 1, 0.1f, 8, 0.05f)}, &smear);
  fx::add(abi, g++, "ピクセルストレッチ", "1列の画素を引き延ばす", {fx::num("position", "位置", 0, -50, 50, 0.5f), fx::num("angle", "向き", 0, -360, 360), fx::num("length", "長さ", 2000, 0, 4000)}, &pixel_stretch);
  fx::add(abi, g++, "スリットスキャン", "行や列ごとに違う時刻の絵を出す(順に再生すると効果が出る)", {fx::choice("direction", "遅れの向き", 0, "上から下|下から上|左から右|右から左"), fx::num("max_delay", "最大の遅れ(フレーム)", 20, 0, 60)}, &slit_scan);
  fx::add(abi, g++, "スクイーズ", "中央を保ち端だけを非線形に伸縮する", {fx::choice("axis", "方向", 0, "横|縦"), fx::num("center", "中央の位置", 50, 1, 99), fx::num("center_width", "等倍に保つ幅", 30, 0, 90), fx::num("strength", "強さ", 60, -200, 200)}, &squeeze);
}

} // namespace distort
