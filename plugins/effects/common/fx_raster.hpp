// 画素のサンプリング・合成・簡単な図形描画の共通部品(座標は連続座標。画素iの中心は i+0.5)
#pragma once
#include <fx_kit.hpp>

namespace fx {

constexpr float PI = 3.14159265358979f;
inline float rad(float deg) { return deg * PI / 180.0f; }
inline float clamp01(float v) { return std::min(1.0f, std::max(0.0f, v)); }
inline float mix(float a, float b, float t) { return a + (b - a) * t; }
inline float smooth(float a, float b, float x) {
  const float t = clamp01((x - a) / (b - a + 1e-6f));
  return t * t * (3 - 2 * t);
}

enum class Edge { Transparent, Clamp, Repeat, Mirror };

// 周期境界/鏡像で座標を[0,n)へ畳む
inline float fold(float v, float n, Edge e) {
  if(e == Edge::Repeat) return v - std::floor(v / n) * n;
  if(e == Edge::Mirror) {
    const float t = v - std::floor(v / (2 * n)) * 2 * n;
    return t < n ? t : 2 * n - t;
  }
  return v;
}

// バイリニアで読み、アルファ乗算済み(rgb*a, a: 0..1)で返す
inline cv::Vec4f sample(const cv::Mat& s, float x, float y, Edge edge = Edge::Transparent) {
  cv::Vec4f out(0, 0, 0, 0);
  if(!std::isfinite(x) || !std::isfinite(y)) return out;
  if(edge == Edge::Repeat || edge == Edge::Mirror) x = fold(x, (float)s.cols, edge), y = fold(y, (float)s.rows, edge);
  if(edge == Edge::Transparent && (x <= -0.5f || y <= -0.5f || x >= s.cols + 0.5f || y >= s.rows + 0.5f)) return out;
  x            = std::min(std::max(x - 0.5f, -1.0f), (float)s.cols);
  y            = std::min(std::max(y - 0.5f, -1.0f), (float)s.rows);
  const int x0 = (int)std::floor(x), y0 = (int)std::floor(y);
  const float fx_ = x - x0, fy_ = y - y0;
  for(int k = 0; k < 4; k++) {
    int px = x0 + (k & 1), py = y0 + (k >> 1);
    const float w = ((k & 1) ? fx_ : 1 - fx_) * ((k >> 1) ? fy_ : 1 - fy_);
    if(px < 0 || py < 0 || px >= s.cols || py >= s.rows) {
      if(edge == Edge::Transparent) continue;
      if(edge == Edge::Repeat)
        px = (px + s.cols) % s.cols, py = (py + s.rows) % s.rows;
      else
        px = std::min(std::max(px, 0), s.cols - 1), py = std::min(std::max(py, 0), s.rows - 1);
    }
    const cv::Vec4b c = s.ptr<cv::Vec4b>(py)[px];
    const float a     = c[3] * (w / 255.0f);
    out[0] += c[0] * a, out[1] += c[1] * a, out[2] += c[2] * a, out[3] += a;
  }
  return out;
}

inline cv::Vec4b unpremul(const cv::Vec4f& p) {
  if(p[3] <= 0.0005f) return cv::Vec4b(0, 0, 0, 0);
  const float k = 1.0f / p[3];
  return cv::Vec4b(cv::saturate_cast<uint8_t>(p[0] * k), cv::saturate_cast<uint8_t>(p[1] * k), cv::saturate_cast<uint8_t>(p[2] * k), cv::saturate_cast<uint8_t>(p[3] * 255.0f));
}

// 乗算済みの色pをdの上に重ねる(source over)
inline void over(cv::Vec4b& d, const cv::Vec4f& p) {
  if(p[3] <= 0.0005f) return;
  const float k = (1.0f - std::min(p[3], 1.0f)) * d[3] / 255.0f;
  d             = unpremul(cv::Vec4f(p[0] + d[0] * k, p[1] + d[1] * k, p[2] + d[2] * k, std::min(p[3], 1.0f) + k));
}
inline void over(cv::Vec4b& d, const mu::Vec4b& c, float alpha) {
  const float a = clamp01(alpha) * c[3] / 255.0f;
  over(d, cv::Vec4f(c[0] * a, c[1] * a, c[2] * a, a));
}

// 逆写像で変形する。fn(x, y, sx, sy) が false の画素は透明
template <class Fn> inline void warp(cv::Mat& dst, const cv::Mat& src, Fn fn, Edge edge = Edge::Transparent) {
#pragma omp parallel for schedule(dynamic, 8)
  for(int y = 0; y < dst.rows; y++) {
    auto* row = dst.ptr<cv::Vec4b>(y);
    for(int x = 0; x < dst.cols; x++) {
      float sx = x + 0.5f, sy = y + 0.5f;
      row[x] = fn(x + 0.5f, y + 0.5f, sx, sy) ? unpremul(sample(src, sx, sy, edge)) : cv::Vec4b(0, 0, 0, 0);
    }
  }
}

// 処理結果を対象の画像へ書き戻す(大きさが変わってもよい)
inline bool output(FilterInData* f, const cv::Mat& m) {
  // Image::set_cv_imgはimage.cpp経由でTracy(非PIC)を引き込みプラグインがリンクできないので、インラインのresizeで書く
  f->img->resize(m.cols, m.rows);
  m.copyTo(view(f->img));
  f->img->has_alpha = true;
  return true;
}

template <class Fn> inline bool warp_image(FilterInData* f, Fn fn, Edge edge = Edge::Transparent) {
  const cv::Mat src = view(f->img).clone();
  cv::Mat dst       = view(f->img);
  warp(dst, src, fn, edge);
  f->img->has_alpha = true;
  return true;
}

// 透明の余白を足した画像(中心は変わらない)。大きくなりすぎないように制限する
inline cv::Mat padded(const cv::Mat& src, float padx, float pady) {
  constexpr int LIMIT = 4096;
  const int px        = std::clamp((int)std::ceil(std::isfinite(padx) ? padx : 0.0f), 0, std::max(0, (LIMIT - src.cols) / 2));
  const int py        = std::clamp((int)std::ceil(std::isfinite(pady) ? pady : 0.0f), 0, std::max(0, (LIMIT - src.rows) / 2));
  cv::Mat out(src.rows + py * 2, src.cols + px * 2, CV_8UC4, cv::Scalar(0, 0, 0, 0));
  src.copyTo(out(cv::Rect(px, py, src.cols, src.rows)));
  return out;
}

// srcをアフィン変換m(src座標→dst座標)で重ねる。shadeは明るさの倍率
inline void blit(cv::Mat& dst, const cv::Mat& src, const cv::Matx23f& m, float opacity = 1.0f, float shade = 1.0f) {
  const float det = m(0, 0) * m(1, 1) - m(0, 1) * m(1, 0);
  if(!(std::abs(det) > 1e-8f) || !(opacity > 0.002f)) return;
  float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
  for(int k = 0; k < 4; k++) {
    const float u = (k & 1) ? (float)src.cols : 0.0f, v = (k & 2) ? (float)src.rows : 0.0f;
    const float x = m(0, 0) * u + m(0, 1) * v + m(0, 2), y = m(1, 0) * u + m(1, 1) * v + m(1, 2);
    x0 = std::min(x0, x), x1 = std::max(x1, x), y0 = std::min(y0, y), y1 = std::max(y1, y);
  }
  if(!(x1 > 0 && y1 > 0 && x0 < dst.cols && y0 < dst.rows)) return;
  const int bx0 = (int)std::max(0.0f, x0), by0 = (int)std::max(0.0f, y0);
  const int bx1 = (int)std::min((float)dst.cols, x1 + 1), by1 = (int)std::min((float)dst.rows, y1 + 1);
  const float ia = m(1, 1) / det, ib = -m(0, 1) / det, ic = -m(1, 0) / det, id = m(0, 0) / det;
#pragma omp parallel for schedule(static) if((bx1 - bx0) * (by1 - by0) > 20000)
  for(int y = by0; y < by1; y++) {
    auto* row = dst.ptr<cv::Vec4b>(y);
    for(int x = bx0; x < bx1; x++) {
      const float dx = x + 0.5f - m(0, 2), dy = y + 0.5f - m(1, 2);
      cv::Vec4f p = sample(src, ia * dx + ib * dy, ic * dx + id * dy);
      for(int i = 0; i < 4; i++) p[i] *= i < 3 ? opacity * shade : opacity;
      over(row[x], p);
    }
  }
}

// srcの中心を(cx,cy)に置き、拡大率と回転(度)を掛けるアフィン行列
inline cv::Matx23f place(const cv::Mat& src, float cx, float cy, float sx, float sy, float deg = 0) {
  const float c = std::cos(rad(deg)), s = std::sin(rad(deg)), w = src.cols * 0.5f, h = src.rows * 0.5f;
  return cv::Matx23f(c * sx, -s * sy, cx - c * sx * w + s * sy * h, s * sx, c * sy, cy - s * sx * w - c * sy * h);
}

// 三角形d[3]にsrcの三角形s[3]を貼る。[clip0,clip1)の行だけ描く(帯ごとの並列化用)
inline void triangle(cv::Mat& dst, const cv::Mat& src, const cv::Point2f d[3], const cv::Point2f s[3], float opacity = 1.0f, float shade = 1.0f, int clip0 = 0, int clip1 = 1 << 30) {
  const float den = (d[1].y - d[2].y) * (d[0].x - d[2].x) + (d[2].x - d[1].x) * (d[0].y - d[2].y);
  if(!(std::abs(den) > 1e-6f)) return;
  const float x0 = std::min({d[0].x, d[1].x, d[2].x}), x1 = std::max({d[0].x, d[1].x, d[2].x});
  const float y0 = std::min({d[0].y, d[1].y, d[2].y}), y1 = std::max({d[0].y, d[1].y, d[2].y});
  if(!(x1 > 0 && y1 > 0 && x0 < dst.cols && y0 < dst.rows)) return;
  for(int y = std::max(clip0, (int)std::max(0.0f, y0)); y < std::min(clip1, (int)std::min((float)dst.rows, y1 + 1)); y++) {
    auto* row = dst.ptr<cv::Vec4b>(y);
    for(int x = (int)std::max(0.0f, x0); x < (int)std::min((float)dst.cols, x1 + 1); x++) {
      const float px = x + 0.5f - d[2].x, py = y + 0.5f - d[2].y;
      const float a = ((d[1].y - d[2].y) * px + (d[2].x - d[1].x) * py) / den;
      const float b = ((d[2].y - d[0].y) * px + (d[0].x - d[2].x) * py) / den;
      const float c = 1 - a - b;
      if(a < -1e-4f || b < -1e-4f || c < -1e-4f) continue;
      cv::Vec4f p = sample(src, a * s[0].x + b * s[1].x + c * s[2].x, a * s[0].y + b * s[1].y + c * s[2].y, Edge::Clamp);
      for(int i = 0; i < 4; i++) p[i] *= i < 3 ? opacity * shade : opacity;
      over(row[x], p);
    }
  }
}

// 両端が丸い線分(長さ0なら円)。softは縁のぼかし幅(px)
inline void capsule(cv::Mat& dst, float ax, float ay, float bx, float by, float r, const mu::Vec4b& col, float alpha = 1.0f, float soft = 1.0f) {
  if(!(r > 0) || !(alpha > 0.002f) || !std::isfinite(ax + ay + bx + by + r)) return;
  soft           = std::max(soft, 1.0f);
  const float m  = r + soft;
  const float lx = std::min(ax, bx) - m, hx = std::max(ax, bx) + m, ly = std::min(ay, by) - m, hy = std::max(ay, by) + m;
  if(!(hx > 0 && hy > 0 && lx < dst.cols && ly < dst.rows)) return;
  const float vx = bx - ax, vy = by - ay, len2 = vx * vx + vy * vy;
  for(int y = (int)std::max(0.0f, ly); y < (int)std::min((float)dst.rows, hy + 1); y++) {
    auto* row = dst.ptr<cv::Vec4b>(y);
    // 斜めの長い線は、その行で線に近い範囲だけを調べる
    float rx0 = lx, rx1 = hx;
    if(std::abs(vy) > 1.0f) {
      const float lineX = ax + vx * (y + 0.5f - ay) / vy, span = m * std::sqrt(len2) / std::abs(vy) + 1;
      rx0 = std::max(lx, lineX - span), rx1 = std::min(hx, lineX + span);
    }
    for(int x = (int)std::max(0.0f, rx0); x < (int)std::min((float)dst.cols, rx1 + 1); x++) {
      const float px = x + 0.5f - ax, py = y + 0.5f - ay;
      const float t = len2 > 0 ? clamp01((px * vx + py * vy) / len2) : 0.0f;
      const float d = std::hypot(px - vx * t, py - vy * t);
      const float a = clamp01((r + soft * 0.5f - d) / soft);
      if(a > 0) over(row[x], col, a * alpha);
    }
  }
}
inline void disc(cv::Mat& dst, float x, float y, float r, const mu::Vec4b& col, float alpha = 1.0f, float soft = 1.0f) { capsule(dst, x, y, x, y, r, col, alpha, soft); }

// 値ノイズ(0..1)
inline float noise(float x, float y, int seed = 0) {
  const float ix = std::floor(x), iy = std::floor(y);
  const float tx = x - ix, ty = y - iy, ux = tx * tx * (3 - 2 * tx), uy = ty * ty * (3 - 2 * ty);
  const int i = (int)ix, j = (int)iy;
  return mix(mix(hash01(i, j, seed), hash01(i + 1, j, seed), ux), mix(hash01(i, j + 1, seed), hash01(i + 1, j + 1, seed), ux), uy);
}
inline float fbm(float x, float y, int octaves, int seed = 0) {
  float v = 0, a = 0.5f, total = 0;
  for(int i = 0; i < octaves; i++) {
    v += a * noise(x, y, seed + i * 17);
    total += a;
    x *= 2.03f, y *= 2.03f, a *= 0.5f;
  }
  return total > 0 ? v / total : 0.5f;
}

// 色相h(0..1)からRGB
inline mu::Vec4b hsv(float h, float s, float v, uint8_t a = 255) {
  h -= std::floor(h);
  auto ch = [&](float n) {
    const float k = std::fmod(n + h * 6, 6.0f);
    return (uint8_t)(255 * v * (1 - s * clamp01(std::min(k, 4 - k))));
  };
  return mu::Vec4b(ch(5), ch(3), ch(1), a);
}

} // namespace fx
