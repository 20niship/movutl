// キーイング・マスク系で共通の部品(画素ループ、書き戻し、アルファ、距離場)
#pragma once
#include <fx_kit.hpp>
#include <map>
#include <mutex>
#include <vector>

namespace key {

using cutil::Prop;
using cv::Mat;
using mu::FilterInData;
constexpr float PI = 3.14159265358979f;

// set_cv_imgはmucoreのimage.cppごとリンクしてしまう(TracyがPICでなく失敗する)ので、インラインのresizeとコピーで書き戻す
inline void store(FilterInData* f, const Mat& m) {
  f->img->resize(m.cols, m.rows);
  m.copyTo(fx::view(f->img));
}

inline Mat padded(FilterInData* f, int pad) {
  Mat out;
  pad = std::clamp(pad, 0, 1000);
  cv::copyMakeBorder(fx::view(f->img), out, pad, pad, pad, pad, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0, 0));
  return out;
}

template <typename F> void each(Mat& m, F&& fn) {
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* row = m.ptr<cv::Vec4b>(y);
    for(int x = 0; x < m.cols; x++) fn(row[x], x, y);
  }
}

inline uint8_t u8(float v) { return cv::saturate_cast<uint8_t>(v); }
inline float clamp01(float v) { return std::clamp(v, 0.0f, 1.0f); }
inline float smooth01(float t) {
  t = clamp01(t);
  return t * t * (3 - 2 * t);
}
inline float luma(const cv::Vec4b& c) { return 0.299f * c[0] + 0.587f * c[1] + 0.114f * c[2]; }
// x<=loで0、x>=lo+softで1(softが0なら段差)
inline float ramp(float x, float lo, float soft) { return soft > 0 ? clamp01((x - lo) / soft) : (x > lo ? 1.0f : 0.0f); }

inline Mat alpha_of(const Mat& m) {
  Mat a;
  cv::extractChannel(m, a, 3);
  return a;
}
// 画素のアルファに0..1のマスク(CV_8U)を掛ける
inline void mul_alpha(Mat& m, const Mat& mask, bool invert = false) {
  each(m, [&](cv::Vec4b& c, int x, int y) {
    const int v = mask.ptr<uint8_t>(y)[x];
    c[3]        = (uint8_t)((c[3] * (invert ? 255 - v : v) + 127) / 255);
  });
}

// ぼかし。大きいsigmaは縮小して処理する
inline void gauss_fast(Mat& m, float sigma) {
  if(sigma <= 0.05f) return;
  const int k = std::max(1, std::min((int)(sigma / 4), std::min(m.cols, m.rows)));
  Mat small   = m;
  if(k > 1) cv::resize(m, small, {std::max(1, m.cols / k), std::max(1, m.rows / k)}, 0, 0, cv::INTER_AREA);
  cv::GaussianBlur(small, small, {0, 0}, sigma / k, sigma / k, cv::BORDER_REPLICATE);
  if(k > 1)
    cv::resize(small, m, m.size(), 0, 0, cv::INTER_LINEAR);
  else
    m = small;
}
inline void blur_mask(Mat& mask, float radius) {
  if(radius > 0.1f) gauss_fast(mask, radius / 2);
}

// inside=trueなら内側の画素から縁(外側の画素)までの距離、falseなら外側の画素から形までの距離(CV_32F)
inline Mat distance(const Mat& alpha, bool inside, int threshold = 128, Mat* labels = nullptr) {
  Mat bin = inside ? Mat(alpha >= threshold) : Mat(alpha < threshold);
  Mat d;
  if(inside) { // 画像の端も縁とみなす
    Mat big;
    cv::copyMakeBorder(bin, big, 1, 1, 1, 1, cv::BORDER_CONSTANT, cv::Scalar(0));
    cv::distanceTransform(big, d, cv::DIST_L2, cv::DIST_MASK_PRECISE);
    return d(cv::Rect(1, 1, alpha.cols, alpha.rows)).clone();
  }
  if(cv::countNonZero(bin) == (int)bin.total()) return Mat(alpha.size(), CV_32F, cv::Scalar(1e6f));
  if(labels)
    cv::distanceTransform(bin, d, *labels, cv::DIST_L2, 5, cv::DIST_LABEL_PIXEL);
  else
    cv::distanceTransform(bin, d, cv::DIST_L2, cv::DIST_MASK_PRECISE);
  return d;
}

// 楕円の構造要素による膨張/収縮。大きい半径は縮小して処理する(そのままだと非常に遅い)
inline void morph_fast(const cv::Mat& src, cv::Mat& dst, bool grow, int r, int shape = cv::MORPH_ELLIPSE) {
  const int k   = std::max(1, (r + 11) / 12);
  const int rs  = std::max(1, (r + k / 2) / k);
  const auto el = cv::getStructuringElement(shape, {2 * rs + 1, 2 * rs + 1});
  cv::Mat small = src, out;
  if(k > 1) cv::resize(src, small, {std::max(1, src.cols / k), std::max(1, src.rows / k)}, 0, 0, cv::INTER_AREA);
  if(grow)
    cv::dilate(small, out, el);
  else
    cv::erode(small, out, el, {-1, -1}, 1, cv::BORDER_CONSTANT, cv::Scalar::all(0));
  if(k > 1)
    cv::resize(out, dst, src.size(), 0, 0, cv::INTER_LINEAR);
  else
    dst = out;
}

// なめらかな値ノイズ(0..1)
inline float vnoise(float x, float y, int seed) {
  const int ix = (int)std::floor(x), iy = (int)std::floor(y);
  const float tx = smooth01(x - ix), ty = smooth01(y - iy);
  const float a = fx::hash01(ix, iy, seed), b = fx::hash01(ix + 1, iy, seed), c = fx::hash01(ix, iy + 1, seed), d = fx::hash01(ix + 1, iy + 1, seed);
  return (a + (b - a) * tx) * (1 - ty) + (c + (d - c) * tx) * ty;
}

// 乗算済みでないRGBAの上に下地を敷く(src over)
inline void under(cv::Vec4b& top, const mu::Vec4b& col, float cover) {
  const float ta = top[3] / 255.0f, ua = col[3] / 255.0f * cover, a = ta + ua * (1 - ta);
  if(a <= 0) return;
  for(int c = 0; c < 3; c++) top[c] = u8((top[c] * ta + col[c] * ua * (1 - ta)) / a);
  top[3] = u8(a * 255);
}

void register_color_key(mu::ABIContext*);
void register_matte(mu::ABIContext*);
void register_mask(mu::ABIContext*);
void register_edge(mu::ABIContext*);
void register_side_feather(mu::ABIContext*);

} // namespace key
