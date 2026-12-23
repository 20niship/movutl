// ぼかし系で共通の下処理(乗算済みアルファ、余白の追加、サンプリング、直前フレームの保持)
#pragma once
#include <fx_kit.hpp>
#include <map>
#include <memory>
#include <mutex>

namespace blur {

using cv::Mat;
constexpr float PI = 3.14159265358979f;

// RGBA8 -> 乗算済みアルファのfloat(0..255)
inline Mat premul(const Mat& m) {
  Mat out(m.size(), CV_32FC4);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    const auto* s = m.ptr<cv::Vec4b>(y);
    auto* d       = out.ptr<cv::Vec4f>(y);
    for(int x = 0; x < m.cols; x++) {
      const float a = s[x][3] / 255.0f;
      d[x]          = {s[x][0] * a, s[x][1] * a, s[x][2] * a, (float)s[x][3]};
    }
  }
  return out;
}

inline Mat unpremul(const Mat& f) {
  Mat out(f.size(), CV_8UC4);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < f.rows; y++) {
    const auto* s = f.ptr<cv::Vec4f>(y);
    auto* d       = out.ptr<cv::Vec4b>(y);
    for(int x = 0; x < f.cols; x++) {
      const float a = s[x][3];
      const float k = a > 0.5f ? 255.0f / a : 0.0f;
      d[x]          = {cv::saturate_cast<uint8_t>(s[x][0] * k), cv::saturate_cast<uint8_t>(s[x][1] * k), cv::saturate_cast<uint8_t>(s[x][2] * k), cv::saturate_cast<uint8_t>(a)};
    }
  }
  return out;
}

// set_cv_imgはmucoreのimage.cppごとリンクしてしまう(TracyがPICでなく失敗する)ので、インラインのresizeとコピーで書き戻す
inline void store(mu::FilterInData* f, const Mat& m) {
  f->img->resize(m.cols, m.rows);
  m.copyTo(fx::view(f->img));
}

// 四方にpx/pyの透明な余白を足した画像(コピー)
inline Mat padded(mu::FilterInData* f, int px, int py) {
  Mat out;
  px = std::clamp(px, 0, 2000);
  py = std::clamp(py, 0, 2000);
  cv::copyMakeBorder(fx::view(f->img), out, py, py, px, px, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0, 0));
  return out;
}

// 余白を足して乗算済みfloatでfnを適用し、書き戻す
template <typename F> inline bool process(mu::FilterInData* f, int px, int py, F&& fn) {
  Mat m = premul(padded(f, px, py));
  fn(m);
  store(f, unpremul(m));
  return true;
}

// 大きいsigmaは縮小してからぼかす(速度のため)
inline Mat gauss(const Mat& src, float sx, float sy, int border = cv::BORDER_REPLICATE) {
  if(sx <= 0.05f && sy <= 0.05f) return src.clone();
  auto factor  = [](float s, int n) { return std::max(1, std::min(n, (int)(s / 4.0f))); };
  const int fx = factor(sx, src.cols), fy = factor(sy, src.rows);
  Mat in = src, out;
  if(fx > 1 || fy > 1) cv::resize(src, in, cv::Size(std::max(1, src.cols / fx), std::max(1, src.rows / fy)), 0, 0, cv::INTER_AREA);
  const float tx = sx / fx, ty = sy / fy;
  const cv::Size k(tx > 0.05f ? ((int)std::ceil(tx * 3) * 2 + 1) : 1, ty > 0.05f ? ((int)std::ceil(ty * 3) * 2 + 1) : 1);
  cv::GaussianBlur(in, out, k, std::max(tx, 0.01f), std::max(ty, 0.01f), border);
  if(fx > 1 || fy > 1) {
    Mat up;
    cv::resize(out, up, src.size(), 0, 0, cv::INTER_LINEAR);
    return up;
  }
  return out;
}

inline float luma(float r, float g, float b) { return 0.299f * r + 0.587f * g + 0.114f * b; }
inline float smooth01(float t) {
  t = std::clamp(t, 0.0f, 1.0f);
  return t * t * (3 - 2 * t);
}

// バイリニアサンプル(画像外は端の画素)
inline cv::Vec4f sample(const Mat& m, float x, float y) {
  x            = std::clamp(x, 0.0f, (float)(m.cols - 1));
  y            = std::clamp(y, 0.0f, (float)(m.rows - 1));
  const int x0 = (int)x, y0 = (int)y, x1 = std::min(x0 + 1, m.cols - 1), y1 = std::min(y0 + 1, m.rows - 1);
  const float tx = x - x0, ty = y - y0;
  const auto *r0 = m.ptr<cv::Vec4f>(y0), *r1 = m.ptr<cv::Vec4f>(y1);
  return (r0[x0] * (1 - tx) + r0[x1] * tx) * (1 - ty) + (r1[x0] * (1 - tx) + r1[x1] * tx) * ty;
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

// 画素ごとの量(CV_32FC1, 0..1)でぼかしの強さを変える。数段階のぼかしを作って補間する
inline Mat variable_blur(const Mat& src, const Mat& amount, float max_sigma) {
  constexpr int N = 4;
  Mat level[N + 1];
  level[0] = src;
  for(int i = 1; i <= N; i++) level[i] = gauss(src, max_sigma * i * i / (N * N), max_sigma * i * i / (N * N));
  Mat out(src.size(), CV_32FC4);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < src.rows; y++) {
    const float* a = amount.ptr<float>(y);
    auto* d        = out.ptr<cv::Vec4f>(y);
    for(int x = 0; x < src.cols; x++) {
      const float t = std::sqrt(std::clamp(a[x], 0.0f, 1.0f)) * N;
      const int i   = std::min((int)t, N - 1);
      const float w = t - i;
      d[x]          = level[i].ptr<cv::Vec4f>(y)[x] * (1 - w) + level[i + 1].ptr<cv::Vec4f>(y)[x] * w;
    }
  }
  return out;
}

// 直前フレームの入力画像を保持する(オブジェクト×フィルタ種ごと)。同じフレームの再描画では前のフレームを返し続ける
inline Mat previous_frame(const mu::FilterInData* f, int tag, const Mat& cur) {
  struct Hist {
    int frame = 0;
    Mat cur, prev;
  };
  static std::mutex mtx;
  static std::map<std::pair<const void*, int>, Hist> hist;
  std::lock_guard<std::mutex> lock(mtx);
  if(hist.size() > 16) hist.clear();
  Hist& h = hist[{(const void*)f->entt, tag}];
  if(h.cur.empty() || h.frame != f->frame) {
    h.prev  = (!h.cur.empty() && f->frame - h.frame == 1) ? h.cur : Mat();
    h.cur   = cur.clone();
    h.frame = f->frame;
  }
  return h.prev.size() == cur.size() ? h.prev : Mat();
}

void register_soft(mu::ABIContext*);
void register_bokeh(mu::ABIContext*);
void register_smooth(mu::ABIContext*);
void register_motion(mu::ABIContext*);
void register_sharpen(mu::ABIContext*);
void register_texture(mu::ABIContext*);

} // namespace blur
