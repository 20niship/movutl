// スタイライズ系エフェクトの共通部品(サンプリング、ノイズ、ぼかし、合成、余白)
#pragma once
#include <cmath>
#include <fx_kit.hpp>
#include <vector>

namespace st {

using cv::Mat;
using fx::Prop;
using mu::FilterInData;
using Px = cv::Vec4b;

inline float clamp01(float v) { return std::min(1.0f, std::max(0.0f, v)); }
inline uint8_t u8(float v) { return cv::saturate_cast<uint8_t>(v); }
inline float lumaf(const Px& c) { return (0.299f * c[0] + 0.587f * c[1] + 0.114f * c[2]) / 255.0f; }
inline cv::Vec3f rgb(mu::Vec4b c) { return {(float)c[0], (float)c[1], (float)c[2]}; }

// 範囲を制限して数値パラメータを読む
inline float num(const Prop& p, const char* name, float def, float lo, float hi) {
  const float v = fx::get(p, name, def);
  return v >= lo ? std::min(v, hi) : lo; // NaNもloになる
}
inline int inum(const Prop& p, const char* name, int def, int lo, int hi) { return (int)std::lround(num(p, name, (float)def, (float)lo, (float)hi)); }
inline cv::Vec3f col(const Prop& p, const char* name, uint8_t r, uint8_t g, uint8_t b) { return rgb(fx::get_color(p, name, mu::Vec4b(r, g, b, 255))); }
// 角度(度、0=右、時計回りが正)の単位ベクトル
inline cv::Point2f dir(float deg) { return {std::cos(deg * (float)CV_PI / 180), std::sin(deg * (float)CV_PI / 180)}; }

inline Mat input(FilterInData* f) { return fx::view(f->img); }
// 結果を書き戻す(サイズ変更あり)。Image::set_cv_imgはmucoreのimage.cpp(Tracy込み)がモジュールに
// 静的リンクされて読み込めなくなるため、ヘッダ内で完結するresizeと行コピーを使う
inline void output(FilterInData* f, const Mat& m) {
  if(m.data == reinterpret_cast<const uint8_t*>(f->img->data())) return;
  const Mat src = m; // mが元画像の一部を指す場合に備えて参照を保持する
  Mat copy      = src.clone();
  f->img->resize(copy.cols, copy.rows);
  copy.copyTo(fx::view(f->img));
}

template <class F> inline void each(Mat& m, F&& fn) {
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    Px* row = m.ptr<Px>(y);
    for(int x = 0; x < m.cols; x++) fn(row[x], x, y);
  }
}

inline const Px& at(const Mat& m, int x, int y) { return m.ptr<Px>(std::min(std::max(y, 0), m.rows - 1))[std::min(std::max(x, 0), m.cols - 1)]; }
// 端を引き延ばすバイリニアサンプリング
inline Px sample(const Mat& m, float x, float y) {
  x            = std::min(std::max(x, 0.0f), (float)(m.cols - 1));
  y            = std::min(std::max(y, 0.0f), (float)(m.rows - 1));
  const int x0 = (int)x, y0 = (int)y;
  const float ax = x - x0, ay = y - y0;
  const Px &a = at(m, x0, y0), &b = at(m, x0 + 1, y0), &c = at(m, x0, y0 + 1), &d = at(m, x0 + 1, y0 + 1);
  Px r;
  for(int i = 0; i < 4; i++) r[i] = u8((a[i] * (1 - ax) + b[i] * ax) * (1 - ay) + (c[i] * (1 - ax) + d[i] * ax) * ay);
  return r;
}

inline Mat gray(const Mat& rgba) {
  Mat g;
  cv::cvtColor(rgba, g, cv::COLOR_RGBA2GRAY);
  return g;
}
inline Mat alpha_of(const Mat& rgba) {
  Mat a;
  cv::extractChannel(rgba, a, 3);
  return a;
}
// 白地に重ねた明度(線画系で透明部が黒く扱われないようにする)
inline Mat gray_on_white(const Mat& rgba) {
  Mat g = gray(rgba);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < g.rows; y++)
    for(int x = 0; x < g.cols; x++) {
      const int a          = rgba.ptr<Px>(y)[x][3];
      g.ptr<uint8_t>(y)[x] = (uint8_t)((g.ptr<uint8_t>(y)[x] * a + 255 * (255 - a)) / 255);
    }
  return g;
}

inline Mat shrink(const Mat& m, int scale) {
  if(scale <= 1) return m.clone();
  Mat r;
  cv::resize(m, r, cv::Size(std::max(1, m.cols / scale), std::max(1, m.rows / scale)), 0, 0, cv::INTER_AREA);
  return r;
}
inline Mat grow(const Mat& m, cv::Size size, int interp = cv::INTER_LINEAR) {
  if(m.size() == size) return m;
  Mat r;
  cv::resize(m, r, size, 0, 0, interp);
  return r;
}
// ガウスぼかし。大きいsigmaは縮小してから掛ける
inline Mat blur(const Mat& m, double sigma) {
  if(sigma < 0.3 || m.empty()) return m.clone();
  const int scale = std::max(1, (int)(sigma / 4));
  Mat r;
  if(scale == 1) {
    cv::GaussianBlur(m, r, {0, 0}, sigma);
    return r;
  }
  Mat s = shrink(m, scale);
  cv::GaussianBlur(s, s, {0, 0}, sigma / scale);
  return grow(s, m.size());
}

// 透明な画素の色が混ざらないよう、アルファ乗算してからぼかすRGBAぼかし
inline Mat blur_rgba(const Mat& m, double sigma) {
  Mat pm = m.clone();
  each(pm, [](Px& c, int, int) {
    for(int i = 0; i < 3; i++) c[i] = (uint8_t)(c[i] * c[3] / 255);
  });
  Mat b = blur(pm, sigma);
  each(b, [](Px& c, int, int) {
    if(c[3] > 0)
      for(int i = 0; i < 3; i++) c[i] = u8(c[i] * 255.0f / c[3]);
  });
  return b;
}

// 色colorを不透明度aで上に重ねる(ストレートアルファ)
inline void over(Px& d, const cv::Vec3f& color, float a) {
  if(a <= 0) return;
  a              = std::min(a, 1.0f);
  const float da = d[3] / 255.0f, oa = a + da * (1 - a);
  for(int i = 0; i < 3; i++) d[i] = u8((color[i] * a + d[i] * da * (1 - a)) / oa);
  d[3] = u8(oa * 255);
}
// 色colorを不透明度aで背後に敷く
inline void under(Px& d, const cv::Vec3f& color, float a) {
  a              = clamp01(a);
  const float da = d[3] / 255.0f, oa = da + a * (1 - da);
  if(oa <= 0) return;
  for(int i = 0; i < 3; i++) d[i] = u8((d[i] * da + color[i] * a * (1 - da)) / oa);
  d[3] = u8(oa * 255);
}
// 色の置き換え(アルファは保つ)
inline void mix_rgb(Px& d, const cv::Vec3f& color, float a) {
  for(int i = 0; i < 3; i++) d[i] = u8(d[i] + (color[i] - d[i]) * a);
}
// 光(0..1のRGB)をスクリーン合成する。透明部では光の強さがそのまま不透明度になる
inline void screen(Px& d, const cv::Vec3f& l) {
  const float la = clamp01(std::max(l[0], std::max(l[1], l[2])));
  if(la < 1.0f / 512) return;
  const float a = d[3] / 255.0f, oa = a + la - a * la;
  for(int i = 0; i < 3; i++) {
    const float pc = d[i] / 255.0f * a, lc = clamp01(l[i]);
    d[i] = u8((pc + lc - pc * lc) / oa * 255);
  }
  d[3] = u8(oa * 255);
}
// 小さく作った光(CV_32FC3)を拡大して全体にスクリーン合成する
inline void add_light(Mat& img, const Mat& light) {
  const Mat l = grow(light, img.size());
  each(img, [&](Px& c, int x, int y) { screen(c, l.ptr<cv::Vec3f>(y)[x]); });
}

// 透明な余白を四方に足す(影や発光が画像の外へ広がれるように)
inline Mat pad(const Mat& m, int px, int py) {
  px = std::min(std::max(px, 0), 1024);
  py = std::min(std::max(py, 0), 1024);
  if(px == 0 && py == 0) return m.clone();
  Mat r;
  cv::copyMakeBorder(m, r, py, py, px, px, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0, 0));
  return r;
}
// 画面いっぱいの不透明画像以外は、発光がはみ出せるように余白を足す
inline Mat pad_for_glow(FilterInData* f, const Mat& m, int r) {
  if(f->compo && m.cols >= (int)f->compo->size[0] && m.rows >= (int)f->compo->size[1]) return m.clone();
  return pad(m, r, r);
}

// 格子点の乱数をなめらかに補間したノイズ(0..1)
inline float noise(float x, float y, int seed = 0) {
  const float fx_ = std::floor(x), fy_ = std::floor(y);
  const int xi = (int)fx_, yi = (int)fy_;
  float ax = x - fx_, ay = y - fy_;
  ax            = ax * ax * (3 - 2 * ax);
  ay            = ay * ay * (3 - 2 * ay);
  const float a = fx::hash01(xi, yi, seed), b = fx::hash01(xi + 1, yi, seed), c = fx::hash01(xi, yi + 1, seed), d = fx::hash01(xi + 1, yi + 1, seed);
  return (a * (1 - ax) + b * ax) * (1 - ay) + (c * (1 - ax) + d * ax) * ay;
}
inline float fbm(float x, float y, int seed = 0, int octaves = 4) {
  float v = 0, amp = 0.5f, total = 0;
  for(int i = 0; i < octaves; i++) {
    v += noise(x, y, seed + i * 17) * amp;
    total += amp;
    x *= 2;
    y *= 2;
    amp *= 0.5f;
  }
  return v / total;
}

// 画像を横帯に分けて並列に描く。fn(帯の画像, 帯の上端y, 帯の下端y)。帯ごとに同じ順で描くので結果は常に同じ
template <class F> inline void banded(Mat& img, F&& fn) {
  constexpr int band = 90;
#pragma omp parallel for schedule(dynamic, 1)
  for(int y0 = 0; y0 < img.rows; y0 += band) {
    const int y1 = std::min(img.rows, y0 + band);
    Mat roi      = img.rowRange(y0, y1);
    fn(roi, y0, y1);
  }
}

// step画素おきに計算した値を引き延ばした2次元の場(ノイズなどなめらかなものを軽く作る)
template <class F> inline Mat field(cv::Size size, int step, F&& fn) {
  Mat s((size.height + step - 1) / step + 1, (size.width + step - 1) / step + 1, CV_32F);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < s.rows; y++)
    for(int x = 0; x < s.cols; x++) s.at<float>(y, x) = fn((float)(x * step), (float)(y * step));
  if(step == 1) return s(cv::Rect(0, 0, size.width, size.height)).clone();
  Mat r;
  cv::warpAffine(s, r, cv::Matx23f((float)step, 0, 0, 0, (float)step, 0), size, cv::INTER_LINEAR, cv::BORDER_REPLICATE);
  return r;
}

// 代表色をk-meansで求める(初期値は明度順の等分で、結果は常に同じ)
inline std::vector<cv::Vec3f> auto_palette(const Mat& rgba, int k) {
  Mat s;
  cv::resize(rgba, s, {64, 64}, 0, 0, cv::INTER_NEAREST);
  std::vector<cv::Vec3f> px;
  for(int y = 0; y < s.rows; y++)
    for(int x = 0; x < s.cols; x++) {
      const Px& c = s.ptr<Px>(y)[x];
      if(c[3] > 16) px.push_back({(float)c[0], (float)c[1], (float)c[2]});
    }
  if(px.empty()) return {{0, 0, 0}};
  std::sort(px.begin(), px.end(), [](const cv::Vec3f& a, const cv::Vec3f& b) { return a[0] * 3 + a[1] * 6 + a[2] < b[0] * 3 + b[1] * 6 + b[2]; });
  std::vector<cv::Vec3f> cen(k);
  for(int i = 0; i < k; i++) cen[i] = px[(size_t)((i + 0.5) / k * px.size())];
  for(int it = 0; it < 8; it++) {
    std::vector<cv::Vec3f> sum(k, {0, 0, 0});
    std::vector<int> n(k, 0);
    float far_d    = -1;
    cv::Vec3f far_ = px[0];
    for(const auto& c : px) {
      int best = 0;
      float bd = 1e30f;
      for(int i = 0; i < k; i++) {
        const cv::Vec3f d = c - cen[i];
        const float v     = d.dot(d);
        if(v < bd) bd = v, best = i;
      }
      sum[best] += c;
      n[best]++;
      if(bd > far_d) far_d = bd, far_ = c;
    }
    bool used_far = false;
    for(int i = 0; i < k; i++) {
      if(n[i])
        cen[i] = sum[i] * (1.0f / n[i]);
      else if(!used_far)
        cen[i] = far_, used_far = true; // 空の代表色は最も離れた色へ移す
    }
  }
  return cen;
}

// 代表色への置き換え表(5bit x 3ch)
struct PaletteMap {
  std::vector<cv::Vec3b> lut;
  explicit PaletteMap(const std::vector<cv::Vec3f>& pal) : lut(32768) {
    for(int i = 0; i < 32768; i++) {
      const cv::Vec3f c((float)((i >> 10) * 8 + 4), (float)(((i >> 5) & 31) * 8 + 4), (float)((i & 31) * 8 + 4));
      float bd = 1e30f;
      for(const auto& p : pal) {
        const cv::Vec3f d = c - p;
        const float v     = d.dot(d);
        if(v < bd) bd = v, lut[i] = cv::Vec3b(u8(p[0]), u8(p[1]), u8(p[2]));
      }
    }
  }
  const cv::Vec3b& operator()(float r, float g, float b) const { return lut[(u8(r) >> 3 << 10) | (u8(g) >> 3 << 5) | (u8(b) >> 3)]; }
};

inline float bayer(int x, int y, int order) { // 0..1未満
  int v = 0;
  for(int bit = 0; bit < order; bit++) v = (v << 2) | ((((x ^ y) >> bit) & 1) << 1) | ((y >> bit) & 1);
  return (v + 0.5f) / (float)(1 << (2 * order));
}

// 各分類の登録関数
void register_paint(mu::ABIContext* abi);
void register_print(mu::ABIContext* abi);
void register_mosaic(mu::ABIContext* abi);
void register_shadow(mu::ABIContext* abi);
void register_light(mu::ABIContext* abi);
void register_film(mu::ABIContext* abi);
void register_glitch(mu::ABIContext* abi);

} // namespace st
