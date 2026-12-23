// 平滑化(輪郭保持・ノイズ低減)
#include "blur_util.hpp"

namespace blur {
namespace {

using cutil::Prop;
using mu::FilterInData;

// RGBだけを処理してアルファは元のまま書き戻す
template <typename F> bool on_rgb(FilterInData* f, F&& fn) {
  Mat m = fx::view(f->img), rgb, out;
  cv::cvtColor(m, rgb, cv::COLOR_RGBA2RGB);
  fn(rgb, out);
  const int from_to[] = {0, 0, 1, 1, 2, 2};
  cv::mixChannels(&out, 1, &m, 1, from_to, 3);
  return true;
}

// 縮小して処理し、差分を元解像度へ戻すと細部が消えないので、縮小像そのものを拡大する(平滑化系向け)
template <typename F> void scaled(const Mat& src, Mat& dst, int factor, F&& fn) {
  if(factor <= 1 || src.cols < factor * 2 || src.rows < factor * 2) {
    fn(src, dst, 1);
    return;
  }
  Mat small, out;
  cv::resize(src, small, cv::Size(src.cols / factor, src.rows / factor), 0, 0, cv::INTER_AREA);
  fn(small, out, factor);
  cv::resize(out, dst, src.size(), 0, 0, cv::INTER_LINEAR);
}

bool proc_bilateral(void*, FilterInData* f, const Prop& p) {
  const float ss = std::clamp(fx::get(p, "sigma_space", 8), 0.0f, 100.0f);
  const float sc = std::clamp(fx::get(p, "sigma_color", 60), 1.0f, 255.0f);
  if(ss < 0.5f) return true;
  return on_rgb(f, [&](const Mat& in, Mat& out) { scaled(in, out, (int)std::ceil(ss / 4.0f), [&](const Mat& s, Mat& d, int k) { cv::bilateralFilter(s, d, std::max(3, (int)(ss / k) * 2 + 1), sc, ss / k); }); });
}

bool proc_smart(void*, FilterInData* f, const Prop& p) {
  const int r    = std::clamp((int)fx::get(p, "radius", 7), 0, 100);
  const float th = std::max(1.0f, fx::get(p, "threshold", 30));
  return on_rgb(f, [&](const Mat& in, Mat& out) {
    Mat blurred;
    cv::blur(in, blurred, cv::Size(2 * r + 1, 2 * r + 1));
    out.create(in.size(), in.type());
#pragma omp parallel for schedule(static)
    for(int y = 0; y < in.rows; y++) {
      const auto *a = in.ptr<cv::Vec3b>(y), *b = blurred.ptr<cv::Vec3b>(y);
      auto* d = out.ptr<cv::Vec3b>(y);
      for(int x = 0; x < in.cols; x++) {
        const int diff = std::max({std::abs(a[x][0] - b[x][0]), std::abs(a[x][1] - b[x][1]), std::abs(a[x][2] - b[x][2])});
        const float w  = std::clamp(2.0f - diff / th * 1.0f, 0.0f, 1.0f); // thまでは全適用、2thで0
        for(int c = 0; c < 3; c++) d[x][c] = cv::saturate_cast<uint8_t>(a[x][c] + (b[x][c] - a[x][c]) * w);
      }
    }
  });
}

bool proc_median(void*, FilterInData* f, const Prop& p) {
  const int r     = std::clamp((int)fx::get(p, "radius", 5), 0, 100);
  const float pct = std::clamp(fx::get(p, "percentile", 50), 0.0f, 100.0f);
  if(r == 0) return true;
  return on_rgb(f, [&](const Mat& in, Mat& out) {
    scaled(in, out, (r + 3) / 4, [&](const Mat& s, Mat& d, int k) {
      const int n = std::max(1, r / k) * 2 + 1;
      Mat med, ext;
      cv::medianBlur(s, med, n);
      const Mat el = cv::getStructuringElement(cv::MORPH_ELLIPSE, {n, n});
      // 中央値を軸に、最小値(0%)〜最大値(100%)へ補間する
      if(pct < 50)
        cv::erode(s, ext, el);
      else
        cv::dilate(s, ext, el);
      const double t = std::abs(pct - 50) / 50.0;
      cv::addWeighted(med, 1 - t, ext, t, 0, d);
    });
  });
}

// ガイド付きフィルタ(チャンネルごと)。guide/srcはCV_32FC3、値は0..1
Mat guided(const Mat& guide, const Mat& src, int r, float eps) {
  const cv::Size k(2 * r + 1, 2 * r + 1);
  Mat mi, mp, mii, mip, a, b;
  cv::boxFilter(guide, mi, -1, k);
  cv::boxFilter(src, mp, -1, k);
  cv::boxFilter(guide.mul(guide), mii, -1, k);
  cv::boxFilter(guide.mul(src), mip, -1, k);
  Mat var = mii - mi.mul(mi), cov = mip - mi.mul(mp);
  cv::divide(cov, var + cv::Scalar::all(eps), a);
  b = mp - a.mul(mi);
  cv::boxFilter(a, a, -1, k);
  cv::boxFilter(b, b, -1, k);
  return a.mul(guide) + b;
}

bool proc_guided(void*, FilterInData* f, const Prop& p) {
  const int r     = std::clamp((int)fx::get(p, "radius", 12), 1, 200);
  const float eps = std::max(0.01f, fx::get(p, "epsilon", 20)) / 100.0f;
  return on_rgb(f, [&](const Mat& in, Mat& out) {
    Mat s, res;
    in.convertTo(s, CV_32F, 1.0 / 255);
    scaled(s, res, std::max(1, std::min(4, r / 4)), [&](const Mat& sm, Mat& d, int k) { d = guided(sm, sm, std::max(1, r / k), eps * eps); });
    res.convertTo(out, CV_8U, 255);
  });
}

bool proc_rolling(void*, FilterInData* f, const Prop& p) {
  const float ss = std::clamp(fx::get(p, "sigma_s", 6), 0.5f, 100.0f);
  const float sr = std::clamp(fx::get(p, "sigma_r", 15), 1.0f, 100.0f) / 100.0f;
  const int it   = std::clamp((int)fx::get(p, "iterations", 4), 1, 12);
  return on_rgb(f, [&](const Mat& in, Mat& out) {
    Mat s, res;
    in.convertTo(s, CV_32F, 1.0 / 255);
    scaled(s, res, std::max(1, std::min(4, (int)ss / 2)), [&](const Mat& sm, Mat& d, int k) {
      Mat j = gauss(sm, ss / k, ss / k); // 小さな模様を消してから、大きな輪郭を復元していく
      for(int i = 0; i < it; i++) j = guided(j, sm, std::max(1, (int)(ss * 1.5f / k)), sr * sr * 0.1f);
      d = j;
    });
    res.convertTo(out, CV_8U, 255);
  });
}

bool proc_nlmeans(void*, FilterInData* f, const Prop& p) {
  const float h    = std::max(1.0f, fx::get(p, "strength", 20));
  const int patch  = std::clamp((int)fx::get(p, "patch", 2), 1, 5);
  const int search = std::clamp((int)fx::get(p, "search", 2), 1, 8);
  return on_rgb(f, [&](const Mat& in, Mat& out) {
    Mat gray, src;
    cv::cvtColor(in, gray, cv::COLOR_RGB2GRAY);
    in.convertTo(src, CV_32F);
    Mat sum = Mat::zeros(in.size(), CV_32FC3), wsum = Mat::zeros(in.size(), CV_32F), pad_g, pad_c;
    cv::copyMakeBorder(gray, pad_g, search, search, search, search, cv::BORDER_REFLECT_101);
    cv::copyMakeBorder(src, pad_c, search, search, search, search, cv::BORDER_REFLECT_101);
    float lut[256];
    for(int i = 0; i < 256; i++) lut[i] = std::exp(-(float)(i * i) / (h * h));
    const Mat lutm(1, 256, CV_32F, lut);
    // 探索オフセットごとに、パッチ差を箱型フィルタでまとめて求める
    Mat diff, dist, w;
    for(int dy = -search; dy <= search; dy++)
      for(int dx = -search; dx <= search; dx++) {
        const cv::Rect roi(search + dx, search + dy, in.cols, in.rows);
        cv::absdiff(gray, pad_g(roi), diff);
        cv::boxFilter(diff, dist, -1, {2 * patch + 1, 2 * patch + 1});
        cv::LUT(dist, lutm, w);
        const Mat shifted = pad_c(roi);
#pragma omp parallel for schedule(static)
        for(int y = 0; y < in.rows; y++) {
          const float* wp = w.ptr<float>(y);
          const auto* c   = shifted.ptr<cv::Vec3f>(y);
          auto* s         = sum.ptr<cv::Vec3f>(y);
          float* ws       = wsum.ptr<float>(y);
          for(int x = 0; x < in.cols; x++) {
            s[x] += c[x] * wp[x];
            ws[x] += wp[x];
          }
        }
      }
    out.create(in.size(), in.type());
#pragma omp parallel for schedule(static)
    for(int y = 0; y < in.rows; y++) {
      const auto* s   = sum.ptr<cv::Vec3f>(y);
      const float* ws = wsum.ptr<float>(y);
      auto* d         = out.ptr<cv::Vec3b>(y);
      for(int x = 0; x < in.cols; x++)
        for(int c = 0; c < 3; c++) d[x][c] = cv::saturate_cast<uint8_t>(s[x][c] / ws[x]);
    }
  });
}

bool proc_anisotropic(void*, FilterInData* f, const Prop& p) {
  const float amp   = std::clamp(fx::get(p, "amplitude", 16), 0.0f, 100.0f);
  const float sharp = std::clamp(fx::get(p, "sharpness", 30) / 100.0f, 0.0f, 1.0f);
  const float aniso = std::clamp(fx::get(p, "anisotropy", 90) / 100.0f, 0.0f, 1.0f);
  if(amp <= 0) return true;
  return process(f, 0, 0, [&](Mat& m) {
    Mat gray, gx, gy;
    cv::cvtColor(m, gray, cv::COLOR_RGBA2GRAY);
    cv::Sobel(gray, gx, CV_32F, 1, 0);
    cv::Sobel(gray, gy, CV_32F, 0, 1);
    const Mat jxx = gauss(gx.mul(gx), 3, 3), jyy = gauss(gy.mul(gy), 3, 3), jxy = gauss(gx.mul(gy), 3, 3);
    const Mat src   = m.clone();
    const int steps = std::clamp((int)(amp / 2), 2, 10);
    const float len = amp / steps;
#pragma omp parallel for schedule(static)
    for(int y = 0; y < m.rows; y++) {
      auto* d = m.ptr<cv::Vec4f>(y);
      for(int x = 0; x < m.cols; x++) {
        const float a = jxx.ptr<float>(y)[x], b = jyy.ptr<float>(y)[x], c = jxy.ptr<float>(y)[x];
        const float th  = 0.5f * std::atan2(2 * c, a - b) + PI / 2; // 勾配と直交=輪郭の向き
        const float coh = (a + b) > 1 ? std::hypot(a - b, 2 * c) / (a + b) : 0;
        const float dx = std::cos(th) * len, dy = std::sin(th) * len;
        cv::Vec4f acc = src.ptr<cv::Vec4f>(y)[x];
        float ws      = 1;
        for(int i = 1; i <= steps; i++) {
          const float w = 1.0f - (float)i / (steps + 1);
          acc += (sample(src, x + dx * i, y + dy * i) + sample(src, x - dx * i, y - dy * i)) * w;
          ws += 2 * w;
        }
        acc *= 1.0f / ws;
        // 輪郭がはっきりしない所は異方性を下げる。sharpnessは強い輪郭で元画像を残す割合
        const float keep = sharp * coh * std::min(1.0f, (a + b) / 100000.0f) + (1 - aniso) * 0.5f;
        d[x]             = acc + (src.ptr<cv::Vec4f>(y)[x] - acc) * std::min(keep, 1.0f);
      }
    }
  });
}

bool proc_remove_grain(void*, FilterInData* f, const Prop& p) {
  const float strength = std::clamp(fx::get(p, "strength", 60), 0.0f, 100.0f);
  const float temporal = std::clamp(fx::get(p, "temporal", 40) / 100.0f, 0.0f, 0.95f);
  if(strength <= 0) return true;
  const Mat prev = previous_frame(f, 1, fx::view(f->img));
  return on_rgb(f, [&](const Mat& in, Mat& out) {
    cv::bilateralFilter(in, out, 7, 8 + strength * 0.8, 3);
    if(prev.empty() || temporal <= 0) return;
    // 動きの小さい画素だけ前フレームと混ぜる
#pragma omp parallel for schedule(static)
    for(int y = 0; y < out.rows; y++) {
      auto* d       = out.ptr<cv::Vec3b>(y);
      const auto* q = prev.ptr<cv::Vec4b>(y);
      for(int x = 0; x < out.cols; x++) {
        const int diff = std::abs(d[x][0] - q[x][0]) + std::abs(d[x][1] - q[x][1]) + std::abs(d[x][2] - q[x][2]);
        const float w  = temporal * std::max(0.0f, 1.0f - diff / 90.0f);
        for(int c = 0; c < 3; c++) d[x][c] = cv::saturate_cast<uint8_t>(d[x][c] + (q[x][c] - d[x][c]) * w);
      }
    }
  });
}

bool proc_deband(void*, FilterInData* f, const Prop& p) {
  const float th = std::max(0.1f, fx::get(p, "threshold", 6));
  const int r    = std::clamp((int)fx::get(p, "range", 24), 1, 200);
  return on_rgb(f, [&](const Mat& in, Mat& out) {
    Mat mean;
    cv::boxFilter(in, mean, CV_16U, {2 * r + 1, 2 * r + 1}, {-1, -1}, false);
    mean.convertTo(mean, CV_32F, 1.0 / ((2 * r + 1) * (2 * r + 1)));
    out.create(in.size(), in.type());
#pragma omp parallel for schedule(static)
    for(int y = 0; y < in.rows; y++) {
      const auto* a = in.ptr<cv::Vec3b>(y);
      const auto* b = mean.ptr<cv::Vec3f>(y);
      auto* d       = out.ptr<cv::Vec3b>(y);
      for(int x = 0; x < in.cols; x++) {
        const float diff = std::max({std::abs(a[x][0] - b[x][0]), std::abs(a[x][1] - b[x][1]), std::abs(a[x][2] - b[x][2])});
        const float w    = std::clamp(2.0f - diff / th, 0.0f, 1.0f);
        const float n    = (fx::hash01(x, y, 17) - 0.5f) * 2.0f * w; // 量子化の段差を散らすディザ
        for(int c = 0; c < 3; c++) d[x][c] = cv::saturate_cast<uint8_t>(a[x][c] + (b[x][c] - a[x][c]) * w + n);
      }
    }
  });
}

} // namespace

void register_smooth(mu::ABIContext* abi) {
  fx::add(abi, 0x21200, "バイラテラルぼかし", "輪郭を残して平坦部だけぼかす", {fx::num("sigma_space", "範囲", 8, 0, 100), fx::num("sigma_color", "色の許容差", 60, 1, 255)}, &proc_bilateral);
  fx::add(abi, 0x21201, "スマートぼかし", "差がしきい値以下の所だけをぼかす", {fx::num("radius", "半径", 7, 0, 100), fx::num("threshold", "しきい値", 30, 1, 255)}, &proc_smart);
  fx::add(abi, 0x21202, "メディアン", "近傍の中央値で点ノイズを消し絵画風にもする", {fx::num("radius", "半径", 5, 0, 100), fx::num("percentile", "百分位(50が中央値)", 50, 0, 100)}, &proc_median);
  fx::add(abi, 0x21203, "ガイデッドぼかし", "輪郭を保つ平滑化", {fx::num("radius", "半径", 12, 1, 200), fx::num("epsilon", "平滑度", 20, 0.1f, 100)}, &proc_guided);
  fx::add(abi, 0x21204, "ローリングガイダンス平滑化", "細かい模様だけを消して大きな構造を残す", {fx::num("sigma_s", "消す模様の大きさ", 6, 0.5f, 100, 0.2f), fx::num("sigma_r", "輪郭の許容差", 15, 1, 100), fx::num("iterations", "反復", 4, 1, 12, 0.1f)}, &proc_rolling);
  fx::add(abi, 0x21205, "NL-Means平滑化", "似た小領域の平均で質感を保ちノイズを減らす", {fx::num("strength", "強さ", 20, 1, 100), fx::num("patch", "パッチ半径", 2, 1, 5, 0.1f), fx::num("search", "探索半径", 2, 1, 8, 0.1f)}, &proc_nlmeans);
  fx::add(abi, 0x21206, "異方性平滑化", "輪郭の向きに沿って平滑化し絵画風にする", {fx::num("amplitude", "長さ", 16, 0, 100), fx::num("sharpness", "輪郭の保持", 30, 0, 100), fx::num("anisotropy", "異方性", 90, 0, 100)}, &proc_anisotropic);
  fx::add(abi, 0x21207, "グレイン除去", "粒状ノイズを低減する", {fx::num("strength", "強さ", 60, 0, 100), fx::num("temporal", "時間方向", 40, 0, 95)}, &proc_remove_grain);
  fx::add(abi, 0x21208, "バンディング除去", "階調の縞をならす", {fx::num("threshold", "しきい値", 6, 0.1f, 64, 0.2f), fx::num("range", "範囲", 24, 1, 200)}, &proc_deband);
}

} // namespace blur
