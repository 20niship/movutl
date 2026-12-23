// 鮮鋭化と膨張・収縮
// CASの式の参考: AMD FidelityFX CAS (MIT) https://github.com/GPUOpen-Effects/FidelityFX-CAS 詳細はNOTICE.md
#include "blur_util.hpp"

namespace blur {
namespace {

using cutil::Prop;
using mu::FilterInData;

bool proc_unsharp(void*, FilterInData* f, const Prop& p) {
  const float amount = std::max(0.0f, fx::get(p, "amount", 180) / 100.0f);
  const float radius = std::clamp(fx::get(p, "radius", 4), 0.0f, 200.0f);
  const float th     = std::max(0.0f, fx::get(p, "threshold", 2));
  Mat m              = fx::view(f->img), soft;
  soft               = gauss(m, std::max(0.1f, radius / 2), std::max(0.1f, radius / 2));
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* d       = m.ptr<cv::Vec4b>(y);
    const auto* s = soft.ptr<cv::Vec4b>(y);
    for(int x = 0; x < m.cols; x++)
      for(int c = 0; c < 3; c++) {
        const int diff = d[x][c] - s[x][c];
        if(std::abs(diff) >= th) d[x][c] = cv::saturate_cast<uint8_t>(d[x][c] + diff * amount);
      }
  }
  return true;
}

// コントラスト適応シャープ(AMD FidelityFX CASの式)
bool proc_cas(void*, FilterInData* f, const Prop& p) {
  const float strength = std::clamp(fx::get(p, "strength", 80) / 100.0f, 0.0f, 1.0f);
  const float peak     = -1.0f / (8.0f - 3.0f * strength);
  Mat m                = fx::view(f->img);
  const Mat src        = m.clone();
  if(strength <= 0) return true;
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    const auto* up  = src.ptr<cv::Vec4b>(std::max(y - 1, 0));
    const auto* mid = src.ptr<cv::Vec4b>(y);
    const auto* dn  = src.ptr<cv::Vec4b>(std::min(y + 1, m.rows - 1));
    auto* d         = m.ptr<cv::Vec4b>(y);
    for(int x = 0; x < m.cols; x++) {
      const int l = std::max(x - 1, 0), r = std::min(x + 1, m.cols - 1);
      for(int c = 0; c < 3; c++) {
        const int a = up[x][c], b = mid[l][c], e = mid[x][c], g = mid[r][c], h = dn[x][c];
        const int mn = std::min({a, b, e, g, h}), mx = std::max({a, b, e, g, h});
        const float amp = mx > 0 ? std::sqrt(std::min(mn, 255 - mx) / (float)mx) : 0.0f;
        const float w   = amp * peak;
        d[x][c]         = cv::saturate_cast<uint8_t>((e + (a + b + g + h) * w) / (1 + 4 * w));
      }
    }
  }
  return true;
}

bool proc_shock(void*, FilterInData* f, const Prop& p) {
  const float amp  = std::clamp(fx::get(p, "amplitude", 100) / 100.0f, 0.0f, 1.0f);
  const float edge = std::clamp(fx::get(p, "edge", 1.5f), 0.0f, 20.0f);
  const int it     = std::clamp((int)fx::get(p, "iterations", 5), 1, 30);
  Mat m            = fx::view(f->img), rgb;
  cv::cvtColor(m, rgb, cv::COLOR_RGBA2RGB);
  const Mat el = cv::getStructuringElement(cv::MORPH_CROSS, {3, 3});
  Mat hi, lo, gray, lap;
  for(int i = 0; i < it; i++) {
    cv::dilate(rgb, hi, el);
    cv::erode(rgb, lo, el);
    cv::cvtColor(rgb, gray, cv::COLOR_RGB2GRAY);
    if(edge > 0.1f) cv::GaussianBlur(gray, gray, {0, 0}, edge);
    cv::Laplacian(gray, lap, CV_16S, 3);
#pragma omp parallel for schedule(static)
    for(int y = 0; y < rgb.rows; y++) {
      auto* d        = rgb.ptr<cv::Vec3b>(y);
      const short* l = lap.ptr<short>(y);
      const auto *a = hi.ptr<cv::Vec3b>(y), *b = lo.ptr<cv::Vec3b>(y);
      for(int x = 0; x < rgb.cols; x++) {
        if(l[x] == 0) continue;
        const auto& t = l[x] < 0 ? a[x] : b[x]; // 凸側は膨張、凹側は収縮して段差にする
        for(int c = 0; c < 3; c++) d[x][c] = cv::saturate_cast<uint8_t>(d[x][c] + (t[c] - d[x][c]) * amp);
      }
    }
  }
  const int from_to[] = {0, 0, 1, 1, 2, 2};
  cv::mixChannels(&rgb, 1, &m, 1, from_to, 3);
  return true;
}

bool proc_morph(void*, FilterInData* f, const Prop& p) {
  const int size    = std::clamp((int)fx::get(p, "size", 6), -200, 200);
  const int channel = fx::get_choice(p, "channel", 0); // 全体|アルファ|色
  const int shape   = fx::get_choice(p, "shape", 0);   // 円|四角|十字
  if(size == 0) return true;
  const int r        = std::abs(size);
  const int shapes[] = {cv::MORPH_ELLIPSE, cv::MORPH_RECT, cv::MORPH_CROSS};
  const int kind     = shapes[std::clamp(shape, 0, 2)];
  const int pad      = size > 0 && channel != 2 ? r : 0;
  Mat src            = padded(f, pad, pad);
  auto op            = [&](const Mat& in, Mat& out) { morph_fast(in, out, size > 0, r, kind); };
  Mat out;
  if(channel == 1) {
    Mat a, b, grown;
    cv::extractChannel(src, a, 3);
    op(a, b);
    // 広がった分の色は周囲の色を膨張させて埋める
    Mat color = unpremul(premul(src));
    morph_fast(color, grown, true, r, kind);
    grown.copyTo(color, a == 0);
    cv::insertChannel(b, color, 3);
    out = color;
  } else {
    op(src, out);
    if(channel == 2) cv::mixChannels(std::vector<Mat>{src}, std::vector<Mat>{out}, {3, 3});
  }
  store(f, out);
  return true;
}

} // namespace

void register_sharpen(mu::ABIContext* abi) {
  fx::add(abi, 0x21400, "アンシャープマスク", "ぼかしとの差分を加えて鮮鋭化する", {fx::num("amount", "量(%)", 180, 0, 1000), fx::num("radius", "半径", 4, 0, 200, 0.2f), fx::num("threshold", "しきい値", 2, 0, 255)}, &proc_unsharp);
  fx::add(abi, 0x21401, "コントラスト適応シャープ", "白飛びを抑えて鮮鋭化する", {fx::num("strength", "強さ", 80, 0, 100)}, &proc_cas);
  fx::add(abi, 0x21402, "ショックフィルタ", "輪郭を段差状にして強く締める", {fx::num("amplitude", "強さ", 100, 0, 100), fx::num("edge", "輪郭の検出幅", 1.5f, 0, 20, 0.1f), fx::num("iterations", "反復", 5, 1, 30, 0.2f)}, &proc_shock);
  fx::add(abi, 0x21403, "膨張・収縮", "最大値/最小値フィルタで形を太らせる・痩せさせる", {fx::num("size", "大きさ(負で収縮)", 6, -200, 200, 0.2f), fx::choice("channel", "対象", 0, "全体|アルファ|色"), fx::choice("shape", "形", 0, "円|四角|十字")}, &proc_morph);
}

} // namespace blur
