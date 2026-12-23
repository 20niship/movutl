// やわらかいぼかし(ガウス/小数/クロス/境界/ソフトフォーカス/ディフュージョン/すりガラス/散乱)
#include "blur_util.hpp"

namespace blur {
namespace {

using cutil::Prop;
using mu::FilterInData;

int ceil3(float s) { return (int)std::ceil(std::max(0.0f, s) * 2.5f); }

bool proc_gaussian(void*, FilterInData* f, const Prop& p) {
  const float sx = std::max(0.0f, fx::get(p, "sigma_x", 12)), sy = std::max(0.0f, fx::get(p, "sigma_y", 12));
  const bool edge = fx::get_check(p, "repeat_edge", false);
  return process(f, edge ? 0 : ceil3(sx), edge ? 0 : ceil3(sy), [&](Mat& m) { m = gauss(m, sx, sy, edge ? cv::BORDER_REPLICATE : cv::BORDER_CONSTANT); });
}

// 端を小数にした1次元カーネル。shape: 0=ボックス 1=三角 2=ガウス
Mat frac_kernel(float r, int shape) {
  const int n = (int)std::ceil(r);
  Mat k(2 * n + 1, 1, CV_32F);
  for(int i = -n; i <= n; i++) {
    const float cover = std::clamp(r + 1.0f - std::abs((float)i), 0.0f, 1.0f);
    float w           = cover;
    if(shape == 1) w = std::max(0.0f, 1.0f - std::abs((float)i) / (r + 1.0f));
    if(shape == 2) w = std::exp(-0.5f * (float)(i * i) / std::max(0.01f, r * r / 4.0f)) * cover;
    k.at<float>(i + n) = w;
  }
  k /= cv::sum(k)[0];
  return k;
}

bool proc_subpixel(void*, FilterInData* f, const Prop& p) {
  const float rx = std::clamp(fx::get(p, "radius_x", 6.5f), 0.0f, 200.0f), ry = std::clamp(fx::get(p, "radius_y", 6.5f), 0.0f, 200.0f);
  const int shape = fx::get_choice(p, "shape", 0);
  return process(f, (int)std::ceil(rx), (int)std::ceil(ry), [&](Mat& m) {
    Mat out;
    cv::sepFilter2D(m, out, CV_32F, frac_kernel(rx, shape), frac_kernel(ry, shape), {-1, -1}, 0, cv::BORDER_CONSTANT);
    m = out;
  });
}

bool proc_cross(void*, FilterInData* f, const Prop& p) {
  const int rx = std::clamp((int)fx::get(p, "radius_x", 60), 0, 500), ry = std::clamp((int)fx::get(p, "radius_y", 60), 0, 500);
  const int mode = fx::get_choice(p, "mode", 0); // 平均|比較明|加算
  return process(f, rx, ry, [&](Mat& m) {
    Mat h, v;
    cv::blur(m, h, cv::Size(2 * rx + 1, 1), {-1, -1}, cv::BORDER_CONSTANT);
    cv::blur(m, v, cv::Size(1, 2 * ry + 1), {-1, -1}, cv::BORDER_CONSTANT);
    if(mode == 1)
      cv::max(h, v, m);
    else if(mode == 2) {
      cv::add(h, v, m);
      cv::min(m, cv::Scalar::all(255), m);
    } else
      cv::addWeighted(h, 0.5, v, 0.5, 0, m);
  });
}

bool proc_border(void*, FilterInData* f, const Prop& p) {
  const float r  = std::clamp(fx::get(p, "radius", 12), 0.0f, 200.0f);
  const int axis = fx::get_choice(p, "axis", 0); // 両方|横|縦
  const float sx = axis == 2 ? 0 : r / 2, sy = axis == 1 ? 0 : r / 2;
  Mat src  = premul(padded(f, axis == 2 ? 0 : (int)r, axis == 1 ? 0 : (int)r));
  Mat soft = gauss(src, sx, sy, cv::BORDER_CONSTANT);
  Mat hard = unpremul(src), edge = unpremul(soft);
  // 不透明な画素の色は保ち、アルファだけをぼかしたものに置き換える
#pragma omp parallel for schedule(static)
  for(int y = 0; y < edge.rows; y++) {
    auto* d       = edge.ptr<cv::Vec4b>(y);
    const auto* s = hard.ptr<cv::Vec4b>(y);
    for(int x = 0; x < edge.cols; x++)
      if(s[x][3] > 0) {
        const float k = s[x][3] / 255.0f;
        for(int c = 0; c < 3; c++) d[x][c] = cv::saturate_cast<uint8_t>(d[x][c] + (s[x][c] - d[x][c]) * k);
      }
  }
  store(f, edge);
  return true;
}

// 乗算済みのbaseへ、ぼかした像glowを合成する。mode: 0=通常 1=スクリーン 2=比較明
void blend(Mat& base, const Mat& glow, int mode, float mix) {
#pragma omp parallel for schedule(static)
  for(int y = 0; y < base.rows; y++) {
    auto* b       = base.ptr<cv::Vec4f>(y);
    const auto* g = glow.ptr<cv::Vec4f>(y);
    for(int x = 0; x < base.cols; x++) {
      cv::Vec4f r;
      for(int c = 0; c < 4; c++) r[c] = mode == 1 ? b[x][c] + g[x][c] - b[x][c] * g[x][c] / 255.0f : mode == 2 ? std::max(b[x][c], g[x][c]) : g[x][c];
      b[x] += (r - b[x]) * mix;
    }
  }
}

bool proc_soft_focus(void*, FilterInData* f, const Prop& p) {
  const float r   = std::clamp(fx::get(p, "radius", 30), 0.0f, 300.0f);
  const float mix = std::clamp(fx::get(p, "mix", 70) / 100.0f, 0.0f, 1.0f);
  const int mode  = fx::get_choice(p, "blend_mode", 1);
  return process(f, 0, 0, [&](Mat& m) {
    Mat g = gauss(m, r / 2, r / 2);
    blend(m, g, mode, mix);
  });
}

bool proc_diffusion(void*, FilterInData* f, const Prop& p) {
  const float strength = std::max(0.0f, fx::get(p, "strength", 120) / 100.0f);
  const float r        = std::clamp(fx::get(p, "radius", 45), 0.0f, 300.0f);
  const bool keep      = fx::get_check(p, "keep_size", false);
  const int pad        = keep ? 0 : (int)r;
  return process(f, pad, pad, [&](Mat& m) {
    Mat hi = m.clone();
#pragma omp parallel for schedule(static)
    for(int y = 0; y < hi.rows; y++) {
      auto* d = hi.ptr<cv::Vec4f>(y);
      for(int x = 0; x < hi.cols; x++) {
        const float k = luma(d[x][0], d[x][1], d[x][2]) / 255.0f;
        d[x] *= std::min(1.0f, k * k * strength);
      }
    }
    Mat g = gauss(hi, r / 2, r / 2, cv::BORDER_CONSTANT);
    g *= 1.3;
    cv::min(g, cv::Scalar::all(255), g);
    blend(m, g, 1, 1.0f);
  });
}

// 画素ごとに(dx,dy)だけずれた位置を拾う
template <typename F> Mat displace(const Mat& src, F&& offset) {
  Mat out(src.size(), src.type());
#pragma omp parallel for schedule(static)
  for(int y = 0; y < src.rows; y++) {
    auto* d = out.ptr<cv::Vec4f>(y);
    for(int x = 0; x < src.cols; x++) {
      const cv::Point2f o = offset(x, y);
      d[x]                = sample(src, x + o.x, y + o.y);
    }
  }
  return out;
}

bool proc_frosted(void*, FilterInData* f, const Prop& p) {
  const float blur_r   = std::clamp(fx::get(p, "blur", 6), 0.0f, 100.0f);
  const float scatter  = std::clamp(fx::get(p, "scatter", 14), 0.0f, 300.0f);
  const mu::Vec4b tint = fx::get_color(p, "tint", mu::Vec4b(200, 225, 255, 50));
  return process(f, 0, 0, [&](Mat& m) {
    // 粒の大きさを持ったなめらかな乱数場
    Mat noise(std::max(2, m.rows / 6 + 2), std::max(2, m.cols / 6 + 2), CV_32FC2);
    for(int y = 0; y < noise.rows; y++)
      for(int x = 0; x < noise.cols; x++) noise.at<cv::Vec2f>(y, x) = {fx::hash01(x, y, 1) * 2 - 1, fx::hash01(x, y, 2) * 2 - 1};
    Mat field;
    cv::resize(noise, field, m.size(), 0, 0, cv::INTER_CUBIC);
    m             = displace(gauss(m, blur_r / 2, blur_r / 2), [&](int x, int y) {
      const auto& v = field.ptr<cv::Vec2f>(y)[x];
      return cv::Point2f(v[0] * scatter, v[1] * scatter);
    });
    const float a = tint[3] / 255.0f;
#pragma omp parallel for schedule(static)
    for(int y = 0; y < m.rows; y++) {
      auto* d = m.ptr<cv::Vec4f>(y);
      for(int x = 0; x < m.cols; x++)
        for(int c = 0; c < 3; c++) d[x][c] += (tint[c] * d[x][3] / 255.0f - d[x][c]) * a;
    }
  });
}

bool proc_scatter(void*, FilterInData* f, const Prop& p) {
  const float amount = std::clamp(fx::get(p, "amount", 30), 0.0f, 500.0f);
  const int dir      = fx::get_choice(p, "direction", 0); // 両方|横|縦
  const int seed     = (int)fx::get(p, "seed", 0) + (fx::get_check(p, "animate", false) ? f->frame * 7919 : 0);
  return process(f, dir == 2 ? 0 : (int)amount, dir == 1 ? 0 : (int)amount, [&](Mat& m) {
    const Mat src = m.clone();
    m             = displace(src, [&](int x, int y) { return cv::Point2f(dir == 2 ? 0.0f : std::round((fx::hash01(x, y, seed) * 2 - 1) * amount), dir == 1 ? 0.0f : std::round((fx::hash01(x, y, seed + 1) * 2 - 1) * amount)); });
  });
}

} // namespace

void register_soft(mu::ABIContext* abi) {
  fx::add(abi, 0x21000, "ガウスぼかし", "正規分布の重みによる滑らかなぼかし", {fx::num("sigma_x", "横の強さ", 12, 0, 300, 0.5f), fx::num("sigma_y", "縦の強さ", 12, 0, 300, 0.5f), fx::check("repeat_edge", "端の画素を繰り返す", false)}, &proc_gaussian);
  fx::add(abi, 0x21001, "小数ぼかし", "半径を小数で指定できるぼかし", {fx::num("radius_x", "横半径", 6.5f, 0, 200, 0.1f), fx::num("radius_y", "縦半径", 6.5f, 0, 200, 0.1f), fx::choice("shape", "形", 0, "ボックス|三角|ガウス")}, &proc_subpixel);
  fx::add(abi, 0x21002, "クロスぼかし", "縦と横のぼかしを合成した十字状のぼけ", {fx::num("radius_x", "横半径", 60, 0, 500), fx::num("radius_y", "縦半径", 60, 0, 500), fx::choice("mode", "合成", 0, "平均|比較明|加算")}, &proc_cross);
  fx::add(abi, 0x21003, "境界ぼかし(アルファ縁)", "アルファの縁だけをぼかす", {fx::num("radius", "半径", 12, 0, 200), fx::choice("axis", "方向", 0, "両方|横|縦")}, &proc_border);
  fx::add(abi, 0x21004, "ソフトフォーカス(合成)", "ぼかし像を重ねて柔らかくする", {fx::num("radius", "半径", 30, 0, 300), fx::num("mix", "適用量", 70, 0, 100), fx::choice("blend_mode", "合成", 1, "通常|スクリーン|比較明")}, &proc_soft_focus);
  fx::add(abi, 0x21005, "拡散光ディフュージョン", "明部の光がふわっと滲む", {fx::num("strength", "強さ", 120, 0, 500), fx::num("radius", "半径", 45, 0, 300), fx::check("keep_size", "サイズを固定", false)}, &proc_diffusion);
  fx::add(abi, 0x21006, "すりガラス", "ランダムな変位とぼかしで曇りガラス風", {fx::num("blur", "ぼかし", 6, 0, 100), fx::num("scatter", "ゆがみ", 14, 0, 300), fx::color("tint", "色味(αが強さ)", 200, 225, 255, 50)}, &proc_frosted);
  fx::add(abi, 0x21007, "拡散(散乱)", "画素を周囲へランダムに飛ばす", {fx::num("amount", "距離", 30, 0, 500), fx::choice("direction", "方向", 0, "両方|横|縦"), fx::num("seed", "乱数の種", 0, 0, 9999), fx::check("animate", "毎フレーム変化", false)}, &proc_scatter);
}

} // namespace blur
