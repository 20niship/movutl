// レンズ系のぼけ(レンズ/玉ボケ/チルトシフト/球面収差/マップ)
#include "blur_util.hpp"

namespace blur {
namespace {

using cutil::Prop;
using mu::FilterInData;

// 絞り形状のカーネル。blades<3は円。ring: 正で縁、負で芯を強める(-1..1)
Mat aperture(float radius, int blades, float rot_deg, float ring = 0.0f) {
  const int n = std::max(1, (int)std::ceil(radius));
  Mat k(2 * n + 1, 2 * n + 1, CV_32F, cv::Scalar(0));
  const float rot = rot_deg * PI / 180.0f, seg = blades >= 3 ? 2 * PI / blades : 0;
  for(int y = -n; y <= n; y++)
    for(int x = -n; x <= n; x++) {
      const float d = std::hypot((float)x, (float)y);
      float edge    = radius + 0.5f;
      if(blades >= 3) {
        const float a = std::atan2((float)y, (float)x) - rot;
        const float m = a - seg * std::floor(a / seg) - seg / 2;
        edge          = (radius + 0.5f) * std::cos(seg / 2) / std::cos(m);
      }
      const float cover         = std::clamp(edge - d + 0.5f, 0.0f, 1.0f);
      const float t             = std::min(1.0f, d / std::max(edge, 0.001f));
      const float w             = ring >= 0 ? 1.0f - ring + ring * 2.5f * t * t * t * t : 1.0f + ring * std::pow(t, 0.5f) * 0.95f;
      k.at<float>(y + n, x + n) = cover * std::max(0.0f, w);
    }
  const double s = cv::sum(k)[0];
  if(s > 0)
    k /= s;
  else
    k.at<float>(n, n) = 1;
  return k;
}

// 大きい半径は縮小して畳み込む
Mat convolve_aperture(const Mat& src, float radius, int blades, float rot, float ring = 0.0f) {
  const float scale = std::min(1.0f, 8.0f / std::max(radius, 0.001f));
  Mat small         = src, out;
  if(scale < 1.0f) cv::resize(src, small, cv::Size(std::max(1, (int)(src.cols * scale)), std::max(1, (int)(src.rows * scale))), 0, 0, cv::INTER_AREA);
  cv::filter2D(small, out, CV_32F, aperture(radius * scale, blades, rot, ring), {-1, -1}, 0, cv::BORDER_REPLICATE);
  if(scale < 1.0f) {
    Mat up;
    cv::resize(out, up, src.size(), 0, 0, cv::INTER_LINEAR);
    return up;
  }
  return out;
}

// 明るい部分ほど重みを上げる(k倍)。逆変換は1/k
void boost_highlights(Mat& m, float boost) {
  if(boost <= 0) return;
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* d = m.ptr<cv::Vec4f>(y);
    for(int x = 0; x < m.cols; x++) {
      const float a = d[x][3];
      if(a <= 0) continue;
      const float l  = std::clamp(luma(d[x][0], d[x][1], d[x][2]) / a, 0.0f, 1.0f);
      const float l2 = l * l, w = 1.0f + boost * l2 * l2 * l2;
      d[x] *= w;
    }
  }
}

bool proc_lens(void*, FilterInData* f, const Prop& p) {
  const float r     = std::clamp(fx::get(p, "radius", 18), 0.0f, 200.0f);
  const int blades  = (int)fx::get(p, "blades", 6);
  const float rot   = fx::get(p, "rotation", 0);
  const float boost = std::max(0.0f, fx::get(p, "highlight_boost", 100) / 100.0f) * 12.0f;
  return process(f, 0, 0, [&](Mat& m) {
    boost_highlights(m, boost); // 重み(アルファ)も一緒に増えるので、ぼかした後に割ると明部が勝つ
    Mat alpha;
    cv::extractChannel(fx::view(f->img), alpha, 3);
    m = convolve_aperture(m, r, blades, rot);
    Mat a(m.size(), CV_32F), ab;
    alpha.convertTo(a, CV_32F);
    ab = convolve_aperture(a, r, blades, rot);
#pragma omp parallel for schedule(static)
    for(int y = 0; y < m.rows; y++) {
      auto* d        = m.ptr<cv::Vec4f>(y);
      const float* t = ab.ptr<float>(y);
      for(int x = 0; x < m.cols; x++)
        if(d[x][3] > 0.001f) d[x] *= t[x] / d[x][3];
    }
  });
}

bool proc_bokeh_dots(void*, FilterInData* f, const Prop& p) {
  const float th     = std::clamp(fx::get(p, "threshold", 75) / 100.0f, 0.0f, 0.999f);
  const float size   = std::clamp(fx::get(p, "size", 36), 1.0f, 200.0f);
  const int shape    = fx::get_choice(p, "shape", 0); // 円|三角|四角|五角|六角|八角
  const float amount = std::max(0.0f, fx::get(p, "amount", 100) / 100.0f);
  const int blades[] = {0, 3, 4, 5, 6, 8};
  return process(f, 0, 0, [&](Mat& m) {
    Mat hi = m.clone();
#pragma omp parallel for schedule(static)
    for(int y = 0; y < hi.rows; y++) {
      auto* d = hi.ptr<cv::Vec4f>(y);
      for(int x = 0; x < hi.cols; x++) {
        const float l = luma(d[x][0], d[x][1], d[x][2]) / 255.0f;
        d[x] *= std::clamp((l - th) / (1.0f - th), 0.0f, 1.0f);
      }
    }
    Mat g = convolve_aperture(hi, size, blades[std::clamp(shape, 0, 5)], 0);
    g *= amount * 4.0f;
    cv::min(g, cv::Scalar::all(255), g);
#pragma omp parallel for schedule(static)
    for(int y = 0; y < m.rows; y++) {
      auto* d       = m.ptr<cv::Vec4f>(y);
      const auto* s = g.ptr<cv::Vec4f>(y);
      for(int x = 0; x < m.cols; x++)
        for(int c = 0; c < 4; c++) d[x][c] += s[x][c] - d[x][c] * s[x][c] / 255.0f;
    }
  });
}

bool proc_spherical(void*, FilterInData* f, const Prop& p) {
  const float r    = std::clamp(fx::get(p, "radius", 20), 0.0f, 200.0f);
  const float ring = std::clamp(fx::get(p, "aberration", 90) / 100.0f, -1.0f, 1.0f);
  return process(f, (int)r, (int)r, [&](Mat& m) { m = convolve_aperture(m, r, 0, 0, ring); });
}

bool proc_tilt_shift(void*, FilterInData* f, const Prop& p) {
  const float center = fx::get(p, "center", 55) / 100.0f;
  const float width  = std::max(0.0f, fx::get(p, "width", 20) / 100.0f);
  const float angle  = fx::get(p, "angle", 0) * PI / 180.0f;
  const float blur_r = std::clamp(fx::get(p, "blur", 16), 0.0f, 200.0f);
  return process(f, 0, 0, [&](Mat& m) {
    Mat amount(m.size(), CV_32F);
    const float c = std::cos(angle), s = std::sin(angle), h = (float)m.rows;
#pragma omp parallel for schedule(static)
    for(int y = 0; y < m.rows; y++) {
      float* a = amount.ptr<float>(y);
      for(int x = 0; x < m.cols; x++) {
        const float d = std::abs(-(x - m.cols / 2.0f) * s + (y - h * center) * c) / h;
        a[x]          = smooth01((d - width / 2) / 0.3f);
      }
    }
    m = variable_blur(m, amount, blur_r);
  });
}

bool proc_map_blur(void*, FilterInData* f, const Prop& p) {
  const float r     = std::clamp(fx::get(p, "max_radius", 30), 0.0f, 300.0f);
  const int type    = fx::get_choice(p, "map_type", 3); // 明るい所|暗い所|直線グラデ|円形
  const float angle = fx::get(p, "angle", 0) * PI / 180.0f;
  return process(f, 0, 0, [&](Mat& m) {
    Mat amount(m.size(), CV_32F);
    const float c = std::cos(angle), s = std::sin(angle);
    const float half = std::max(1.0f, (std::abs(c) * m.cols + std::abs(s) * m.rows) / 2);
#pragma omp parallel for schedule(static)
    for(int y = 0; y < m.rows; y++) {
      float* a       = amount.ptr<float>(y);
      const auto* px = m.ptr<cv::Vec4f>(y);
      const float cy = y - m.rows / 2.0f;
      for(int x = 0; x < m.cols; x++) {
        const float cx = x - m.cols / 2.0f;
        const float l  = luma(px[x][0], px[x][1], px[x][2]) / 255.0f;
        if(type == 0)
          a[x] = l;
        else if(type == 1)
          a[x] = 1 - l;
        else if(type == 2)
          a[x] = (cx * c + cy * s) / half * 0.5f + 0.5f;
        else
          a[x] = smooth01(std::hypot(cx / (m.cols / 2.0f), cy / (m.rows / 2.0f)));
      }
    }
    if(type < 2) amount = gauss(amount, 4, 4);
    m = variable_blur(m, amount, r);
  });
}

} // namespace

void register_bokeh(mu::ABIContext* abi) {
  fx::add(abi, 0x21100, "レンズぼかし", "絞り形状の玉ボケが出るぼかし", {fx::num("radius", "半径", 18, 0, 200), fx::num("blades", "絞り羽根(2以下は円)", 6, 0, 12, 0.1f), fx::num("rotation", "絞りの回転", 0, -360, 360), fx::num("highlight_boost", "ハイライト強調", 100, 0, 500)}, &proc_lens);
  fx::add(abi, 0x21101, "玉ボケ強調", "明部を大きな円や多角形のボケにする", {fx::num("threshold", "しきい値", 75, 0, 100), fx::num("size", "大きさ", 36, 1, 200), fx::choice("shape", "形", 0, "円|三角|四角|五角|六角|八角"), fx::num("amount", "強さ", 100, 0, 500)}, &proc_bokeh_dots);
  fx::add(abi, 0x21102, "チルトシフト", "帯状の焦点域以外をぼかしミニチュア風にする", {fx::num("center", "焦点の位置(%)", 55, -50, 150), fx::num("width", "焦点の幅(%)", 20, 0, 200), fx::num("angle", "角度", 0, -360, 360), fx::num("blur", "ぼかし量", 16, 0, 200)}, &proc_tilt_shift);
  fx::add(abi, 0x21103, "球面収差ボケ", "縁や芯が強調されるレンズボケ", {fx::num("radius", "半径", 20, 0, 200), fx::num("aberration", "収差(+縁/-芯)", 90, -100, 100)}, &proc_spherical);
  fx::add(abi, 0x21104, "マップぼかし", "明るさやグラデーションに応じてぼかし量を変える", {fx::num("max_radius", "最大ぼかし", 30, 0, 300), fx::choice("map_type", "マップ", 3, "明るい所|暗い所|直線グラデ|円形"), fx::num("angle", "グラデの角度", 0, -360, 360)}, &proc_map_blur);
}

} // namespace blur
