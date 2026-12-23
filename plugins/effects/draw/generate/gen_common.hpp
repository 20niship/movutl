// 生成系エフェクトの共通部品: 合成、色、ノイズ、SDF、線の描画
#pragma once
#include <fx_kit.hpp>
#include <vector>

namespace gen {

using cutil::Prop;
using fx::get;
using mu::FilterInData;

constexpr float kPi = 3.14159265358979f;

inline float clamp01(float v) { return v < 0 ? 0 : (v > 1 ? 1 : v); }
inline float fract(float v) { return v - std::floor(v); }
inline float mix(float a, float b, float t) { return a + (b - a) * t; }
inline float smooth(float e0, float e1, float x) {
  const float t = clamp01((x - e0) / (e1 - e0 == 0 ? 1e-6f : e1 - e0));
  return t * t * (3 - 2 * t);
}

struct Col {
  float r, g, b, a; // 0..255(aは0..1)
};
inline Col col(const Prop& p, const char* name, int r, int g, int b, int a = 255) {
  const auto c = fx::get_color(p, name, mu::Vec4b(r, g, b, a));
  return {(float)c[0], (float)c[1], (float)c[2], c[3] / 255.0f};
}
inline Col mix(const Col& x, const Col& y, float t) { return {mix(x.r, y.r, t), mix(x.g, y.g, t), mix(x.b, y.b, t), mix(x.a, y.a, t)}; }
inline cv::Vec4b px(const Col& c, float alpha = 1.0f) { return cv::Vec4b(cv::saturate_cast<uint8_t>(c.r), cv::saturate_cast<uint8_t>(c.g), cv::saturate_cast<uint8_t>(c.b), cv::saturate_cast<uint8_t>(c.a * alpha * 255.0f)); }
// h: 0..1
inline Col hsv(float h, float s, float v, float a = 1.0f) {
  auto f = [&](float n) {
    const float k = std::fmod(n + fract(h) * 6.0f, 6.0f);
    return 255.0f * v * (1 - s * std::max(0.0f, std::min({k, 4 - k, 1.0f})));
  };
  return {f(5), f(3), f(1), a};
}

// ---- 合成 ----
// 合成方法の選択肢と不透明度。各エフェクトのパラメータ一覧の末尾に置く
enum Blend { kNormal, kReplace, kAdd, kScreen, kMultiply, kInside, kBehind };
inline fx::Param mode_param(int def) { return fx::choice("mode", "合成方法", def, "通常|置き換え|加算|スクリーン|乗算|図形内|背面"); }
inline fx::Param opacity_param(float def = 100) { return fx::num("opacity", "不透明度", def, 0, 100); }

// layer(RGBA, straight alpha)をbaseに合成する
inline void composite(cv::Mat& base, const cv::Mat& layer, int mode, float opacity) {
  opacity = clamp01(opacity);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < base.rows; y++) {
    auto* d       = base.ptr<cv::Vec4b>(y);
    const auto* s = layer.ptr<cv::Vec4b>(y);
    for(int x = 0; x < base.cols; x++) {
      const float sa = s[x][3] / 255.0f * opacity, da = d[x][3] / 255.0f;
      if(mode == kReplace) {
        for(int i = 0; i < 3; i++) d[x][i] = s[x][i];
        d[x][3] = cv::saturate_cast<uint8_t>(sa * 255);
        continue;
      }
      if(sa <= 0) continue;
      if(mode == kInside) {
        for(int i = 0; i < 3; i++) d[x][i] = cv::saturate_cast<uint8_t>(d[x][i] + (s[x][i] - d[x][i]) * sa);
        continue;
      }
      const float oa = sa + da * (1 - sa);
      for(int i = 0; i < 3; i++) {
        const float cs = s[x][i], cd = d[x][i];
        float v;
        if(mode == kBehind)
          v = (cd * da + cs * sa * (1 - da)) / oa;
        else {
          float blended = cs;
          if(mode == kAdd)
            blended = std::min(255.0f, cs + cd);
          else if(mode == kScreen)
            blended = 255 - (255 - cs) * (255 - cd) / 255;
          else if(mode == kMultiply)
            blended = cs * cd / 255;
          const float src = cs + (blended - cs) * da;
          v               = (src * sa + cd * da * (1 - sa)) / oa;
        }
        d[x][i] = cv::saturate_cast<uint8_t>(v);
      }
      d[x][3] = cv::saturate_cast<uint8_t>(oa * 255);
    }
  }
}
inline bool finish(FilterInData* f, const cv::Mat& layer, const Prop& p, int def_mode) {
  cv::Mat m = fx::view(f->img);
  composite(m, layer, fx::get_choice(p, "mode", def_mode), get(p, "opacity", 100) / 100.0f);
  f->img->has_alpha = true;
  return true;
}

// 画素ごとに fn(x, y) -> cv::Vec4b でレイヤーを作る
template <class F> cv::Mat shade(int w, int h, F&& fn) {
  cv::Mat m(h, w, CV_8UC4);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < h; y++) {
    auto* row = m.ptr<cv::Vec4b>(y);
    for(int x = 0; x < w; x++) row[x] = fn(x, y);
  }
  return m;
}
// 重い模様は1/downの解像度で作って拡大する
template <class F> cv::Mat shade_scaled(int w, int h, int down, F&& fn) {
  if(down <= 1 || w < 64 || h < 64) return shade(w, h, fn);
  const int sw = (w + down - 1) / down, sh = (h + down - 1) / down;
  cv::Mat s = shade(sw, sh, [&](int x, int y) { return fn(x * down + (down - 1) / 2, y * down + (down - 1) / 2); });
  cv::Mat out;
  cv::resize(s, out, {sw * down, sh * down}, 0, 0, cv::INTER_LINEAR);
  return out(cv::Rect(0, 0, w, h)).clone();
}

// ---- ノイズ(0..1) ----
inline float hash3(int x, int y, int z, int seed = 0) { return fx::hash01(x, y, z * 7919 + seed * 104729); }
inline float vnoise(float x, float y, float z, int seed = 0) {
  const float fx0 = std::floor(x), fy0 = std::floor(y), fz0 = std::floor(z);
  const int ix = (int)fx0, iy = (int)fy0, iz = (int)fz0;
  float tx = x - fx0, ty = y - fy0, tz = z - fz0;
  tx = tx * tx * (3 - 2 * tx), ty = ty * ty * (3 - 2 * ty), tz = tz * tz * (3 - 2 * tz);
  auto plane = [&](int k) { return mix(mix(hash3(ix, iy, k, seed), hash3(ix + 1, iy, k, seed), tx), mix(hash3(ix, iy + 1, k, seed), hash3(ix + 1, iy + 1, k, seed), tx), ty); };
  return mix(plane(iz), plane(iz + 1), tz);
}
// turbulent=trueは中心からの絶対値を重ねる(乱流)
inline float fbm(float x, float y, float z, int octaves, float gain = 0.5f, int seed = 0, bool turbulent = false) {
  float sum = 0, amp = 1, norm = 0;
  for(int i = 0; i < octaves; i++) {
    float n = vnoise(x, y, z, seed + i);
    if(turbulent) n = std::fabs(n * 2 - 1);
    sum += n * amp, norm += amp, amp *= gain;
    x = x * 2 + 17.3f, y = y * 2 + 5.1f, z *= 1.3f;
  }
  return norm > 0 ? sum / norm : 0;
}

// ---- 図形(SDF: 内側が負) ----
inline float sd_round_box(float x, float y, float hw, float hh, float r) {
  r              = std::max(0.0f, std::min(r, std::min(hw, hh)));
  const float qx = std::fabs(x) - hw + r, qy = std::fabs(y) - hh + r;
  return std::hypot(std::max(qx, 0.0f), std::max(qy, 0.0f)) + std::min(std::max(qx, qy), 0.0f) - r;
}
inline float cover(float sd, float soft = 0) { return clamp01(0.5f - sd / std::max(1.0f, soft)); }
// 塗りと線を1画素分合成する(sd<0が内側)
inline cv::Vec4b fill_line(float sd, const Col& fill, const Col& line, float width, float soft = 0) {
  const float fa = cover(sd, soft) * fill.a;
  const float la = width > 0 ? cover(std::fabs(sd) - width * 0.5f, soft) * line.a : 0;
  const float a  = la + fa * (1 - la);
  if(a <= 0) return cv::Vec4b(0, 0, 0, 0);
  auto c = [&](float f, float l) { return cv::saturate_cast<uint8_t>((l * la + f * fa * (1 - la)) / a); };
  return cv::Vec4b(c(fill.r, line.r), c(fill.g, line.g), c(fill.b, line.b), cv::saturate_cast<uint8_t>(a * 255));
}

// ---- 線の描画(マスクに描いてから色を付ける) ----
inline cv::Point fixed_pt(float x, float y) { return cv::Point(cvRound(x * 16), cvRound(y * 16)); }
inline void line_aa(cv::Mat& mask, cv::Point2f a, cv::Point2f b, float width, int value = 255) { cv::line(mask, fixed_pt(a.x, a.y), fixed_pt(b.x, b.y), cv::Scalar(value), std::max(1, std::min(255, cvRound(width))), cv::LINE_AA, 4); }
// マスク(8bit)を色付きレイヤーにする。glow>0なら周りに glow_color の光を足す
inline cv::Mat colorize(const cv::Mat& mask, const Col& c, float glow = 0, const Col& glow_color = Col{0, 0, 0, 0}) {
  cv::Mat halo;
  if(glow >= 1) {
    const int d = std::max(1, std::min({4, mask.cols, mask.rows}));
    cv::Mat small;
    cv::resize(mask, small, {std::max(1, mask.cols / d), std::max(1, mask.rows / d)}, 0, 0, cv::INTER_AREA);
    cv::GaussianBlur(small, small, {0, 0}, std::max(0.5f, glow / d));
    cv::resize(small, halo, mask.size(), 0, 0, cv::INTER_LINEAR);
  }
  return shade(mask.cols, mask.rows, [&](int x, int y) {
    const float la = mask.at<uint8_t>(y, x) / 255.0f * c.a;
    const float ga = halo.empty() ? 0 : clamp01(halo.at<uint8_t>(y, x) / 255.0f * 3.0f) * glow_color.a;
    const float a  = la + ga * (1 - la);
    if(a <= 0) return cv::Vec4b(0, 0, 0, 0);
    auto v = [&](float l, float g) { return cv::saturate_cast<uint8_t>((l * la + g * ga * (1 - la)) / a); };
    return cv::Vec4b(v(c.r, glow_color.r), v(c.g, glow_color.g), v(c.b, glow_color.b), cv::saturate_cast<uint8_t>(a * 255));
  });
}
inline cv::Mat alpha_of(const cv::Mat& m) {
  cv::Mat a;
  cv::extractChannel(m, a, 3);
  return a;
}

// ---- 各ファイルの登録関数 ----
void reg_noise(mu::ABIContext* abi);
void reg_pattern(mu::ABIContext* abi);
void reg_shapes(mu::ABIContext* abi);
void reg_lines(mu::ABIContext* abi);
void reg_light(mu::ABIContext* abi);
void reg_info(mu::ABIContext* abi);
void reg_sim(mu::ABIContext* abi);
void reg_layout(mu::ABIContext* abi);

} // namespace gen
