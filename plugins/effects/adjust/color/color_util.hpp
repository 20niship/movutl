// 色調整エフェクトの共通処理。画素はRGBA順で、色は0..1の浮動小数で扱う。アルファは変更しない
#pragma once
#include <array>
#include <fx_kit.hpp>
#include <initializer_list>
#include <vector>

namespace color {

struct Rgb {
  float r = 0, g = 0, b = 0;
  float& operator[](int i) { return i == 0 ? r : i == 1 ? g : b; }
  float operator[](int i) const { return i == 0 ? r : i == 1 ? g : b; }
};

inline float clamp01(float v) { return v > 0.0f ? (v < 1.0f ? v : 1.0f) : 0.0f; }
inline float blend(float a, float b, float t) { return a + (b - a) * t; }
inline Rgb blend(const Rgb& a, const Rgb& b, float t) { return {blend(a.r, b.r, t), blend(a.g, b.g, t), blend(a.b, b.b, t)}; }
inline float smooth(float e0, float e1, float x) {
  const float t = clamp01((x - e0) / std::max(e1 - e0, 1e-5f));
  return t * t * (3.0f - 2.0f * t);
}
inline float luma(const Rgb& c) { return 0.299f * c.r + 0.587f * c.g + 0.114f * c.b; }
inline Rgb to_rgb(const fx::Vec4b& c) { return {c[0] / 255.0f, c[1] / 255.0f, c[2] / 255.0f}; }
inline uint8_t to_u8(float v) { return (uint8_t)(clamp01(v) * 255.0f + 0.5f); }

inline float srgb_to_linear(float v) { return v <= 0.04045f ? v / 12.92f : std::pow((v + 0.055f) / 1.055f, 2.4f); }
inline float linear_to_srgb(float v) { return v <= 0.0031308f ? v * 12.92f : 1.055f * std::pow(v, 1.0f / 2.4f) - 0.055f; }

// h,s,vは全て0..1
inline void rgb_to_hsv(const Rgb& c, float& h, float& s, float& v) {
  const float mx = std::max({c.r, c.g, c.b}), mn = std::min({c.r, c.g, c.b}), d = mx - mn;
  v = mx;
  s = mx > 0 ? d / mx : 0;
  h = 0;
  if(d <= 0) return;
  if(mx == c.r)
    h = (c.g - c.b) / d;
  else if(mx == c.g)
    h = 2 + (c.b - c.r) / d;
  else
    h = 4 + (c.r - c.g) / d;
  h /= 6.0f;
  if(h < 0) h += 1;
}

inline Rgb hsv_to_rgb(float h, float s, float v) {
  h       = (h - std::floor(h)) * 6.0f;
  auto ch = [&](float n) {
    float k = n + h;
    if(k >= 6) k -= 6;
    return v - v * s * std::max(0.0f, std::min({k, 4.0f - k, 1.0f}));
  };
  return {ch(5), ch(3), ch(1)};
}

// 色相(0..1)同士の距離(0..0.5)
inline float hue_dist(float a, float b) {
  const float d = std::fabs(a - b);
  return d > 0.5f ? 1.0f - d : d;
}

// 全画素に f(Rgb, x, y) -> Rgb を適用する
template <typename F> void map_rgb(fx::Image* img, F f) {
  cv::Mat m = fx::view(img);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* row = m.ptr<cv::Vec4b>(y);
    for(int x = 0; x < m.cols; x++) {
      auto& px      = row[x];
      const Rgb out = f(Rgb{px[0] / 255.0f, px[1] / 255.0f, px[2] / 255.0f}, x, y);
      px[0]         = to_u8(out.r);
      px[1]         = to_u8(out.g);
      px[2]         = to_u8(out.b);
    }
  }
}

using Lut = std::array<std::array<uint8_t, 256>, 3>;

// f(入力0..1, チャンネル) -> 出力0..1 の表を作る
template <typename F> Lut make_lut(F f) {
  Lut lut;
  for(int c = 0; c < 3; c++)
    for(int i = 0; i < 256; i++) lut[c][i] = to_u8(f(i / 255.0f, c));
  return lut;
}

inline void apply_lut(fx::Image* img, const Lut& lut) {
  cv::Mat m = fx::view(img);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* row = m.ptr<cv::Vec4b>(y);
    for(int x = 0; x < m.cols; x++)
      for(int c = 0; c < 3; c++) row[x][c] = lut[c][row[x][c]];
  }
}

// 多色グラデーション。位置は0..1で昇順
struct Stop {
  float pos;
  Rgb col;
};
using Ramp = std::array<Rgb, 256>;

inline Ramp make_ramp(const std::vector<Stop>& stops) {
  Ramp ramp;
  for(int i = 0; i < 256; i++) {
    const float t = i / 255.0f;
    size_t k      = 0;
    while(k + 1 < stops.size() && stops[k + 1].pos < t) k++;
    const Stop &a = stops[k], &b = stops[std::min(k + 1, stops.size() - 1)];
    ramp[i] = blend(a.col, b.col, clamp01((t - a.pos) / std::max(b.pos - a.pos, 1e-5f)));
  }
  return ramp;
}

// 等間隔の色並びから作る
inline Ramp make_ramp(std::initializer_list<Rgb> cols) {
  std::vector<Stop> s;
  for(const auto& c : cols) s.push_back({(float)s.size() / (float)(cols.size() - 1), c});
  return make_ramp(s);
}

inline const Rgb& sample(const Ramp& ramp, float t) { return ramp[to_u8(t)]; }

// 不透明な画素(アルファ>0)のチャンネル別と輝度のヒストグラム。[0..2]=RGB, [3]=輝度
inline std::array<std::array<int, 256>, 4> histogram(fx::Image* img) {
  std::array<std::array<int, 256>, 4> h{};
  cv::Mat m = fx::view(img);
  for(int y = 0; y < m.rows; y++) {
    const auto* row = m.ptr<cv::Vec4b>(y);
    for(int x = 0; x < m.cols; x++) {
      const auto& px = row[x];
      if(px[3] == 0) continue;
      for(int c = 0; c < 3; c++) h[c][px[c]]++;
      h[3][(px[0] * 77 + px[1] * 150 + px[2] * 29) >> 8]++;
    }
  }
  return h;
}

} // namespace color

// 各ファイルのフィルタ登録(guidはファイルごとに0x10ずつ区切る)
void register_tone(mu::ABIContext* abi);
void register_balance(mu::ABIContext* abi);
void register_channel(mu::ABIContext* abi);
void register_hue(mu::ABIContext* abi);
void register_mapping(mu::ABIContext* abi);
void register_auto(mu::ABIContext* abi);
void register_look(mu::ABIContext* abi);
void register_inspect(mu::ABIContext* abi);
