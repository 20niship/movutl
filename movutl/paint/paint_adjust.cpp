#include <algorithm>
#include <cmath>
#include <cstring>
#include <movutl/paint/paint_adjust.hpp>
#include <movutl/raster/blend.hpp>
#include <nlohmann/json.hpp>

namespace mu {
namespace {

constexpr const char* kNames[kAdjustTypes] = {"明るさ・コントラスト", "レベル補正", "トーンカーブ", "色相・彩度", "カラーバランス", "階調の反転", "2階調化", "グラデーションマップ"};
constexpr const char* kKeys[kAdjustTypes]  = {"brightness_contrast", "levels", "curves", "hue_saturation", "color_balance", "invert", "threshold", "gradient_map"};

float clamp01(float v) { return std::clamp(v, 0.0f, 1.0f); }
uint8_t byte(float v) { return (uint8_t)std::clamp(v + 0.5f, 0.0f, 255.0f); }
int luma(const uint8_t* c) { return (c[0] * 77 + c[1] * 150 + c[2] * 29) >> 8; } // 重みの和は256

// 入力0〜255 → 出力0〜1のトーンカーブ。x1,x2が0〜1ならx(t)は単調なので、tを刻んで折れ線にする
void bezier_lut(const float* p, float (&out)[256]) {
  constexpr int kSteps = 512;
  const float x1 = clamp01(p[0]), y1 = p[1], x2 = clamp01(p[2]), y2 = p[3];
  float px = 0, py = 0;
  int i = 0;
  for(int s = 1; s <= kSteps; s++) {
    const float t = (float)s / kSteps, u = 1 - t;
    const float a = 3 * u * u * t, b = 3 * u * t * t, c = t * t * t;
    const float x = a * x1 + b * x2 + c, y = a * y1 + b * y2 + c;
    for(; i < 256 && i / 255.0f <= x; i++) out[i] = clamp01(x > px ? py + (y - py) * (i / 255.0f - px) / (x - px) : y);
    px = x;
    py = y;
  }
  for(; i < 256; i++) out[i] = clamp01(py); // 丸め誤差で最後に届かない分
}

float levels(const float* p, float in) { // inとoutは0〜255
  const float black = p[0], white = std::max(p[2], black + 1.0f), gamma = std::clamp(p[1], 0.01f, 9.99f);
  const float t = std::pow(clamp01((in - black) / (white - black)), 1.0f / gamma);
  return p[3] + t * (p[4] - p[3]);
}

// チャンネルごと(2階調化とグラデーションマップは輝度ごと)の変換表
struct Lut {
  uint8_t t[3][256];
};

void build(const Adjustment& a, Lut& out) {
  const auto& v = a.v;
  float curve[4][256];
  if(a.type == AdjustType::Curves)
    for(int c = 0; c < 4; c++) bezier_lut(&v[c * 4], curve[c]);
  for(int c = 0; c < 3; c++) {
    for(int i = 0; i < 256; i++) {
      float x = (float)i;
      switch(a.type) {
        case AdjustType::BrightnessContrast: {
          // コントラストは128を中心に傾きを変える(+100でほぼ2値、-100で灰色一色)
          const float k = std::clamp(v[1], -100.0f, 100.0f) / 100.0f;
          const float f = k < 0 ? 1 + k : 1 / (1 - std::min(k, 0.99f));
          x             = (x + v[0] - 127.5f) * f + 127.5f;
          break;
        }
        // 個別チャンネル → RGB全体の順にかける
        case AdjustType::Levels: x = levels(&v[0], std::clamp(levels(&v[(c + 1) * 5], x), 0.0f, 255.0f)); break;
        case AdjustType::Curves: x = curve[0][byte(curve[c + 1][i] * 255.0f)] * 255.0f; break;
        case AdjustType::ColorBalance: {
          // GIMPの階調の重み。輝度の代わりにそのチャンネルの値で決める
          const float u    = i / 255.0f;
          const float w[3] = {
            clamp01((u - 0.333f) / -0.25f + 0.5f),
            clamp01((u - 0.333f) / 0.25f + 0.5f) * clamp01((u + 0.333f - 1) / -0.25f + 0.5f),
            clamp01((u + 0.333f - 1) / 0.25f + 0.5f),
          };
          for(int r = 0; r < 3; r++) x += v[r * 3 + c] * w[r] * 0.7f;
          break;
        }
        case AdjustType::Invert: x = 255.0f - x; break;
        case AdjustType::Threshold: x = i >= (int)std::lround(v[0]) ? 255.0f : 0.0f; break;
        case AdjustType::GradientMap: {
          const float t = v[6] != 0 ? 1 - i / 255.0f : i / 255.0f;
          x             = v[c] + (v[3 + c] - v[c]) * t;
          break;
        }
        case AdjustType::HueSaturation: break; // 表では表せない
      }
      out.t[c][i] = byte(x);
    }
  }
}

// タイルごとに作り直すと重いので、直近の数種類をスレッドごとに覚える
const Lut& lut_of(const Adjustment& a) {
  struct Entry {
    Adjustment key;
    Lut lut;
    bool used = false;
  };
  constexpr int kEntries = 8;
  static thread_local Entry cache[kEntries];
  static thread_local int next = 0;
  for(const Entry& e : cache)
    if(e.used && e.key == a) return e.lut;
  Entry& e = cache[next];
  next     = (next + 1) % kEntries;
  e.key    = a;
  e.used   = true;
  build(a, e.lut);
  return e.lut;
}

void hue_saturation(const uint8_t* c, float hue, float sat, float light, uint8_t* res) { // hueは1周を6、sat/lightは-1〜1
  const float r = c[0] / 255.0f, g = c[1] / 255.0f, b = c[2] / 255.0f;
  const float hi = std::max({r, g, b}), lo = std::min({r, g, b}), d = hi - lo, l = (hi + lo) * 0.5f;
  float out[3] = {r, g, b};
  if(d > 0) {
    float s       = d / (1 - std::abs(2 * l - 1));
    float h       = hi == r ? (g - b) / d : hi == g ? (b - r) / d + 2 : (r - g) / d + 4;
    h             = h + hue;
    h             = h - 6 * std::floor(h / 6);
    s             = clamp01(sat < 0 ? s * (1 + sat) : s / std::max(1 - sat, 0.001f));
    const float k = (1 - std::abs(2 * l - 1)) * s; // 彩度から最大と最小の差へ戻す
    const float x = k * (1 - std::abs(std::fmod(h, 2.0f) - 1)), m = l - k * 0.5f;
    const int i         = std::min((int)h, 5);
    const float t[6][3] = {{k, x, 0}, {x, k, 0}, {0, k, x}, {0, x, k}, {x, 0, k}, {k, 0, x}};
    for(int j = 0; j < 3; j++) out[j] = t[i][j] + m;
  }
  for(int j = 0; j < 3; j++) res[j] = byte((light > 0 ? out[j] + (1 - out[j]) * light : out[j] * (1 + light)) * 255.0f);
}

// dstの各画素をf(in, out)で補正して、合成モードと不透明度で元の色に重ねる。
// 最適化なしのビルドでも重くならないように、画素はVec4bのoperator[]を通さずバイト列で扱う
template <class F> void apply(Vec4b* dst, int w, int h, BlendType blend, float opacity, const Vec4b* mask, int stride, F f) {
  static_assert(sizeof(Vec4b) == 4);
  const int base = alpha_to_256(opacity);
  with_blend(blend, [&](auto B) {
    uint8_t* d       = reinterpret_cast<uint8_t*>(dst);
    const uint8_t* m = reinterpret_cast<const uint8_t*>(mask);
    uint8_t s[3];
    for(int y = 0; y < h; y++)
      for(int x = 0; x < w; x++, d += 4) {
        if(!d[3]) continue;
        const int a = m ? (base * div255((255 - m[(y * stride + x) * 4 + 3]) * 256)) >> 8 : base;
        if(a <= 0) continue;
        f(d, s);
        if constexpr(decltype(B)::value == Blend_Alpha) {
          if(a >= 256) {
            d[0] = s[0], d[1] = s[1], d[2] = s[2];
            continue;
          }
        }
        for(int c = 0; c < 3; c++) {
          const int bl = blend_channel<decltype(B)::value>(d[c], s[c]);
          d[c]         = (uint8_t)(d[c] + (((bl - d[c]) * a + 128) >> 8));
        }
      }
  });
}

// aの種類に応じた1画素の変換 f(入力RGB, 出力RGB) をfnへ渡す(分岐は画素ループの外で1回だけ)
template <class Fn> void with_kernel(const Adjustment& a, Fn&& fn) {
  if(a.type == AdjustType::HueSaturation) {
    const float hue = a.v[0] / 60.0f, sat = std::clamp(a.v[1] / 100.0f, -1.0f, 1.0f), light = std::clamp(a.v[2] / 100.0f, -1.0f, 1.0f);
    // 同じ色が続く塗り面は計算を使い回す
    uint32_t key = ~0u;
    uint8_t last[3];
    fn([=](const uint8_t* c, uint8_t* out) mutable {
      const uint32_t k = c[0] | c[1] << 8 | c[2] << 16;
      if(k != key) {
        key = k;
        hue_saturation(c, hue, sat, light, last);
      }
      out[0] = last[0], out[1] = last[1], out[2] = last[2];
    });
    return;
  }
  const Lut& l      = lut_of(a);
  const uint8_t* t0 = l.t[0];
  const uint8_t* t1 = l.t[1];
  const uint8_t* t2 = l.t[2];
  if(a.type == AdjustType::Threshold || a.type == AdjustType::GradientMap) {
    fn([=](const uint8_t* c, uint8_t* out) {
      const int y = luma(c);
      out[0] = t0[y], out[1] = t1[y], out[2] = t2[y];
    });
  } else if(a.type == AdjustType::ColorBalance && a.v[9] != 0) { // 輝度を保持
    fn([=](const uint8_t* c, uint8_t* out) {
      out[0] = t0[c[0]], out[1] = t1[c[1]], out[2] = t2[c[2]];
      const int d = luma(c) - luma(out);
      for(int k = 0; k < 3; k++) {
        const int v = out[k] + d;
        out[k]      = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
      }
    });
  } else {
    fn([=](const uint8_t* c, uint8_t* out) { out[0] = t0[c[0]], out[1] = t1[c[1]], out[2] = t2[c[2]]; });
  }
}

} // namespace

Adjustment Adjustment::make(AdjustType type) {
  Adjustment a;
  a.type = type;
  if(type == AdjustType::Levels) {
    for(int c = 0; c < 4; c++) {
      a.v[c * 5 + 1] = 1.0f;
      a.v[c * 5 + 2] = a.v[c * 5 + 4] = 255.0f;
    }
  } else if(type == AdjustType::Curves) {
    for(int c = 0; c < 4; c++) {
      a.v[c * 4] = a.v[c * 4 + 1] = 1.0f / 3;
      a.v[c * 4 + 2] = a.v[c * 4 + 3] = 2.0f / 3;
    }
  } else if(type == AdjustType::ColorBalance) {
    a.v[9] = 1.0f;
  } else if(type == AdjustType::Threshold) {
    a.v[0] = 128.0f;
  } else if(type == AdjustType::GradientMap) {
    a.v[3] = a.v[4] = a.v[5] = 255.0f;
  }
  return a;
}

const char* adjust_name(AdjustType t) { return kNames[(int)t]; }
const char* adjust_type_key(AdjustType t) { return kKeys[(int)t]; }

void adjust_area(Vec4b* dst, int w, int h, const Adjustment& a, BlendType blend, float opacity, const Vec4b* mask, int mask_stride) {
  with_kernel(a, [&](auto f) { apply(dst, w, h, blend, opacity, mask, mask_stride, f); });
}

Vec4b adjust_color(const Adjustment& a, const Vec4b& c) {
  Vec4b out = c;
  with_kernel(a, [&](auto f) { f(&c[0], &out[0]); });
  return out;
}

nlohmann::json adjust_to_json(const Adjustment& a) { return {{"type", adjust_type_key(a.type)}, {"v", a.v}}; }

bool adjust_from_json(const nlohmann::json& j, Adjustment& out) {
  if(!j.is_object() || !j.contains("type") || !j["type"].is_string()) return false;
  const std::string key = j["type"].get<std::string>();
  for(int i = 0; i < kAdjustTypes; i++) {
    if(key != kKeys[i]) continue;
    out = Adjustment::make((AdjustType)i);
    if(!j.contains("v")) return true;
    const auto& v = j["v"];
    if(!v.is_array() || v.size() > out.v.size()) return false;
    for(size_t k = 0; k < v.size(); k++) {
      if(!v[k].is_number()) return false;
      const float f = v[k].get<float>();
      if(!std::isfinite(f)) return false;
      out.v[k] = std::clamp(f, -1000.0f, 1000.0f); // 表の添字や整数への変換で壊れない範囲に収める
    }
    return true;
  }
  return false;
}

} // namespace mu
