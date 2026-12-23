// 確認用の表示
#include "color_util.hpp"

namespace {
using namespace color;

// 色覚特性のシミュレーション行列(Machado, Oliveira, Fernandes 2009 の重症度1.0の値。リニアRGBに適用する)
constexpr float kCvd[3][9] = {
  {0.152286f, 1.052583f, -0.204868f, 0.114503f, 0.786281f, 0.099216f, -0.003882f, -0.048116f, 1.051998f}, // 1型(P)
  {0.367322f, 0.860646f, -0.227968f, 0.280085f, 0.672501f, 0.047413f, -0.011820f, 0.042940f, 0.968881f},  // 2型(D)
  {1.255528f, -0.076749f, -0.178779f, -0.078411f, 0.930809f, 0.147602f, 0.004733f, 0.691367f, 0.303900f}, // 3型(T)
};

bool proc_colorblind(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int type       = std::clamp(fx::get_choice(p, "type", 1), 0, 3);
  const float severity = fx::get(p, "severity", 100) / 100.0f;
  std::array<float, 256> lin;
  for(int i = 0; i < 256; i++) lin[i] = srgb_to_linear(i / 255.0f);
  std::vector<float> enc(4097);
  for(int i = 0; i <= 4096; i++) enc[i] = linear_to_srgb((i / 4096.0f) * (i / 4096.0f));
  map_rgb(f->img, [&](Rgb c, int, int) {
    const Rgb v{lin[to_u8(c.r)], lin[to_u8(c.g)], lin[to_u8(c.b)]};
    Rgb o;
    if(type == 3) { // 全色盲(輝度のみ)
      const float l = 0.2126f * v.r + 0.7152f * v.g + 0.0722f * v.b;
      o             = {l, l, l};
    } else {
      const float* m = kCvd[type];
      for(int i = 0; i < 3; i++) o[i] = m[i * 3] * v.r + m[i * 3 + 1] * v.g + m[i * 3 + 2] * v.b;
    }
    for(int i = 0; i < 3; i++) o[i] = enc[(int)(std::sqrt(clamp01(blend(v[i], o[i], severity))) * 4096.0f)];
    return o;
  });
  return true;
}

bool proc_zebra(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float high = fx::get(p, "high", 85) / 100.0f;
  const float low  = fx::get(p, "low", 30) / 100.0f;
  const int stripe = std::max(1, (int)fx::get(p, "stripe", 12));
  const int offset = (int)(fx::get(p, "speed", 20) * fx::time_sec(f));
  const Rgb hc     = to_rgb(fx::get_color(p, "high_color", {255, 30, 30, 255}));
  const Rgb lc     = to_rgb(fx::get_color(p, "low_color", {30, 90, 255, 255}));
  map_rgb(f->img, [&](Rgb c, int x, int y) {
    const float l   = luma(c);
    const bool over = l >= high, under = l <= low;
    if(!over && !under) return c;
    const int k = ((x + (over ? y : -y) - offset) % (stripe * 2) + stripe * 2) % (stripe * 2);
    return k < stripe ? (over ? hc : lc) : c;
  });
  return true;
}

} // namespace

void register_inspect(mu::ABIContext* abi) {
  fx::add(abi, 0x20070, "色覚シミュレーション", "色覚特性ごとの見え方を再現", {fx::choice("type", "種類", 1, "1型(P)|2型(D)|3型(T)|全色盲"), fx::num("severity", "強さ(%)", 100, 0, 100)}, &proc_colorblind);
  fx::add(abi, 0x20071, "レンジ警告ゼブラ", "白飛び・黒潰れの画素を縞で示す",
          {fx::num("high", "白飛びの基準(%)", 85, 0, 100), fx::num("low", "黒潰れの基準(%)", 30, 0, 100), fx::num("stripe", "縞の幅", 12, 1, 100), fx::num("speed", "縞の速さ", 20, -200, 200), fx::color("high_color", "白飛びの色", 255, 30, 30), fx::color("low_color", "黒潰れの色", 30, 90, 255)},
          &proc_zebra);
}
