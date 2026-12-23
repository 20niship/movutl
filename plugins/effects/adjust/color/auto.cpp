// 画像の分布から自動で決める補正
#include "color_util.hpp"

namespace {
using namespace color;

// ヒストグラムの下/上からclip(割合)を捨てた範囲
void clip_range(const std::array<int, 256>& h, float clip, int& lo, int& hi) {
  long total = 0;
  for(int v : h) total += v;
  const long cut = (long)(total * clip);
  long acc       = 0;
  for(lo = 0; lo < 255 && (acc += h[lo]) <= cut; lo++) {
  }
  acc = 0;
  for(hi = 255; hi > 0 && (acc += h[hi]) <= cut; hi--) {
  }
}

bool proc_auto_levels(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float clip     = fx::get(p, "clip", 2) / 100.0f;
  const float strength = fx::get(p, "strength", 100) / 100.0f;
  const bool each      = fx::get_check(p, "per_channel", true);
  const auto h         = histogram(f->img);
  int lo[3], hi[3];
  for(int c = 0; c < 3; c++) clip_range(h[each ? c : 3], clip, lo[c], hi[c]);
  apply_lut(f->img, make_lut([&](float v, int c) {
              if(hi[c] <= lo[c]) return v; // 単色は変えない
              return blend(v, clamp01((v * 255.0f - lo[c]) / (hi[c] - lo[c])), strength);
            }));
  return true;
}

// 累積分布による平坦化の表
std::array<float, 256> equalize_table(const std::array<int, 256>& h) {
  std::array<float, 256> t;
  long total = 0, acc = 0, first = 0;
  for(int v : h) total += v;
  for(int i = 0; i < 256; i++) {
    acc += h[i];
    if(first == 0) first = acc;
    t[i] = total > first ? std::max(0.0f, (float)(acc - first) / (float)(total - first)) : i / 255.0f;
  }
  return t;
}

bool proc_equalize(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float amount = fx::get(p, "amount", 100) / 100.0f;
  const int mode     = fx::get_choice(p, "mode", 0);
  const auto h       = histogram(f->img);
  if(mode == 1) {
    const std::array<float, 256> t[3] = {equalize_table(h[0]), equalize_table(h[1]), equalize_table(h[2])};
    apply_lut(f->img, make_lut([&](float v, int c) { return blend(v, t[c][to_u8(v)], amount); }));
  } else {
    const auto t = equalize_table(h[3]);
    // 輝度の差だけを足して色味を保つ
    map_rgb(f->img, [&](Rgb c, int, int) {
      const float l = luma(c), d = (t[to_u8(l)] - l) * amount;
      return Rgb{c.r + d, c.g + d, c.b + d};
    });
  }
  return true;
}

} // namespace

void register_auto(mu::ABIContext* abi) {
  fx::add(abi, 0x20050, "自動レベル補正", "画像の分布から黒点と白点を自動決定", {fx::num("clip", "切り捨て(%)", 2, 0, 40, 0.1f), fx::num("strength", "適用量(%)", 100, 0, 100), fx::check("per_channel", "色ごとに補正(色かぶりも除く)", true)}, &proc_auto_levels);
  fx::add(abi, 0x20051, "ヒストグラム平坦化", "明度分布を均して階調を広げる", {fx::num("amount", "適用量(%)", 100, 0, 100), fx::choice("mode", "方式", 0, "輝度|RGB個別")}, &proc_equalize);
}
