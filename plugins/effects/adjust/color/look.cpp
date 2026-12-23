// 現像風・見え方などの定番ルック
#include "color_util.hpp"

namespace {
using namespace color;

float overlay(float base, float over) { return base < 0.5f ? 2 * base * over : 1 - 2 * (1 - base) * (1 - over); }

bool proc_bleach(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float amount = fx::get(p, "amount", 100) / 100.0f;
  map_rgb(f->img, [&](Rgb c, int, int) {
    const float l = luma(c);
    Rgb o;
    for(int i = 0; i < 3; i++) o[i] = overlay(c[i], l);
    return blend(c, o, amount);
  });
  return true;
}

bool proc_cross(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float amount = fx::get(p, "amount", 100) / 100.0f;
  // 赤はS字で強く、緑は弱いS字、青は逆に寝かせて暗部を青く明部を黄色くする
  apply_lut(f->img, make_lut([&](float v, int c) {
              const float s = smooth(0, 1, v);
              const float o = c == 0 ? blend(v, smooth(0, 1, s), 0.8f) : c == 1 ? blend(v, s, 0.7f) : v * 0.6f + 0.18f;
              return blend(v, o, amount);
            }));
  return true;
}

bool proc_solarize(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float th   = fx::get(p, "threshold", 55) / 100.0f;
  const float soft = fx::get(p, "softness", 5) / 100.0f;
  apply_lut(f->img, make_lut([&](float v, int) { return blend(v, 1.0f - v, soft > 0 ? smooth(th - soft, th + soft, v) : (v > th ? 1.0f : 0.0f)); }));
  return true;
}

bool proc_night_vision(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float gain     = fx::get(p, "gain", 110) / 100.0f;
  const float noise    = fx::get(p, "noise", 25) / 100.0f;
  const float vignette = fx::get(p, "vignette", 80) / 100.0f;
  const Rgb tint       = to_rgb(fx::get_color(p, "tint", {90, 255, 110, 255}));
  const int frame      = f->frame;
  const int w = (int)f->img->width, h = (int)f->img->height;
  const float cx = w * 0.5f, cy = h * 0.5f, inv = 1.0f / (cx * cx + cy * cy);
  map_rgb(f->img, [&](Rgb c, int x, int y) {
    const float r2 = ((x - cx) * (x - cx) + (y - cy) * (y - cy)) * inv;
    float l        = std::pow(clamp01(luma(c)), 0.8f) * gain;
    l += (fx::hash01(x / 2, y / 2, frame) - 0.5f) * noise;
    if(y % 3 == 0) l *= 0.85f;
    l               = clamp01(l * (1.0f - vignette * smooth(0.2f, 1.0f, r2)));
    const float hot = smooth(0.75f, 1.0f, l);
    return Rgb{blend(tint.r * l, l, hot), blend(tint.g * l, l, hot), blend(tint.b * l, l, hot)};
  });
  return true;
}

bool proc_scotopic(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float amount = fx::get(p, "amount", 90) / 100.0f;
  const float dim    = fx::get(p, "dim", 35) / 100.0f;
  map_rgb(f->img, [&](Rgb c, int, int) {
    // 桿体は赤に鈍く青緑に敏感
    const float rod = 0.05f * c.r + 0.65f * c.g + 0.30f * c.b;
    const float w   = amount * (1.0f - 0.5f * smooth(0.5f, 1.0f, luma(c))); // 明るい所は色が残る
    Rgb o           = blend(c, Rgb{rod * 0.72f, rod * 0.85f, rod * 1.2f}, w);
    for(int i = 0; i < 3; i++) o[i] *= 1.0f - dim;
    return o;
  });
  return true;
}

} // namespace

void register_look(mu::ABIContext* abi) {
  fx::add(abi, 0x20060, "銀残し", "彩度を落としコントラストを上げる現像風", {fx::num("amount", "適用量(%)", 100, 0, 100)}, &proc_bleach);
  fx::add(abi, 0x20061, "クロスプロセス", "現像違いのような色の転び", {fx::num("amount", "適用量(%)", 100, 0, 150)}, &proc_cross);
  fx::add(abi, 0x20062, "ソラリゼーション", "一定以上の明るさを反転", {fx::num("threshold", "しきい値(%)", 55, 0, 100), fx::num("softness", "境界のぼけ(%)", 5, 0, 100)}, &proc_solarize);
  fx::add(abi, 0x20063, "暗視スコープ風", "緑の増感と粒状ノイズの暗視表現", {fx::num("gain", "増感(%)", 110, 0, 500), fx::num("noise", "ノイズ(%)", 25, 0, 100), fx::num("vignette", "周辺減光(%)", 80, 0, 100), fx::color("tint", "色", 90, 255, 110)}, &proc_night_vision);
  fx::add(abi, 0x20064, "暗所視", "暗いところで青く彩度が落ちる見え方", {fx::num("amount", "適用量(%)", 90, 0, 100), fx::num("dim", "暗さ(%)", 35, 0, 100)}, &proc_scotopic);
}
