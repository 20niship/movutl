// 色相・彩度を使う調整
#include "color_util.hpp"

namespace {
using namespace color;

bool proc_hue_shift(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float speed = fx::get(p, "speed", 0);
  const float shift = (fx::get(p, "angle", 120) + speed * fx::time_sec(f)) / 360.0f;
  const float sat   = fx::get(p, "saturation", 100) / 100.0f;
  const float bri   = fx::get(p, "brightness", 100) / 100.0f;
  map_rgb(f->img, [&](Rgb c, int, int) {
    float h, s, v;
    rgb_to_hsv(c, h, s, v);
    return hsv_to_rgb(h + shift, clamp01(s * sat), clamp01(v * bri));
  });
  return true;
}

bool proc_hue_correct(void*, mu::FilterInData* f, const cutil::Prop& p) {
  static const char* sn[6] = {"sat_r", "sat_y", "sat_g", "sat_c", "sat_b", "sat_m"};
  static const char* ln[6] = {"lum_r", "lum_y", "lum_g", "lum_c", "lum_b", "lum_m"};
  static const float sd[6] = {160, 100, 0, 100, 160, 100};
  float sat[6], lum[6];
  for(int i = 0; i < 6; i++) {
    sat[i] = fx::get(p, sn[i], sd[i]) / 100.0f;
    lum[i] = fx::get(p, ln[i], 100) / 100.0f;
  }
  map_rgb(f->img, [&](Rgb c, int, int) {
    float h, s, v;
    rgb_to_hsv(c, h, s, v);
    const float x = h * 6.0f;
    const int i = (int)x % 6, j = (i + 1) % 6;
    const float t = smooth(0, 1, x - std::floor(x));
    // 無彩色は色相が定まらないので、彩度に応じて効かせる
    const float gain = blend(1.0f, blend(lum[i], lum[j], t), smooth(0.0f, 0.25f, s));
    return hsv_to_rgb(h, clamp01(s * blend(sat[i], sat[j], t)), clamp01(v * gain));
  });
  return true;
}

bool proc_vibrance(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float amount  = fx::get(p, "amount", 80) / 100.0f;
  const float protect = fx::get(p, "protect_skin", 50) / 100.0f;
  map_rgb(f->img, [&](Rgb c, int, int) {
    float h, s, v;
    rgb_to_hsv(c, h, s, v);
    const float skin = 1.0f - smooth(0.03f, 0.1f, hue_dist(h, 25.0f / 360.0f));
    const float k    = 1.0f + amount * (1.0f - s) * (1.0f - protect * skin);
    const float l    = luma(c);
    for(int i = 0; i < 3; i++) c[i] = l + (c[i] - l) * std::max(0.0f, k);
    return c;
  });
  return true;
}

bool proc_sat_compress(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float start = fx::get(p, "start", 40) / 100.0f;
  const float limit = std::max(start, fx::get(p, "limit", 65) / 100.0f);
  const float room  = limit - start;
  map_rgb(f->img, [&](Rgb c, int, int) {
    float h, s, v;
    rgb_to_hsv(c, h, s, v);
    if(s <= start) return c;
    const float ns = room > 1e-5f ? start + room * (1.0f - std::exp(-(s - start) / room)) : start;
    return hsv_to_rgb(h, ns, v);
  });
  return true;
}

// 指定色相の範囲に含まれる度合い(0..1)
float hue_mask(float h, float s, float target, float range, float soft) { return (1.0f - smooth(range, range + soft, hue_dist(h, target))) * smooth(0.02f, 0.15f, s); }

bool proc_selective(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float target = fx::get(p, "target_hue", 350) / 360.0f;
  const float range  = fx::get(p, "range", 30) / 360.0f;
  const float soft   = fx::get(p, "softness", 20) / 360.0f;
  const float shift  = fx::get(p, "hue_shift", 200) / 360.0f;
  const float sat    = fx::get(p, "sat", 100) / 100.0f;
  const float light  = fx::get(p, "light", 0) / 100.0f;
  const bool show    = fx::get_check(p, "show_mask", false);
  map_rgb(f->img, [&](Rgb c, int, int) {
    float h, s, v;
    rgb_to_hsv(c, h, s, v);
    const float w = hue_mask(h, s, target, range, soft);
    if(show) return Rgb{w, w, w};
    if(w <= 0) return c;
    Rgb o = hsv_to_rgb(h + shift, clamp01(s * sat), v);
    for(int i = 0; i < 3; i++) o[i] = light >= 0 ? blend(o[i], 1.0f, light) : o[i] * (1.0f + light);
    return blend(c, o, w);
  });
  return true;
}

// 色同士の近さ。明るさの違いは弱めに数える
float color_dist(const Rgb& a, const Rgb& b) {
  const float ya = luma(a), yb = luma(b);
  const float cb = (a.b - ya) - (b.b - yb), cr = (a.r - ya) - (b.r - yb), y = (ya - yb) * 0.4f;
  return std::sqrt(cb * cb + cr * cr + y * y);
}

bool proc_change_color(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const Rgb from    = to_rgb(fx::get_color(p, "src_color", {235, 60, 90, 255}));
  const Rgb to      = to_rgb(fx::get_color(p, "dst_color", {60, 120, 240, 255}));
  const float tol   = fx::get(p, "tolerance", 30) / 100.0f;
  const float soft  = fx::get(p, "softness", 15) / 100.0f;
  const bool keep   = fx::get_check(p, "keep_luma", true);
  const float shift = luma(to) - luma(from);
  map_rgb(f->img, [&](Rgb c, int, int) {
    const float w = 1.0f - smooth(tol, tol + soft, color_dist(c, from));
    if(w <= 0) return c;
    Rgb o = to;
    if(keep) {
      // 元の明暗の差を置き換え先の色に乗せる
      const float d = luma(c) + shift - luma(to);
      for(int i = 0; i < 3; i++) o[i] = clamp01(to[i] + d);
    }
    return blend(c, o, w);
  });
  return true;
}

bool proc_leave_color(void*, mu::FilterInData* f, const cutil::Prop& p) {
  float kh, ks, kv;
  rgb_to_hsv(to_rgb(fx::get_color(p, "color", {235, 60, 90, 255})), kh, ks, kv);
  const float tol    = fx::get(p, "tolerance", 25) / 360.0f;
  const float soft   = fx::get(p, "softness", 20) / 360.0f;
  const float amount = fx::get(p, "amount", 100) / 100.0f;
  map_rgb(f->img, [&](Rgb c, int, int) {
    float h, s, v;
    rgb_to_hsv(c, h, s, v);
    const float w = amount * (1.0f - hue_mask(h, s, kh, tol, soft));
    const float l = luma(c);
    return blend(c, Rgb{l, l, l}, w);
  });
  return true;
}

} // namespace

void register_hue(mu::ABIContext* abi) {
  fx::add(abi, 0x20030, "色相回転", "色相環上で全体を回転", {fx::num("angle", "角度", 120, -360, 360), fx::num("speed", "回転速度(度/秒)", 0, -720, 720), fx::num("saturation", "彩度(%)", 100, 0, 300), fx::num("brightness", "明るさ(%)", 100, 0, 300)}, &proc_hue_shift);
  fx::add(abi, 0x20031, "色相別カーブ補正", "色相ごとに彩度と明度を補正",
          {fx::num("sat_r", "彩度 赤(%)", 160, 0, 300), fx::num("sat_y", "彩度 黄(%)", 100, 0, 300), fx::num("sat_g", "彩度 緑(%)", 0, 0, 300), fx::num("sat_c", "彩度 シアン(%)", 100, 0, 300), fx::num("sat_b", "彩度 青(%)", 160, 0, 300), fx::num("sat_m", "彩度 マゼンタ(%)", 100, 0, 300),
           fx::num("lum_r", "明度 赤(%)", 100, 0, 300), fx::num("lum_y", "明度 黄(%)", 100, 0, 300), fx::num("lum_g", "明度 緑(%)", 100, 0, 300), fx::num("lum_c", "明度 シアン(%)", 100, 0, 300), fx::num("lum_b", "明度 青(%)", 100, 0, 300), fx::num("lum_m", "明度 マゼンタ(%)", 100, 0, 300)},
          &proc_hue_correct);
  fx::add(abi, 0x20032, "自然な彩度", "彩度の低い色を優先して強める", {fx::num("amount", "適用量(%)", 80, -100, 300), fx::num("protect_skin", "肌色の保護(%)", 50, 0, 100)}, &proc_vibrance);
  fx::add(abi, 0x20033, "彩度圧縮", "鮮やかすぎる色だけを滑らかに抑える", {fx::num("start", "圧縮開始(%)", 40, 0, 100), fx::num("limit", "上限(%)", 65, 0, 100)}, &proc_sat_compress);
  fx::add(abi, 0x20034, "特定色域の選択補正", "指定した色相域だけ色相・彩度・明度を変える",
          {fx::num("target_hue", "対象の色相", 350, 0, 360), fx::num("range", "範囲", 30, 0, 180), fx::num("softness", "境界のぼけ", 20, 0, 180), fx::num("hue_shift", "色相の移動", 200, -360, 360), fx::num("sat", "彩度(%)", 100, 0, 300), fx::num("light", "明度(%)", 0, -100, 100),
           fx::check("show_mask", "選択範囲を表示", false)},
          &proc_selective);
  fx::add(abi, 0x20035, "特定色域変換", "指定色を別の色に置き換える",
          {fx::color("src_color", "置き換える色", 235, 60, 90), fx::color("dst_color", "置き換え先", 60, 120, 240), fx::num("tolerance", "許容範囲(%)", 30, 0, 200), fx::num("softness", "境界のぼけ(%)", 15, 0, 100), fx::check("keep_luma", "明暗を保つ", true)}, &proc_change_color);
  fx::add(abi, 0x20036, "指定色以外を脱色", "選んだ色だけ残して他を白黒にする", {fx::color("color", "残す色", 235, 60, 90), fx::num("tolerance", "許容する色相差", 25, 0, 180), fx::num("softness", "境界のぼけ", 20, 0, 180), fx::num("amount", "脱色量(%)", 100, 0, 100)}, &proc_leave_color);
}
