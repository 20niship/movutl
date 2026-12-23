// アニメーション系エフェクトの共通部品: 時間、乱数、イージング、登場/退場の進行度
#pragma once
#include <fx_kit.hpp>
#include <movutl/core/anim.hpp>
#include <string>
#include <vector>

namespace anim {

using cutil::Prop;
using mu::FilterInData;

constexpr float PI  = 3.14159265358979f;
constexpr float TAU = 2.0f * PI;

inline float num(const Prop& p, const char* n, float d) {
  const float v = fx::get(p, n, d);
  return std::isfinite(v) ? v : d;
}
inline int sel(const Prop& p, const char* n, int d) { return fx::get_choice(p, n, d); }
inline bool flag(const Prop& p, const char* n, bool d) { return fx::get_check(p, n, d); }

inline float fps_of(const FilterInData* f) { return f->compo && f->compo->framerate > 0 ? (float)f->compo->framerate : 30.0f; }
inline int local_frame(const FilterInData* f) { return f->frame - (f->entt && f->entt->fstart_ >= 0 ? f->entt->fstart_ : 0); }
// オブジェクトの長さ(秒)。不明な場合は負
inline float clip_sec(const FilterInData* f) {
  if(!f->entt || f->entt->fstart_ < 0 || f->entt->fend_ < f->entt->fstart_) return -1.0f;
  return (f->entt->fend_ - f->entt->fstart_ + 1) / fps_of(f);
}
inline float compo_w(const FilterInData* f) { return f->compo ? (float)f->compo->size[0] : 1280.0f; }
inline float compo_h(const FilterInData* f) { return f->compo ? (float)f->compo->size[1] : 720.0f; }

// -1..1の滑らかな乱数
inline float noise(float t, int seed) {
  const float fl = std::floor(t);
  const int i    = (int)fl;
  float u        = t - fl;
  u              = u * u * (3.0f - 2.0f * u);
  return (fx::hash01(i, 0, seed) * (1.0f - u) + fx::hash01(i + 1, 0, seed) * u) * 2.0f - 1.0f;
}
inline float fbm(float t, int seed, int octaves) {
  float sum = 0, amp = 1, norm = 0;
  for(int o = 0; o < std::clamp(octaves, 1, 6); o++) {
    sum += amp * noise(t * (float)(1 << o), seed + o * 31);
    norm += amp;
    amp *= 0.5f;
  }
  return sum / norm;
}

// 共通のイージング選択肢
#define ANIM_EASE_ITEMS "線形|滑らか|減速|行き過ぎ|弾性|バウンド"
inline float ease(int type, float t) {
  static const mu::AniInterpType types[] = {mu::LINEAR, mu::EaseInOutCubic, mu::EaseOutCubic, mu::EaseOutBack, mu::EaseOutElastic, mu::EaseOutBounce};
  return (float)mu::detail::apply_ease(types[std::clamp(type, 0, 5)], std::clamp(t, 0.0f, 1.0f));
}

// 登場/退場の進行度。0=まだ出ていない、1=定位置。delayは登場なら開始から、退場なら終了からの秒
struct Progress {
  float raw;    // イージング前(0..1)
  bool leaving; // 退場側の値を使っている
};
inline Progress progress(const FilterInData* f, const Prop& p, float offset = 0.0f) {
  const float t = fx::time_sec(f), dur = std::max(num(p, "duration", 1), 0.001f), delay = num(p, "delay", 0) + offset;
  const int mode  = sel(p, "io", 0);
  const float in  = std::clamp((t - delay) / dur, 0.0f, 1.0f);
  const float len = clip_sec(f);
  const float out = len < 0 ? 1.0f : std::clamp((len - 1.0f / fps_of(f) - t - delay) / dur, 0.0f, 1.0f);
  if(mode == 1) return {out, true};
  if(mode == 2 && out < in) return {out, true};
  return {in, false};
}

inline std::vector<fx::Param> with_timing(std::initializer_list<fx::Param> own, float duration = 1.0f, int easing = 2) {
  std::vector<fx::Param> v(own);
  v.push_back(fx::num("duration", "時間(秒)", duration, 0.01f, 10, 0.01f));
  v.push_back(fx::num("delay", "開始の遅れ(秒)", 0, 0, 60, 0.01f));
  v.push_back(fx::choice("io", "タイミング", 0, "登場|退場|登場と退場"));
  v.push_back(fx::choice("ease", "緩急", easing, ANIM_EASE_ITEMS));
  return v;
}

// fx::addはinitializer_listを取るため、組み立てたパラメータ列はここで渡す
void add(mu::ABIContext* abi, const char* name, const char* info, const std::vector<fx::Param>& params, fx::ProcFn proc);

void register_motion(mu::ABIContext* abi);
void register_keyframe(mu::ABIContext* abi);
void register_blink(mu::ABIContext* abi);
void register_entrance(mu::ABIContext* abi);
void register_text(mu::ABIContext* abi);
void register_time(mu::ABIContext* abi);
void register_warp(mu::ABIContext* abi);

} // namespace anim
