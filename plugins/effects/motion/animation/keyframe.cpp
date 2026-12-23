// キーフレーム(位置/拡大/回転/不透明度)の動きを作り替える: ばね追従・緩急・ループ・平滑化・自動方向
#include "keys.hpp"

namespace anim {
namespace {

void apply(FilterInData* f, const State& want) {
  const State now   = current_state(f);
  const float alpha = now.alpha > 0.001f ? std::clamp(want.alpha / now.alpha, 0.0f, 1.0f) : 1.0f;
  transform(f->img, delta(f, want, now), alpha);
}

bool spring(void*, FilterInData* f, const Prop& p) {
  const float k = std::max(num(p, "stiffness", 80), 0.0f), c = std::max(num(p, "damping", 8), 0.0f);
  const int frame = std::clamp(local_frame(f), 0, 36000);
  const float dt  = 1.0f / fps_of(f) / 8;
  State s         = state_at(f, 0);
  float v[4]      = {0, 0, 0, 0};
  float* val[4]   = {&s.x, &s.y, &s.scale, &s.rot};
  for(int i = 1; i <= frame; i++) {
    State t            = state_at(f, (float)i);
    const float goal[] = {t.x, t.y, t.scale, t.rot};
    for(int j = 0; j < 4; j++)
      for(int sub = 0; sub < 8; sub++) { // 陰的な減衰で発散しない
        v[j] = (v[j] + std::min(k, 5000.0f) * (goal[j] - *val[j]) * dt) / (1 + std::min(c, 200.0f) * dt);
        *val[j] += v[j] * dt;
      }
    s.alpha = t.alpha;
  }
  apply(f, s);
  return true;
}

bool easing(void*, FilterInData* f, const Prop& p) {
  const auto keys = key_frames(f);
  const float t   = (float)local_frame(f);
  for(size_t i = 0; i + 1 < keys.size(); i++) {
    if(t < keys[i] || t > keys[i + 1]) continue;
    const float len = (float)(keys[i + 1] - keys[i]);
    const float u   = (t - keys[i]) / len;
    const float in = std::clamp(num(p, "influence_in", 66) / 100, 0.0f, 1.0f), out = std::clamp(num(p, "influence_out", 66) / 100, 0.0f, 1.0f);
    float e = u;
    switch(sel(p, "type", 0)) {
      case 0: e = (float)mu::detail::eval_cubic_bezier(out, 0, 1 - in, 1, u); break;                                    // イージーイーズ
      case 1: e = (float)mu::detail::eval_cubic_bezier(0.333f * (1 - in), 0.333f * (1 - in), 1 - in, 1, u); break;      // イーズイン
      case 2: e = (float)mu::detail::eval_cubic_bezier(out, 0, 0.667f + 0.333f * out, 0.667f + 0.333f * out, u); break; // イーズアウト
      default: e = (float)mu::detail::eval_cubic_bezier(num(p, "x1", 0.3f), num(p, "y1", -0.4f), num(p, "x2", 0.7f), num(p, "y2", 1.4f), u); break;
    }
    const State a = state_at(f, (float)keys[i]), b = state_at(f, (float)keys[i + 1]), cur = state_at(f, keys[i] + e * len);
    State s = cur;
    if(e < 0 || e > 1) s = {a.x + (b.x - a.x) * e, a.y + (b.y - a.y) * e, a.scale + (b.scale - a.scale) * e, a.rot + (b.rot - a.rot) * e, cur.alpha};
    apply(f, s);
    break;
  }
  return true;
}

bool loop_keys(void*, FilterInData* f, const Prop& p) {
  const auto keys = key_frames(f);
  if(keys.size() < 2) return true;
  const int n     = (int)num(p, "num_keys", 0);
  const bool in   = sel(p, "side", 0) == 1;
  const int count = n <= 0 ? (int)keys.size() : std::min((int)keys.size(), n + 1);
  const float t   = (float)local_frame(f);
  const float a = (float)(in ? keys.front() : keys[keys.size() - count]), b = (float)(in ? keys[count - 1] : keys.back());
  if((in && t >= a) || (!in && t <= b) || b <= a) return true;
  const float len = b - a, d = t - a;
  float m = std::fmod(d, len);
  if(m < 0) m += len;
  const int cycle = (int)std::floor(d / len);
  const int mode  = sel(p, "mode", 0);
  State s         = state_at(f, a + m);
  if(mode == 1) s = state_at(f, a + ((cycle & 1) ? len - m : m));
  if(mode >= 2) {
    const State s0 = state_at(f, a), s1 = state_at(f, b);
    float k    = (float)cycle;
    State from = s0, to = s1;
    if(mode == 3) { // 端の速度のまま伸ばす
      const float edge = in ? a : b;
      from = state_at(f, in ? edge : edge - 1), to = state_at(f, in ? edge + 1 : edge);
      k = t - edge;
      s = state_at(f, edge);
    }
    s.x += (to.x - from.x) * k, s.y += (to.y - from.y) * k;
    s.scale += (to.scale - from.scale) * k, s.rot += (to.rot - from.rot) * k;
  }
  apply(f, s);
  return true;
}

bool smooth(void*, FilterInData* f, const Prop& p) {
  const float width = num(p, "width", 0.5f) * fps_of(f);
  const int n       = std::clamp((int)num(p, "samples", 9), 1, 64);
  State sum{0, 0, 0, 0, 0};
  for(int i = 0; i < n; i++) {
    const float o = n == 1 ? 0 : width * ((float)i / (n - 1) - 0.5f);
    const State s = state_at(f, local_frame(f) + o);
    sum.x += s.x / n, sum.y += s.y / n, sum.scale += s.scale / n, sum.rot += s.rot / n, sum.alpha += s.alpha / n;
  }
  apply(f, sum);
  return true;
}

bool auto_orient(void*, FilterInData* f, const Prop& p) {
  const float w = std::max(num(p, "smoothing", 3), 0.5f);
  const float t = (float)local_frame(f);
  float dx = 0, dy = 0;
  // 止まっている区間は直前の進行方向を保つ
  for(int back = 0; back < 600 && back <= t; back++) {
    const State a = state_at(f, t - back - w), b = state_at(f, t - back + w);
    dx = b.x - a.x, dy = b.y - a.y;
    if(dx * dx + dy * dy > 0.01f) break;
    if(!f->entt) break;
  }
  Xf x;
  const bool moving = dx * dx + dy * dy > 0.01f;
  x.rz              = (moving ? std::atan2(dy, dx) * 180 / PI : 0.0f) + num(p, "offset_angle", 0);
  transform(f->img, x);
  return true;
}

} // namespace

void register_keyframe(mu::ABIContext* abi) {
  using fx::choice;
  using fx::num;
  add(abi, "ばね追従", "キーフレームの動きにばねのように遅れて追従する", {num("stiffness", "硬さ", 80, 0, 2000), num("damping", "減衰", 8, 0, 100, 0.1f)}, &spring);
  add(abi, "イージーイーズ", "キーフレーム間に緩急を付ける",
      {choice("type", "種類", 0, "両側|イーズイン|イーズアウト|ベジェ指定"), num("influence_in", "入りの影響(%)", 66, 0, 100), num("influence_out", "出の影響(%)", 66, 0, 100), num("x1", "ベジェx1", 0.3f, 0, 1, 0.01f), num("y1", "ベジェy1", -0.4f, -2, 3, 0.01f),
       num("x2", "ベジェx2", 0.7f, 0, 1, 0.01f), num("y2", "ベジェy2", 1.4f, -2, 3, 0.01f)},
      &easing);
  add(abi, "ループ(繰り返し/往復)", "キーフレーム区間を範囲の外でも繰り返す", {choice("mode", "方法", 0, "繰り返し|往復|積み上げ|延長"), choice("side", "範囲", 0, "後ろ(loopOut)|前(loopIn)"), num("num_keys", "区間数(0=全部)", 0, 0, 100)}, &loop_keys);
  add(abi, "時間平滑化", "位置などの急な変化を時間方向にならす", {num("width", "幅(秒)", 0.5f, 0, 10, 0.01f), num("samples", "サンプル数", 9, 1, 64)}, &smooth);
  add(abi, "自動方向", "移動する向きに合わせて回転する", {num("offset_angle", "角度の補正", 0, -360, 360), num("smoothing", "滑らかさ(frame)", 3, 0.5f, 60, 0.5f)}, &auto_orient);
}

} // namespace anim
