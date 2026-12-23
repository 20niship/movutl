#include "keys.hpp"
#include <set>

namespace anim {

State current_state(const FilterInData* f) {
  State s;
  if(const auto* e = f->entt) s = {e->pos_[0], e->pos_[1], e->scale_, e->rotation_, e->alpha_};
  return s;
}

State state_at(const FilterInData* f, float local) {
  State s = current_state(f);
  if(!f->entt) return s;
  auto& a       = f->entt->anim_props_;
  local         = std::max(local, 0.0f);
  const int i   = (int)local;
  const float u = local - i;
  auto value    = [&](const char* name, float def) {
    const int idx = a.index_of(name);
    if(idx < 0 || !a.has_animation(idx)) return def;
    const float v0 = a.get<float>(idx, i);
    return u > 0 ? v0 + (a.get<float>(idx, i + 1) - v0) * u : v0;
  };
  const int pos = a.index_of("pos_");
  if(pos >= 0 && a.has_animation(pos)) {
    const mu::Vec3 p0 = a.get<mu::Vec3>(pos, i), p1 = a.get<mu::Vec3>(pos, i + 1);
    s.x = p0[0] + (p1[0] - p0[0]) * u;
    s.y = p0[1] + (p1[1] - p0[1]) * u;
  }
  s.scale = value("scale_", s.scale);
  s.rot   = value("rotation_", s.rot);
  s.alpha = value("alpha_", s.alpha);
  return s;
}

std::vector<uint32_t> key_frames(const FilterInData* f) {
  std::set<uint32_t> set;
  if(f->entt) {
    auto& a = f->entt->anim_props_;
    for(const char* name : {"pos_", "scale_", "rotation_", "alpha_"}) {
      const int idx = a.index_of(name);
      if(idx >= 0 && a.has_animation(idx))
        for(uint32_t k : a.keyframe_frames(idx)) set.insert(k);
    }
  }
  return {set.begin(), set.end()};
}

Xf delta(const FilterInData* f, const State& want, const State& now) {
  Xf x;
  const float s   = std::max(std::abs(now.scale) / 100.0f, 0.001f);
  const float rad = -now.rot * PI / 180.0f;
  const float dx = (want.x - now.x) / s, dy = (want.y - now.y) / s;
  x.dx = dx * std::cos(rad) - dy * std::sin(rad);
  x.dy = dx * std::sin(rad) + dy * std::cos(rad);
  x.rz = want.rot - now.rot;
  x.sx = x.sy = (want.scale / 100.0f) / s;
  if(f->entt) { // 回転・拡大は基点まわり
    mu::Vec2 size(0, 0), off(0, 0);
    f->entt->source_size(size, off);
    x.pivot = {f->entt->anchor_[0] + off[0], f->entt->anchor_[1] + off[1]};
  }
  return x;
}

} // namespace anim
