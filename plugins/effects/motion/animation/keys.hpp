// オブジェクトのキーフレーム(位置/拡大率/回転/不透明度)を任意の時刻で読み、現在の値との差を画像の変形に直す
#pragma once
#include "canvas.hpp"

namespace anim {

struct State {
  float x = 0, y = 0, scale = 100, rot = 0, alpha = 1;
};

// トラック先頭からのframe(小数可)時点の値。キーが無ければ現在の値
State state_at(const FilterInData* f, float local);
State current_state(const FilterInData* f);
// 位置などにキーがある相対frameの一覧(昇順)
std::vector<uint32_t> key_frames(const FilterInData* f);
// 本体が現在の値で合成したときに、見た目がwantになるような画像の変形
Xf delta(const FilterInData* f, const State& want, const State& now);
inline Xf delta_to(const FilterInData* f, const State& want) { return delta(f, want, current_state(f)); }

} // namespace anim
