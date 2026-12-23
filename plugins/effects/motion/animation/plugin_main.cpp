// アニメーション系エフェクト(motion/animation)の入口
#include "anim.hpp"

namespace anim {

void add(mu::ABIContext* abi, const char* name, const char* info, const std::vector<fx::Param>& q, fx::ProcFn proc) {
  static uint64_t guid = 0x28000; // この分類の範囲は0x28000〜0x28fff。登録順に割り当てるので、追加は各register_*の末尾か最後に行う
  const uint64_t g     = guid++;
  switch(q.size()) {
#define P(i) q[i]
    case 1: fx::add(abi, g, name, info, {P(0)}, proc); break;
    case 2: fx::add(abi, g, name, info, {P(0), P(1)}, proc); break;
    case 3: fx::add(abi, g, name, info, {P(0), P(1), P(2)}, proc); break;
    case 4: fx::add(abi, g, name, info, {P(0), P(1), P(2), P(3)}, proc); break;
    case 5: fx::add(abi, g, name, info, {P(0), P(1), P(2), P(3), P(4)}, proc); break;
    case 6: fx::add(abi, g, name, info, {P(0), P(1), P(2), P(3), P(4), P(5)}, proc); break;
    case 7: fx::add(abi, g, name, info, {P(0), P(1), P(2), P(3), P(4), P(5), P(6)}, proc); break;
    case 8: fx::add(abi, g, name, info, {P(0), P(1), P(2), P(3), P(4), P(5), P(6), P(7)}, proc); break;
    case 9: fx::add(abi, g, name, info, {P(0), P(1), P(2), P(3), P(4), P(5), P(6), P(7), P(8)}, proc); break;
    case 10: fx::add(abi, g, name, info, {P(0), P(1), P(2), P(3), P(4), P(5), P(6), P(7), P(8), P(9)}, proc); break;
    case 11: fx::add(abi, g, name, info, {P(0), P(1), P(2), P(3), P(4), P(5), P(6), P(7), P(8), P(9), P(10)}, proc); break;
    case 12: fx::add(abi, g, name, info, {P(0), P(1), P(2), P(3), P(4), P(5), P(6), P(7), P(8), P(9), P(10), P(11)}, proc); break;
    case 13: fx::add(abi, g, name, info, {P(0), P(1), P(2), P(3), P(4), P(5), P(6), P(7), P(8), P(9), P(10), P(11), P(12)}, proc); break;
    case 14: fx::add(abi, g, name, info, {P(0), P(1), P(2), P(3), P(4), P(5), P(6), P(7), P(8), P(9), P(10), P(11), P(12), P(13)}, proc); break;
#undef P
    default: break;
  }
}

} // namespace anim

namespace {
void init(mu::ABIContext* abi) {
  fx::category() = "アニメーション";
  anim::register_motion(abi);
  anim::register_keyframe(abi);
  anim::register_blink(abi);
  anim::register_entrance(abi);
  anim::register_text(abi);
  anim::register_time(abi);
  anim::register_warp(abi);
}
} // namespace

FX_PLUGIN("FX Animation", "揺れ・登場・文字送り・残像などのアニメーション効果", init)
