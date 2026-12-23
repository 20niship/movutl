// 色調整エフェクトの入口。実体は近い機能ごとの.cppにある
#include "color_util.hpp"

namespace {

void init(mu::ABIContext* abi) {
  fx::category() = "色調整";
  register_tone(abi);
  register_balance(abi);
  register_channel(abi);
  register_hue(abi);
  register_mapping(abi);
  register_auto(abi);
  register_look(abi);
  register_inspect(abi);
}

} // namespace

FX_PLUGIN("FX Color", "色調整エフェクト", init)
