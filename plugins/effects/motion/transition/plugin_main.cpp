// 切り替え(トランジション)エフェクト
#include "tr_common.hpp"

namespace {

void init(mu::ABIContext* abi) {
  fx::category() = "切り替え";
  tr::abi()      = abi;
  tr::register_wipes();
  tr::register_patterns();
  tr::register_optics();
  tr::register_move();
  tr::register_warps();
  tr::register_cards();
  tr::register_pieces();
}

} // namespace

FX_PLUGIN("FX Transition", "切り替え(トランジション)エフェクト", init)
