// キーイング・マスク系エフェクト(guid 0x22000-0x22fff)
#include "key_util.hpp"

namespace {
void init(mu::ABIContext* abi) {
  fx::category() = "キーイング・マスク";
  key::register_color_key(abi);
  key::register_matte(abi);
  key::register_mask(abi);
  key::register_edge(abi);
  key::register_side_feather(abi);
}
} // namespace

FX_PLUGIN("FX Key", "キーイング・マスク", init)
