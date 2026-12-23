// ぼかし・シャープ・ノイズ系エフェクト(guid 0x21000-0x21fff)
#include "blur_util.hpp"

namespace {
void init(mu::ABIContext* abi) {
  fx::category() = "ぼかし・シャープ・ノイズ";
  blur::register_soft(abi);
  blur::register_bokeh(abi);
  blur::register_smooth(abi);
  blur::register_motion(abi);
  blur::register_sharpen(abi);
  blur::register_texture(abi);
}
} // namespace

FX_PLUGIN("FX Blur", "ぼかし・シャープ・ノイズ", init)
