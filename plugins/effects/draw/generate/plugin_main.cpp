// 生成系エフェクト(模様・図形・線・光・情報表示・シミュレーション)の入口。guid: 0x26000〜0x26fff
#include "gen_common.hpp"

namespace {
void init(mu::ABIContext* abi) {
  fx::category() = "生成";
  gen::reg_noise(abi);
  gen::reg_pattern(abi);
  gen::reg_shapes(abi);
  gen::reg_lines(abi);
  gen::reg_light(abi);
  gen::reg_info(abi);
  gen::reg_sim(abi);
  gen::reg_layout(abi);
}
} // namespace

FX_PLUGIN("FX Generate", "模様や図形を生成するエフェクト", init)
