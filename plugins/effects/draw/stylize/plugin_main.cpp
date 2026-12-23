// スタイライズ系エフェクト(fx_stylize)の入口。guidは0x25000〜0x25fff(.cppごとに0x100刻み)
#include "common.hpp"

namespace {
void init(mu::ABIContext* abi) {
  fx::category() = "スタイライズ";
  st::register_paint(abi);
  st::register_print(abi);
  st::register_mosaic(abi);
  st::register_shadow(abi);
  st::register_light(abi);
  st::register_film(abi);
  st::register_glitch(abi);
}
} // namespace

FX_PLUGIN("FX Stylize", "スタイライズ系エフェクト", init)
