// 変形(ディストーション)エフェクト
#include "distort.hpp"

namespace {

void init(mu::ABIContext* abi) {
  fx::category() = "変形";
  distort::add_geometry(abi, 0x23000);
  distort::add_radial(abi, 0x23020);
  distort::add_noise(abi, 0x23040);
  distort::add_glass(abi, 0x23060);
  distort::add_surface(abi, 0x23080);
  distort::add_cut(abi, 0x230a0);
}

} // namespace

FX_PLUGIN("FX Distort", "変形エフェクト", init)
