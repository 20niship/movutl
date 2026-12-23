// パーティクルと複製配置のエフェクト
#include "particle.hpp"

namespace {

void init(mu::ABIContext* abi) {
  fx::category() = "パーティクル・複製";
  particle::add_emit(abi, 0x24000);
  particle::add_ambient(abi, 0x24020);
  particle::add_break(abi, 0x24040);
  particle::add_array(abi, 0x24060);
  particle::add_tile(abi, 0x24080);
}

} // namespace

FX_PLUGIN("FX Particle", "パーティクルと複製配置のエフェクト", init)
