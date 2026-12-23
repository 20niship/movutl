// Entityに付いたエフェクトの一覧(カード表示)と操作
#pragma once
#include <cstdint>
#include <movutl/asset/entity.hpp>

namespace mu {

// cur_frameはコンポジション上の現在フレーム
void draw_effect_stack(Entity& e, uint32_t cur_frame);

} // namespace mu
