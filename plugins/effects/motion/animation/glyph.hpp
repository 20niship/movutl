// テキストオブジェクトの字送りの計測と1文字の描画。組み方は本体(core/fontrender.cpp)に合わせている。
// 本体のFontRenderManagerはmu::Imageを要求し、プラグインで作ると本体全体がリンクされてしまうのでFreeTypeを直接使う
#pragma once
#include "anim.hpp"
#include <movutl/asset/text.hpp>

namespace anim {

// テキストオブジェクトならそれを返す(dynamic_castも同じ理由で使わない)
inline const mu::TextEntt* text_entt(const FilterInData* f) { return f->entt && f->entt->getType() == mu::EntityType_3DText ? static_cast<const mu::TextEntt*>(f->entt) : nullptr; }

struct LineMetrics {
  int height   = 0; // 1行の高さ。0なら失敗
  int ascender = 0;
};
LineMetrics line_metrics(const mu::TextEntt& t);
// 先頭j文字の幅(j=0..n)。失敗時は空
std::vector<int> prefix_widths(const mu::TextEntt& t, const std::vector<std::string>& chars);
// 1文字を行の高さの画像に描く(乗算済みアルファ)。失敗時は空
cv::Mat render_glyph(const mu::TextEntt& t, const std::string& ch);

} // namespace anim
