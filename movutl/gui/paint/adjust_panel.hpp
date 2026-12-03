#pragma once

#include <movutl/gui/paint/palettes.hpp>

namespace mu {

Ref<UIPanel> make_adjust_panel();  // 色調補正(押すと色調補正レイヤーを追加する)
Ref<UIPanel> make_channel_panel(); // チャンネル(R/G/B/アルファの表示切替)

// 「新規色調補正レイヤー」のメニュー項目。選ばれたらpickedに入れてtrue
bool adjustment_menu_items(AdjustType& picked);
// プロパティパネルに出す色調補正の設定(wd_table_begin()の中で呼ぶ)
void adjustment_rows(PaintEditorState& st, LayerId id, LayerLiveEdit& live);

} // namespace mu
