// プロパティ値の編集ウィジェット。型/PropWidgetごとの描画はprop_widgets.cppの表に追加する
#pragma once
#include <cstdint>
#include <cutil/prop.hpp>
#include <movutl/core/anim.hpp>

namespace mu {

struct PropRowContext {
  AnimProps& anim;
  int index;                             // anim内の番号
  uint32_t frame;                        // トラック開始からの相対frame
  uint64_t entity_guid        = 0;       // グラフエディタへのドラッグ用
  int filter_index            = -1;      // -1はEntity本体
  int length                  = 0;       // トラック長(区間アニメの終点)
  const cutil::Prop* defaults = nullptr; // あればメニューに「初期値に戻す」を出す
};

// wd_table_begin()の表の中に1行(左=名前、右=値と中間点ボタン)を描画する。値か中間点が変わったらtrue
bool wd_prop_row(const cutil::PropInfo::Field& field, const PropRowContext& ctx);

// このfieldをwd_prop_rowで描画できるか
bool wd_prop_supported(const cutil::PropInfo::Field& field);

// "A|B|C" を分割する(PropWidget::Comboの選択肢)
std::vector<std::string> split_choices(const char* text);

} // namespace mu
