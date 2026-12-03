#pragma once

#include <movutl/gui/gui.hpp>
#include <movutl/paint/brush_library.hpp>
#include <string>
#include <vector>

namespace mu {

// ブラシの設定1項目。サブツール詳細とツールプロパティで共有する
struct BrushItem {
  const char* id; // BrushPreset::shows()に渡す名前
  const char* category;
  const char* label;
  const char* engine;             // この描画方式だけで出す。nullptrは全部
  void (*widget)(BrushPreset& p); // 値の編集部品を描く。幅は呼び出し側がSetNextItemWidth等で指定する
};
const std::vector<BrushItem>& brush_items(); // ツールプロパティに並べる順
bool brush_item_applies(const BrushItem& i, const BrushSettings& s);

// ツールプロパティに表示する項目を順に row(ラベル, 値を描く関数) へ渡す
template <class Row> void tool_property_items(BrushPreset& p, Row&& row) {
  for(const BrushItem& i : brush_items())
    if(brush_item_applies(i, p.current) && p.shows(i.id)) row(i.label, [&] { i.widget(p); });
}

// サブツールの書き出し/読み込み。ファイルの指定を求める(読み込みは使用中のツールへ追加する)
void request_subtool_export(const std::string& tool, const std::string& name);
void request_subtool_import();
void draw_subtool_dialogs(); // 毎フレーム、ウィンドウの外で呼ぶ

struct SubToolDetailPanel final : UIPanel {
  void Update() override;

private:
  std::string category_ = "ブラシサイズ";
  std::string named_; // name_を合わせ済みの"ツール/サブツール"
  char name_[256] = {};
};

} // namespace mu
