#include <movutl/app/paint_commands.hpp>
#include <movutl/gui/gui.hpp>
#include <movutl/gui/paint/editor_state.hpp>
#include <movutl/gui/workspace_presets.hpp>

namespace mu {

void push_paint_edit(std::unique_ptr<PaintEdit> edit) {
  if(edit) push_undo_command(cutil::make_ref<PaintEditCommand>(std::move(edit)));
}

namespace detail {

namespace {

// 共有のエディタ状態を操作するだけのコマンド(undo対象外)
struct EditorCommand final : mCommand {
  explicit EditorCommand(bool (*fn)(PaintEditorState&)) : fn_(fn) {}
  CommandStatus on_start() override { return fn_(paint_editor()) ? CommandStatus::Finished : CommandStatus::Failed; }
  bool (*fn_)(PaintEditorState&);
};

struct AdjustCommand final : mCommand {
  explicit AdjustCommand(AdjustType type) : type_(type) {}
  CommandStatus on_start() override { return paint_editor().add_adjustment(type_) ? CommandStatus::Finished : CommandStatus::Failed; }
  AdjustType type_;
};

void add(const char* id, const char* name, const char* desc, const char* key, const char* context, bool (*fn)(PaintEditorState&)) { register_command<EditorCommand>({id, name, desc, key, {}, context}, fn); }

} // namespace

void register_paint_commands() {
  add("paint_tool_pen", "ペン・鉛筆", "ペン/鉛筆ツールに切り替える(繰り返すと順送り)", "p", "", [](PaintEditorState& s) { return s.tools.select_by_key("p"); });
  add("paint_tool_brush", "筆・エアブラシ", "筆/エアブラシ/デコレーションに切り替える(繰り返すと順送り)", "b", "", [](PaintEditorState& s) { return s.tools.select_by_key("b"); });
  add("paint_tool_eraser", "消しゴム", "消しゴムツールに切り替える", "e", "", [](PaintEditorState& s) { return s.tools.select_by_key("e"); });
  add("paint_tool_eyedropper", "スポイト", "スポイトツールに切り替える", "i", "", [](PaintEditorState& s) { return s.tools.select_by_key("i"); });

  add("paint_tool_fill", "塗りつぶし", "塗りつぶしツールに切り替える", "g", "paint", [](PaintEditorState& s) { return s.tools.select_by_key("g"); });
  add("paint_tool_select", "選択範囲", "長方形選択/投げなわ選択に切り替える(繰り返すと順送り)", "m", "paint", [](PaintEditorState& s) { return s.tools.select_by_key("m"); });
  add("paint_tool_wand", "自動選択", "自動選択ツールに切り替える", "w", "paint", [](PaintEditorState& s) { return s.tools.select_by_key("w"); });
  add("paint_tool_move_layer", "レイヤー移動", "レイヤー移動ツールに切り替える", "k", "paint", [](PaintEditorState& s) { return s.tools.select_by_key("k"); });

  add("paint_tool_crop", "切り抜き", "切り抜きツールに切り替える", "shift+c", "paint", [](PaintEditorState& s) { return s.tools.select_by_key("shift+c"); });
  add("paint_crop_selection", "選択範囲で切り抜き", "選択範囲を囲む矩形にキャンバスを切り抜く", "", "paint", [](PaintEditorState& s) { return s.crop_to_selection(); });
  add("paint_toggle_brush_settings", "ブラシ設定", "サブツール詳細(ブラシ設定)を表示/非表示にする", "f5", "paint", [](PaintEditorState&) {
    for(auto& p : GUIManager::Get()->panels)
      if(p->window_name == "###brush_detail") p->open = !p->open;
    return true;
  });
  for(int i = 0; i < kAdjustTypes; i++) {
    const auto type = (AdjustType)i;
    register_command<AdjustCommand>({std::string("paint_adjust_") + adjust_type_key(type), std::string("新規色調補正レイヤー: ") + adjust_name(type), "選択中レイヤーの上に色調補正レイヤーを追加する", "", {}, "paint"}, type);
  }

  add("paint_select_all", "すべて選択", "キャンバス全体を選択する", "ctrl+a", "paint", [](PaintEditorState& s) { return s.select_all(); });
  add("paint_deselect", "選択を解除", "選択範囲を解除する", "ctrl+d", "paint", [](PaintEditorState& s) { return s.deselect(); });
  add("paint_invert_selection", "選択範囲を反転", "選択範囲を反転する", "ctrl+shift+i", "paint", [](PaintEditorState& s) { return s.invert_selection(); });
  add("paint_clear", "消去", "選択範囲(無ければレイヤー全体)を消去する", "delete", "canvas", [](PaintEditorState& s) { return s.clear(); });

  add("paint_fill", "塗りつぶし(選択範囲)", "選択範囲(無ければレイヤー全体)を描画色で塗りつぶす", "alt+delete", "canvas", [](PaintEditorState& s) { return s.fill(); });
  add("paint_toggle_palettes", "パレットの表示/非表示", "すべてのパレットを表示/非表示にする", "tab", "paint", [](PaintEditorState&) { return detail::toggle_palettes(); });

  add("paint_transform", "変形", "選択範囲かレイヤーを拡大縮小・回転する", "ctrl+t", "paint", [](PaintEditorState& s) { return s.begin_transform(); });
  add("paint_transform_commit", "確定", "変形/切り抜きを確定する", "enter", "canvas", [](PaintEditorState& s) { return s.commit_transform() || s.commit_crop(); });
  add("paint_transform_cancel", "中止", "変形/切り抜きを中止して元に戻す", "esc", "canvas", [](PaintEditorState& s) { return s.cancel_transform() || s.cancel_crop(); });

  add("paint_new_layer", "新規ラスターレイヤー", "選択中レイヤーの上にレイヤーを追加する", "ctrl+shift+n", "paint", [](PaintEditorState& s) { return s.add_layer(); });
  add("paint_new_folder", "新規レイヤーフォルダー", "選択中レイヤーの上にフォルダーを追加する", "", "paint", [](PaintEditorState& s) { return s.add_layer(LayerKind::Folder); });
  add("paint_duplicate_layer", "レイヤーを複製", "選択中レイヤーを複製する", "", "paint", [](PaintEditorState& s) { return s.duplicate_layer(); });
  add("paint_merge_down", "下のレイヤーに結合", "選択中レイヤーを下のレイヤーに結合する", "ctrl+e", "paint", [](PaintEditorState& s) { return s.merge_down(); });

  add("paint_brush_size_down", "ブラシサイズを小さく", "ブラシサイズを1段階小さくする", "[", "canvas", [](PaintEditorState& s) { return s.step_brush_size(-1); });
  add("paint_brush_size_up", "ブラシサイズを大きく", "ブラシサイズを1段階大きくする", "]", "canvas", [](PaintEditorState& s) { return s.step_brush_size(+1); });
  add("paint_opacity_down", "不透明度を下げる", "ブラシの不透明度を10%下げる", "ctrl+[", "canvas", [](PaintEditorState& s) { return s.step_brush_opacity(-1); });
  add("paint_opacity_up", "不透明度を上げる", "ブラシの不透明度を10%上げる", "ctrl+]", "canvas", [](PaintEditorState& s) { return s.step_brush_opacity(+1); });

  add("paint_swap_color", "メイン/サブカラー切替", "描画色をメインカラーとサブカラーで切り替える", "x", "canvas", [](PaintEditorState& s) {
    s.swap_color();
    return true;
  });
  add("paint_transparent_color", "透明色切替", "描画色の透明色を切り替える", "c", "canvas", [](PaintEditorState& s) {
    s.toggle_transparent();
    return true;
  });
}

} // namespace detail
} // namespace mu
