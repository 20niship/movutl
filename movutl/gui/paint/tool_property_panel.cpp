#include <IconsFontAwesome6.h>
#include <algorithm>
#include <cmath>
#include <movutl/gui/paint/palettes.hpp>
#include <movutl/gui/paint/subtool_detail_panel.hpp>
#include <movutl/gui/widgets.hpp>
#include <movutl/gui/workspace_presets.hpp>
#include <movutl/paint/tools/crop_tool.hpp>
#include <movutl/paint/tools/fill_tool.hpp>
#include <movutl/paint/tools/select_tool.hpp>

namespace mu {
namespace {

// 0〜1の値を%で編集する
bool percent_slider(float* v, int min, int max) {
  int p = (int)std::lround(*v * 100.0f);
  if(!ImGui::SliderInt("##v", &p, min, max, "%d%%", ImGuiSliderFlags_AlwaysClamp)) return false;
  *v = p / 100.0f;
  return true;
}

// 設定項目の並び。縦長のパレットは「ラベル左・値右」の表、横長(オプションバー)は横に並べて折り返す
struct Rows {
  bool wide;
  bool first = true;
  template <class F> void operator()(const char* label, F&& widget) {
    ImGui::PushID(label);
    if(wide) {
      const float w = 110.0f;
      if(!first) flow_same_line(ImGui::CalcTextSize(label).x + ImGui::GetStyle().ItemSpacing.x + w);
      ImGui::AlignTextToFramePadding();
      ImGui::TextUnformatted(label);
      ImGui::SameLine();
      ImGui::SetNextItemWidth(w);
    } else {
      wd_row(label);
    }
    first = false;
    widget();
    ImGui::PopID();
  }
};

void int_input(int* v, int min, int max) {
  if(ImGui::InputInt("##v", v, 1, 10)) *v = std::clamp(*v, min, max);
}

// 塗りつぶしと自動選択で共通の、領域の選び方
void region_rows(Rows& row, RegionOptions& o) {
  row("色の誤差", [&] { int_input(&o.tolerance, 0, 255); });
  row("隙間閉じ", [&] {
    int_input(&o.close_gap, 0, 100);
    ImGui::SetItemTooltip("この幅(px)程度までの線の切れ目から漏れないようにする");
  });
  row("領域拡縮", [&] {
    int_input(&o.expand, -100, 100);
    ImGui::SetItemTooltip("選んだ領域を広げる(正)/縮める(負) px");
  });
  row("隣接ピクセルのみ", [&] { ImGui::Checkbox("##v", &o.contiguous); });
  row("参照", [&] {
    constexpr const char* kNames[] = {"編集レイヤー", "参照レイヤー", "すべてのレイヤー"}; // LayerRefの順
    int i                          = (int)o.refer;
    if(ImGui::Combo("##v", &i, kNames, 3)) o.refer = (LayerRef)i;
  });
}

void select_rows(Rows& row, PaintEditorState& st) {
  row("作成方法", [&] {
    constexpr const char* kNames[] = {"新規選択", "追加選択", "部分解除", "選択中を選択"}; // SelectOpの順
    int i                          = (int)st.select_op;
    if(ImGui::Combo("##v", &i, kNames, 4)) st.select_op = (SelectOp)i;
    ImGui::SetItemTooltip("Shift: 追加選択 / Alt: 部分解除 / Shift+Alt: 選択中を選択");
  });
}

void select_buttons(PaintEditorState& st) {
  if(ImGui::Button("すべて選択")) st.select_all();
  flow_same_line(ImGui::CalcTextSize("反転").x + ImGui::GetStyle().FramePadding.x * 2);
  ImGui::BeginDisabled(!st.doc() || !st.doc()->selection());
  if(ImGui::Button("反転")) st.invert_selection();
  flow_same_line(ImGui::CalcTextSize("選択解除").x + ImGui::GetStyle().FramePadding.x * 2);
  if(ImGui::Button("選択解除")) st.deselect();
  ImGui::EndDisabled();
}

constexpr float kDegree = 180.0f / 3.14159265f;

// 変形の数値入力。操作中は速い表示にして、離した時に滑らかにする
void transform_rows(Rows& row, PaintDocument& d, bool& keep_ratio) {
  PaintTransform t = d.transform();
  bool changed     = false;
  bool finished    = false;
  const auto drag  = [&](const char* label, float* v, float speed, const char* fmt) {
    row(label, [&] {
      changed |= ImGui::DragFloat("##v", v, speed, 0.0f, 0.0f, fmt);
      finished |= ImGui::IsItemDeactivatedAfterEdit();
      ImGui::SetItemTooltip("ドラッグで増減、ダブルクリックで数値入力");
    });
  };
  const float old_x = t.sx * 100.0f, old_y = t.sy * 100.0f, old_degree = t.angle * kDegree;
  float sx = old_x, sy = old_y, degree = old_degree;
  drag("位置 X", &t.dx, 1.0f, "%.0f px");
  drag("位置 Y", &t.dy, 1.0f, "%.0f px");
  drag("拡大率 横", &sx, 0.5f, "%.1f%%");
  drag("拡大率 縦", &sy, 0.5f, "%.1f%%");
  drag("回転角", &degree, 0.5f, "%.1f°");
  row("縦横比固定", [&] { ImGui::Checkbox("##v", &keep_ratio); });
  // 触っていない値は単位の変換を通さない(誤差で値が動かないように)
  if(sx != old_x) {
    if(keep_ratio && old_x != 0.0f) t.sy *= sx / old_x;
    t.sx = sx / 100.0f;
  }
  if(sy != old_y) {
    if(keep_ratio && old_y != 0.0f) t.sx *= sy / old_y;
    t.sy = sy / 100.0f;
  }
  if(degree != old_degree) t.angle = degree / kDegree;
  row("反転", [&] {
    if(ImGui::Button("左右")) {
      t.sx    = -t.sx;
      changed = finished = true;
    }
    ImGui::SameLine();
    if(ImGui::Button("上下")) {
      t.sy    = -t.sy;
      changed = finished = true;
    }
  });
  if(changed)
    d.set_transform(t, finished);
  else if(finished)
    d.set_transform(d.transform(), true);
}

// 切り抜きの枠の数値と比率、確定と中止
void crop_rows(Rows& row, PaintEditorState& st, CropTool& crop) {
  PaintDocument& d = *st.doc();
  row("比率", [&] {
    constexpr const char* kNames[] = {"指定なし", "元の比率", "1 : 1", "4 : 3", "3 : 2", "16 : 9"};
    constexpr float kRatios[]      = {0, -1, 1, 4.0f / 3, 1.5f, 16.0f / 9};
    int i                          = (int)(std::find(std::begin(kRatios), std::end(kRatios), crop.ratio) - std::begin(kRatios));
    if(ImGui::Combo("##v", &i, kNames, 6)) {
      crop.ratio = kRatios[i];
      crop.apply_ratio(d);
    }
  });
  PaintRect r      = crop.box(d);
  bool changed     = false;
  const auto input = [&](const char* label, int* v, int min) {
    row(label, [&] {
      if(ImGui::InputInt("##v", v, 1, 10)) {
        *v      = std::clamp(*v, min, PaintEditorState::kMaxCanvasSize);
        changed = true;
      }
    });
  };
  input("X", &r.x, -PaintEditorState::kMaxCanvasSize);
  input("Y", &r.y, -PaintEditorState::kMaxCanvasSize);
  input("幅", &r.w, 1);
  input("高さ", &r.h, 1);
  if(changed) crop.set_box(d, r);
}

// ブラシを使わないツールの設定
void other_tool(PaintEditorState& st, bool wide, bool& keep_ratio) {
  Tool& tool = st.tools.active();
  Rows row{wide};
  ImGui::AlignTextToFramePadding();
  ImGui::TextUnformatted(tool.name.c_str());
  if(wide) ImGui::SameLine();
  auto* fill           = dynamic_cast<FillTool*>(&tool);
  auto* wand           = dynamic_cast<WandTool*>(&tool);
  auto* select         = dynamic_cast<SelectTool*>(&tool);
  PaintDocument* doc   = st.doc();
  const bool transform = tool.id == "transform";
  auto* crop           = dynamic_cast<CropTool*>(&tool);
  if(fill || wand || select || (crop && doc) || (transform && doc && doc->transforming())) {
    if(wide || wd_table_begin("##props")) {
      if(wand || select) select_rows(row, st);
      if(fill) {
        region_rows(row, fill->options);
        row("不透明度", [&] { percent_slider(&fill->options.opacity, 1, 100); });
      }
      if(wand) region_rows(row, wand->options);
      if(transform) transform_rows(row, *doc, keep_ratio);
      if(crop) crop_rows(row, st, *crop);
      if(!wide) wd_table_end();
    }
  }
  if(wand || select) {
    if(wide) flow_same_line(260);
    select_buttons(st);
  } else if(transform) {
    if(wide) flow_same_line(200);
    if(doc && doc->transforming()) {
      if(ImGui::Button(ICON_FA_CHECK " 確定")) st.commit_transform();
      ImGui::SetItemTooltip("Enter");
      ImGui::SameLine();
      if(ImGui::Button(ICON_FA_XMARK " 中止")) st.cancel_transform();
      ImGui::SetItemTooltip("Esc");
    } else {
      if(ImGui::Button("変形を開始")) st.begin_transform();
      ImGui::SetItemTooltip("Ctrl+T");
    }
  } else if(crop) {
    if(wide) flow_same_line(200);
    ImGui::BeginDisabled(!doc || !crop->pending(*doc));
    if(ImGui::Button(ICON_FA_CHECK " 確定")) st.commit_crop();
    ImGui::SetItemTooltip("Enter");
    ImGui::SameLine();
    if(ImGui::Button(ICON_FA_XMARK " 中止")) st.cancel_crop();
    ImGui::SetItemTooltip("Esc");
    ImGui::EndDisabled();
    if(!wide) ImGui::TextWrapped("キャンバスをドラッグして残す範囲を指定します。枠の角と辺で調整できます");
  } else if(tool.id == "move_layer") {
    ImGui::TextWrapped("ドラッグでレイヤー(選択範囲があればその中)を移動します");
  } else if(tool.id == "eyedropper") {
    ImGui::TextWrapped("クリックした所の色を描画色にします");
  }
}

} // namespace

void ToolPropertyPanel::Update() {
  if(!ImGui::Begin(paint_window_title("tool_prop").c_str(), &open)) {
    ImGui::End();
    return;
  }
  BrushPreset* p = paint_editor().preset();
  if(!p) {
    const ImVec2 size      = ImGui::GetContentRegionAvail();
    static bool keep_ratio = false;
    other_tool(paint_editor(), size.x > size.y * 3.0f, keep_ratio);
    ImGui::End();
    return;
  }
  const ImVec2 area  = ImGui::GetContentRegionAvail();
  const float footer = ImGui::GetFrameHeightWithSpacing();
  Rows row{area.x > area.y * 3.0f};

  // 縦長のパレットでは下端のボタン列を常に見せ、設定項目だけをスクロールする
  if(!row.wide) ImGui::BeginChild("##body", ImVec2(0, -footer));
  ImGui::AlignTextToFramePadding();
  ImGui::TextUnformatted(p->name.c_str());
  if(row.wide) ImGui::SameLine();

  if(row.wide || wd_table_begin("##props")) {
    tool_property_items(*p, row); // 項目はサブツール詳細の「ツールプロパティに表示」で選ぶ
    if(!row.wide) wd_table_end();
  }

  const float button = ImGui::GetFrameHeight() * 1.3f;
  const float width  = button * 3 + ImGui::GetStyle().ItemSpacing.x * 2;
  if(row.wide) {
    flow_same_line(width);
  } else {
    ImGui::EndChild();
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + std::max(0.0f, ImGui::GetContentRegionAvail().x - width)); // 右寄せ
  }
  if(ImGui::Button(ICON_FA_ROTATE_LEFT "##reset", ImVec2(button, 0))) p->reset();
  ImGui::SetItemTooltip("初期設定に戻す");
  ImGui::SameLine();
  if(ImGui::Button(ICON_FA_FLOPPY_DISK "##register", ImVec2(button, 0))) ImGui::OpenPopup("初期設定に登録##confirm");
  ImGui::SetItemTooltip("初期設定に登録");
  ImGui::SameLine();
  if(ImGui::Button(ICON_FA_WRENCH "##detail", ImVec2(button, 0)))
    for(auto& panel : GUIManager::Get()->panels)
      if(panel->window_name == "###brush_detail") panel->open = true;
  ImGui::SetItemTooltip("サブツール詳細を開く");
  // 登録すると以前の初期設定は失われるので確認する
  if(ImGui::BeginPopupModal("初期設定に登録##confirm", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
    ImGui::Text("現在の設定を「%s」の初期設定にします。", p->name.c_str());
    if(ImGui::Button("登録")) {
      p->initial = p->current;
      ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    if(ImGui::Button("キャンセル") || ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
  }
  ImGui::End();
}

} // namespace mu
