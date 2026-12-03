#include <IconsFontAwesome6.h>
#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdio>
#include <functional>
#include <movutl/gui/paint/adjust_panel.hpp>
#include <movutl/gui/paint/palettes.hpp>
#include <movutl/gui/widgets.hpp>
#include <movutl/gui/workspace_presets.hpp>

namespace mu {
namespace {

// 並びはクリスタの合成モードに合わせる
constexpr std::pair<BlendType, const char*> kBlends[] = {
  {Blend_Alpha, "通常"}, {Blend_Darken, "比較(暗)"}, {Blend_Mul, "乗算"}, {Blend_Sub, "減算"}, {Blend_Lighten, "比較(明)"}, {Blend_Screen, "スクリーン"}, {Blend_Add, "加算"}, {Blend_Overlay, "オーバーレイ"}, {Blend_HardLight, "ハードライト"}, {Blend_Div, "除算"},
};
constexpr const char* kKindNames[] = {"ラスターレイヤー", "レイヤーフォルダー", "用紙", "アニメーションフォルダー", "色調補正レイヤー"}; // LayerKindの順
constexpr int kThumbRows           = 20;

const char* blend_name(BlendType b) {
  for(const auto& [type, name] : kBlends)
    if(type == b) return name;
  return "通常";
}

int percent(float v) { return (int)std::lround(v * 100.0f); }

bool alive(const std::optional<LayerTarget>& t, const PaintDocument& d) { return t && t->doc.lock() == d.handle().lock() && d.find(t->id); }

// 選ばれたらtrueを返してoutに入れる
bool blend_combo(BlendType current, BlendType& out) {
  bool changed = false;
  if(ImGui::BeginCombo("##blend", blend_name(current), ImGuiComboFlags_HeightLargest)) {
    for(const auto& [type, name] : kBlends)
      if(ImGui::Selectable(name, current == type)) {
        out     = type;
        changed = true;
      }
    ImGui::EndCombo();
  }
  ImGui::SetItemTooltip("合成モード");
  return changed;
}

// 横に並べて、入り切らなければ折り返すアイコンボタン。onは押し込まれた表示
bool icon_button(const char* label, const char* tip, bool enabled = true, bool on = false, bool first = false) {
  const float w = ImGui::GetFrameHeight() * 1.25f;
  if(!first) flow_same_line(w);
  ImGui::BeginDisabled(!enabled);
  if(on) ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_CheckMark));
  const bool pressed = ImGui::Button(label, ImVec2(w, 0));
  if(on) ImGui::PopStyleColor();
  ImGui::SetItemTooltip("%s", tip);
  ImGui::EndDisabled();
  return pressed;
}

// レイヤーidに今できる操作(描画中/変形中は構成を変えられない)
struct LayerOps {
  bool edit, remove, merge, add_mask, mask, apply_mask, up, down;
};
LayerOps ops_of(const PaintDocument& d, LayerId id) {
  const auto pos        = *d.locate(id);
  const auto& siblings  = d.find(pos.parent)->children;
  const PaintLayer& L   = siblings[pos.index];
  const bool edit       = !d.busy();
  const bool mergeable  = d.can_merge_down(id);
  const bool removable  = pos.parent != kRootLayer || siblings.size() > 1;
  const bool applicable = L.mask && L.kind == LayerKind::Raster;
  return {edit, edit && removable, edit && mergeable, edit && !L.mask, edit && L.mask.has_value(), edit && applicable, edit && pos.index + 1 < (int)siblings.size(), edit && pos.index > 0};
}

void add_mask(PaintEditorState& st) {
  if(st.add_mask()) st.edit_mask = true; // 作ったマスクを続けて描けるようにする
}
void remove_mask(PaintEditorState& st) {
  if(st.remove_mask()) st.edit_mask = false;
}
void apply_mask(PaintEditorState& st) {
  if(st.apply_mask()) st.edit_mask = false;
}
void toggle_prop(PaintEditorState& st, LayerId id, bool LayerProps::* member) {
  const PaintLayer* L = st.doc()->find(id);
  if(!L) return;
  LayerProps p = *L;
  p.*member    = !(p.*member);
  st.set_layer_props(id, p);
}

// 右クリックメニュー。選ばれた操作は一覧を描き終えてから実行する
void layer_menu(PaintEditorState& st, LayerId id, std::function<void()>& action, bool& rename) {
  const PaintDocument& d = *st.doc();
  const PaintLayer& L    = *d.find(id);
  const LayerOps can     = ops_of(d, id);
  const auto item        = [&](const char* label, const char* key, bool enabled, void (*fn)(PaintEditorState&)) {
    if(ImGui::MenuItem(label, key, false, enabled))
      action = [&st, id, fn] {
        st.set_active_layer(id);
        fn(st);
      };
  };
  const auto check = [&](const char* label, bool LayerProps::* member) {
    if(ImGui::MenuItem(label, nullptr, L.*member)) action = [&st, id, member] { toggle_prop(st, id, member); };
  };
  item("新規ラスターレイヤー", "Ctrl+Shift+N", can.edit, [](PaintEditorState& s) { s.add_layer(); });
  item("新規レイヤーフォルダー", nullptr, can.edit, [](PaintEditorState& s) { s.add_layer(LayerKind::Folder); });
  item("新規用紙レイヤー", nullptr, can.edit, [](PaintEditorState& s) { s.add_layer(LayerKind::Paper); });
  if(ImGui::BeginMenu("新規色調補正レイヤー", can.edit)) {
    if(AdjustType type; adjustment_menu_items(type))
      action = [&st, id, type] {
        st.set_active_layer(id);
        st.add_adjustment(type);
      };
    ImGui::EndMenu();
  }
  ImGui::Separator();
  item("レイヤーを複製", nullptr, can.edit, [](PaintEditorState& s) { s.duplicate_layer(); });
  item("下のレイヤーに結合", "Ctrl+E", can.merge, [](PaintEditorState& s) { s.merge_down(); });
  item("レイヤーを削除", nullptr, can.remove, [](PaintEditorState& s) { s.remove_layer(); });
  if(ImGui::MenuItem("名前を変更")) rename = true;
  ImGui::Separator();
  check("下のレイヤーでクリッピング", &LayerProps::clipping);
  check("参照レイヤーに設定", &LayerProps::reference);
  check("下描きレイヤーに設定", &LayerProps::draft);
  check("透明ピクセルをロック", &LayerProps::lock_alpha);
  ImGui::Separator();
  item("レイヤーマスクを作成", nullptr, can.add_mask, add_mask);
  item("マスクをレイヤーに適用", nullptr, can.apply_mask, apply_mask);
  item("レイヤーマスクを削除", nullptr, can.mask, remove_mask);
  if(L.mask) {
    check("マスクを有効", &LayerProps::mask_enabled);
    if(ImGui::MenuItem("マスクを編集", nullptr, st.edit_mask && st.active_layer() == id))
      action = [&st, id] {
        const bool on = !(st.edit_mask && st.active_layer() == id);
        st.set_active_layer(id);
        st.edit_mask = on;
      };
  }
}

// マスの色をmin〜min+sizeに敷く(0のマスは下地のまま)
void draw_cells(ImDrawList* dl, ImVec2 min, ImVec2 size, int w, int h, const std::vector<ImU32>& cells, ImU32 background) {
  const ImVec2 max(min.x + size.x, min.y + size.y);
  dl->AddRectFilled(min, max, background);
  const float cw = size.x / w, ch = size.y / h;
  for(int y = 0; y < h; y++)
    for(int x = 0; x < w; x++)
      if(const ImU32 c = cells[(size_t)y * w + x]) dl->AddRectFilled(ImVec2(min.x + x * cw, min.y + y * ch), ImVec2(min.x + (x + 1) * cw, min.y + (y + 1) * ch), c);
}

} // namespace

// ---- ドラッグ中の属性変更 ----
void LayerLiveEdit::preview(PaintDocument& d, LayerId id, const LayerProps& p) {
  if(!alive(target_, d) || target_->id != id) {
    commit();
    target_ = LayerTarget{d.handle(), id};
    before_ = *d.find(id);
  }
  const auto guard                      = d.lock();
  static_cast<LayerProps&>(*d.find(id)) = p;
  d.mark_changed();
}

void LayerLiveEdit::commit() {
  if(!target_) return;
  auto& st = paint_editor();
  if(PaintDocument* d = st.doc(); d && alive(target_, *d)) {
    const auto guard       = d->lock();
    LayerProps& cur        = *d->find(target_->id);
    const LayerProps after = cur;
    cur                    = before_;
    d->mark_changed();
    st.set_layer_props(target_->id, after);
  }
  target_.reset();
}

// ponytail: 縮小画像はマスの塗り(矩形)で描き、画素は3つおきに拾う。レイヤーが多くて重ければテクスチャにして変わった所だけ作り直す
const LayerPanel::Thumb& LayerPanel::thumbnail(const PaintDocument& d, const PaintLayer& L) {
  const auto [it, added] = thumbs_.try_emplace(L.id);
  Thumb& t               = it->second;
  if(!added) return t;
  const int W = d.width(), H = d.height();
  t.h                 = kThumbRows;
  t.w                 = std::clamp((int)std::lround((double)kThumbRows * W / H), 4, kThumbRows * 2);
  constexpr int kStep = 3, T = TiledImage::kTile;
  const float samples = std::max(1.0f, (float)W / t.w / kStep * ((float)H / t.h / kStep)); // 1マスで拾う画素の数
  struct Sum {
    float r = 0, g = 0, b = 0, a = 0;
  };
  const auto accumulate = [&](const TiledImage& img) {
    std::vector<Sum> sum((size_t)t.w * t.h);
    for(const auto& [k, tile] : img.tiles()) {
      const int ox = TiledImage::key_tx(k) * T, oy = TiledImage::key_ty(k) * T;
      for(int y = 0; y < T && oy + y < H; y += kStep)
        for(int x = 0; x < T && ox + x < W; x += kStep) {
          const Vec4b& p = tile(x, y);
          if(!p[3]) continue;
          Sum& s = sum[(size_t)((oy + y) * t.h / H) * t.w + (ox + x) * t.w / W];
          s.r += (float)p[0] * p[3];
          s.g += (float)p[1] * p[3];
          s.b += (float)p[2] * p[3];
          s.a += p[3];
        }
    }
    return sum;
  };
  if(L.kind == LayerKind::Raster) {
    t.image.assign((size_t)t.w * t.h, 0);
    const auto sum = accumulate(L.img);
    for(size_t i = 0; i < sum.size(); i++) {
      const Sum& s = sum[i];
      if(s.a <= 0) continue;
      const int a = (int)std::min(255.0f, s.a / samples * 4.0f); // 細い線も見えるように濃くする
      t.image[i]  = IM_COL32((int)(s.r / s.a), (int)(s.g / s.a), (int)(s.b / s.a), a);
    }
  }
  if(L.mask) {
    t.mask.assign((size_t)t.w * t.h, 0);
    const auto sum = accumulate(*L.mask);
    for(size_t i = 0; i < sum.size(); i++) {
      const int v = 255 - (int)std::min(255.0f, sum[i].a / samples); // 白が見える所、黒が隠す所
      if(v < 255) t.mask[i] = IM_COL32(v, v, v, 255);
    }
  }
  return t;
}

void LayerPanel::Update() {
  if(!ImGui::Begin(paint_window_title("layers").c_str(), &open)) {
    ImGui::End();
    return;
  }
  if(!ImGui::IsAnyItemActive()) live_.commit();
  auto& st           = paint_editor();
  PaintDocument* doc = st.doc();
  if(!doc || doc->root.children.empty()) {
    ImGui::TextDisabled("キャンバスがありません");
    ImGui::End();
    return;
  }
  const LayerId active = st.active_layer();
  const bool new_doc   = shown_active_.doc.lock() != doc->handle().lock();
  if(new_doc) {
    closed_.clear();
    thumbs_.clear();
  }
  if(new_doc || shown_active_.id != active) {
    for(auto p = doc->locate(active); p; p = doc->locate(p->parent)) closed_.erase(p->parent);
    shown_active_ = {doc->handle(), active};
  }
  // 描いている間は作り直さない(終わってから1回)
  if(doc->revision() != thumbs_revision_ && !doc->busy() && !ImGui::IsAnyMouseDown()) {
    thumbs_.clear();
    thumbs_revision_ = doc->revision();
  }
  std::function<void()> action; // 構成が変わる操作は一覧を描き終えてから実行する
  const PaintLayer& current = *doc->find(active);
  const LayerOps can        = ops_of(*doc, active);

  // 合成モードと不透明度
  {
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.45f);
    BlendType blend;
    if(blend_combo(current.blend, blend)) {
      LayerProps p = current;
      p.blend      = blend;
      st.set_layer_props(active, p);
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(-FLT_MIN);
    int opacity = percent(current.opacity);
    if(ImGui::SliderInt("##opacity", &opacity, 0, 100, "不透明度 %d", ImGuiSliderFlags_AlwaysClamp)) {
      LayerProps p = current;
      p.opacity    = opacity / 100.0f;
      live_.preview(*doc, active, p);
    }
  }

  // レイヤーの設定
  if(icon_button(ICON_FA_ARROW_TURN_DOWN "##clipping", "下のレイヤーでクリッピング", true, current.clipping, true)) toggle_prop(st, active, &LayerProps::clipping);
  if(icon_button(ICON_FA_LIGHTBULB "##reference", "参照レイヤーに設定", true, current.reference)) toggle_prop(st, active, &LayerProps::reference);
  if(icon_button(ICON_FA_PEN_RULER "##draft", "下描きレイヤーに設定", true, current.draft)) toggle_prop(st, active, &LayerProps::draft);
  if(icon_button(ICON_FA_LOCK "##lock_alpha", "透明ピクセルをロック", true, current.lock_alpha)) toggle_prop(st, active, &LayerProps::lock_alpha);

  // レイヤーの操作
  if(icon_button(ICON_FA_FILE_CIRCLE_PLUS "##add", "新規ラスターレイヤー", can.edit, false, true)) action = [&] { st.add_layer(); };
  if(icon_button(ICON_FA_FOLDER_PLUS "##folder", "新規レイヤーフォルダー", can.edit)) action = [&] { st.add_layer(LayerKind::Folder); };
  if(icon_button(ICON_FA_CIRCLE_HALF_STROKE "##adjust", "新規色調補正レイヤー", can.edit)) ImGui::OpenPopup("##adjust_menu");
  if(ImGui::BeginPopup("##adjust_menu")) {
    if(AdjustType type; adjustment_menu_items(type)) action = [&st, type] { st.add_adjustment(type); };
    ImGui::EndPopup();
  }
  if(icon_button(ICON_FA_CLONE "##duplicate", "レイヤーを複製", can.edit)) action = [&] { st.duplicate_layer(); };
  if(icon_button(ICON_FA_ARROWS_DOWN_TO_LINE "##merge", "下のレイヤーに結合", can.merge)) action = [&] { st.merge_down(); };
  if(icon_button(ICON_FA_MASK "##mask_add", "レイヤーマスクを作成(選択範囲があればその外を隠す)", can.add_mask)) action = [&] { add_mask(st); };
  if(icon_button(ICON_FA_STAMP "##mask_apply", "マスクをレイヤーに適用", can.apply_mask)) action = [&] { apply_mask(st); };
  if(icon_button(ICON_FA_SQUARE_XMARK "##mask_remove", "レイヤーマスクを削除", can.mask)) action = [&] { remove_mask(st); };
  if(icon_button(ICON_FA_ARROW_UP "##up", "レイヤーを上へ", can.up)) action = [&] { st.shift_layer(+1); };
  if(icon_button(ICON_FA_ARROW_DOWN "##down", "レイヤーを下へ", can.down)) action = [&] { st.shift_layer(-1); };
  if(icon_button(ICON_FA_TRASH_CAN "##remove", "レイヤーを削除", can.remove)) action = [&] { st.remove_layer(); };

  if(ImGui::BeginChild("##list", ImVec2(0, 0), ImGuiChildFlags_Borders)) {
    const float row_h = ImGui::GetTextLineHeight() * 2 + 6;
    const float box_h = row_h - 6, box_w = box_h * 1.2f; // 狭いパレットでも名前が読める大きさ
    const float aspect = (float)doc->width() / doc->height();
    const ImVec2 thumb = aspect > 1.2f ? ImVec2(box_w, box_w / aspect) : ImVec2(box_h * aspect, box_h);
    int hidden         = INT_MAX;          // この深さより下は閉じたフォルダーの中
    for(const LayerRow& r : doc->rows()) { // 上のレイヤーから
      const LayerId id = r.id;
      const int depth  = r.depth;
      if(depth > hidden) continue;
      const PaintLayer& layer = *doc->find(id);
      const bool folder       = layer.is_folder();
      const bool closed       = folder && closed_.count(id);
      hidden                  = closed ? depth : INT_MAX;
      ImGui::PushID((int)id);
      if(ImGui::Button(layer.visible ? ICON_FA_EYE "##visible" : "##visible", ImVec2(ImGui::GetFrameHeight(), row_h))) toggle_prop(st, id, &LayerProps::visible);
      ImGui::SetItemTooltip(layer.visible ? "レイヤーを非表示" : "レイヤーを表示");
      ImGui::SameLine(0, 4 + depth * ImGui::GetFontSize());
      if(folder) {
        ImGui::PushStyleColor(ImGuiCol_Button, IM_COL32(0, 0, 0, 0));
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(0, 0));
        if(ImGui::Button(closed ? ICON_FA_CHEVRON_RIGHT "##open" : ICON_FA_CHEVRON_DOWN "##open", ImVec2(ImGui::GetFontSize() * 1.1f, row_h))) {
          if(closed)
            closed_.erase(id);
          else
            closed_.insert(id);
        }
        ImGui::PopStyleVar();
        ImGui::PopStyleColor();
        ImGui::SetItemTooltip(closed ? "フォルダーを開く" : "フォルダーを閉じる");
        ImGui::SameLine(0, 2);
      }
      if(alive(rename_, *doc) && rename_->id == id) {
        if(focus_rename_) ImGui::SetKeyboardFocusHere();
        ImGui::SetNextItemWidth(-FLT_MIN);
        ImGui::InputText("##name", name_, sizeof(name_), ImGuiInputTextFlags_AutoSelectAll);
        // Enter・他の場所のクリックで確定、Escは元の名前に戻るので変化なしになる
        const bool done = ImGui::IsItemDeactivated();
        if(done && ImGui::IsItemDeactivatedAfterEdit() && name_[0]) {
          LayerProps p = layer;
          p.name       = name_;
          st.set_layer_props(id, p);
        }
        if(done) rename_.reset();
        focus_rename_ = false;
        ImGui::PopID();
        continue;
      }
      const auto start_rename = [&] {
        rename_ = LayerTarget{doc->handle(), id};
        std::snprintf(name_, sizeof(name_), "%s", layer.name.c_str());
        focus_rename_ = true;
      };
      const ImVec2 pos     = ImGui::GetCursorScreenPos();
      const float w        = ImGui::GetContentRegionAvail().x;
      const bool selected  = id == st.active_layer();
      const bool clicked   = ImGui::Selectable("##row", selected, ImGuiSelectableFlags_AllowDoubleClick, ImVec2(0, row_h));
      const float image_x  = pos.x + (layer.clipping ? 8.0f : 2.0f);
      const float mask_x   = image_x + box_w + 4;
      const float text_x   = (layer.mask ? mask_x : image_x) + box_w + 4;
      const float mouse_x  = ImGui::GetIO().MousePos.x;
      const bool over_mask = layer.mask && mouse_x >= mask_x && mouse_x < mask_x + box_w;
      if(clicked) {
        if(over_mask && ImGui::GetIO().KeyShift) {
          action = [&st, id] { toggle_prop(st, id, &LayerProps::mask_enabled); };
        } else {
          st.set_active_layer(id);
          st.edit_mask = over_mask;
          if(ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left) && mouse_x >= text_x) start_rename();
        }
      }
      if(over_mask && ImGui::IsItemHovered()) ImGui::SetTooltip("レイヤーマスク(クリックで編集、Shift+クリックで有効/無効)");
      if(ImGui::BeginDragDropSource()) {
        ImGui::SetDragDropPayload("PAINT_LAYER", &id, sizeof(id));
        ImGui::TextUnformatted(layer.name.c_str());
        ImGui::EndDragDropSource();
      }
      if(ImGui::BeginDragDropTarget()) {
        if(const auto* payload = ImGui::AcceptDragDropPayload("PAINT_LAYER", ImGuiDragDropFlags_AcceptBeforeDelivery | ImGuiDragDropFlags_AcceptNoDrawDefaultRect)) {
          const LayerId from = *static_cast<const LayerId*>(payload->Data);
          const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
          const float f = (ImGui::GetIO().MousePos.y - a.y) / std::max(1.0f, b.y - a.y);
          // フォルダーは中央に落とすと中へ。開いて中身がある時は、下の端も中(一番上)にする
          DropZone zone = f < 0.5f ? DropZone::Above : DropZone::Below;
          if(folder) zone = f < 0.25f ? DropZone::Above : (f > 0.75f && (closed || layer.children.empty())) ? DropZone::Below : DropZone::Into;
          auto* dl          = ImGui::GetWindowDrawList();
          const ImU32 color = ImGui::GetColorU32(ImGuiCol_DragDropTarget);
          if(zone == DropZone::Into)
            dl->AddRect(a, b, color, 0.0f, 0, 2.0f);
          else
            dl->AddLine(ImVec2(a.x, zone == DropZone::Above ? a.y : b.y), ImVec2(b.x, zone == DropZone::Above ? a.y : b.y), color, 3.0f);
          if(payload->IsDelivery())
            action = [this, &st, from, id, zone] {
              if(st.move_layer_to(from, id, zone) && zone == DropZone::Into) closed_.erase(id);
            };
        }
        ImGui::EndDragDropTarget();
      }
      if(ImGui::BeginPopupContextItem("##menu")) {
        if(ImGui::IsWindowAppearing()) st.set_active_layer(id);
        bool rename = false;
        layer_menu(st, id, action, rename);
        if(rename) start_rename();
        ImGui::EndPopup();
      }
      if(!ImGui::IsItemVisible()) { // 見えていない行は縮小画像を作らない
        ImGui::PopID();
        continue;
      }
      auto* dl             = ImGui::GetWindowDrawList();
      const ImU32 text     = ImGui::GetColorU32(ImGuiCol_Text);
      const ImU32 disabled = ImGui::GetColorU32(ImGuiCol_TextDisabled);
      const float thumb_y  = pos.y + (row_h - thumb.y) * 0.5f;
      if(layer.clipping) dl->AddRectFilled(ImVec2(pos.x, pos.y + 1), ImVec2(pos.x + 4, pos.y + row_h - 1), IM_COL32(230, 60, 70, 255));
      const ImVec2 image_min(image_x + (box_w - thumb.x) * 0.5f, thumb_y), mask_min(mask_x + (box_w - thumb.x) * 0.5f, thumb_y);
      if(folder) {
        const char* icon  = layer.kind == LayerKind::AnimationFolder ? ICON_FA_FILM : closed ? ICON_FA_FOLDER : ICON_FA_FOLDER_OPEN;
        const ImVec2 size = ImGui::CalcTextSize(icon);
        dl->AddText(ImVec2(image_x + (box_w - size.x) * 0.5f, pos.y + (row_h - size.y) * 0.5f), text, icon);
      } else if(layer.kind == LayerKind::Adjustment) {
        const ImVec2 size = ImGui::CalcTextSize(ICON_FA_CIRCLE_HALF_STROKE);
        dl->AddText(ImVec2(image_x + (box_w - size.x) * 0.5f, pos.y + (row_h - size.y) * 0.5f), text, ICON_FA_CIRCLE_HALF_STROKE);
      } else if(layer.kind == LayerKind::Paper) {
        dl->AddRectFilled(image_min, ImVec2(image_min.x + thumb.x, image_min.y + thumb.y), IM_COL32(layer.color[0], layer.color[1], layer.color[2], 255));
      } else if(const Thumb& t = thumbnail(*doc, layer); !t.image.empty()) {
        draw_cells(dl, image_min, thumb, t.w, t.h, t.image, IM_COL32_WHITE);
      }
      if(layer.mask) {
        const Thumb& t = thumbnail(*doc, layer);
        if(!t.mask.empty()) draw_cells(dl, mask_min, thumb, t.w, t.h, t.mask, IM_COL32_WHITE);
        if(!layer.mask_enabled) {
          const ImVec2 max(mask_min.x + thumb.x, mask_min.y + thumb.y);
          dl->AddLine(mask_min, max, IM_COL32(230, 60, 70, 255), 2.0f);
          dl->AddLine(ImVec2(mask_min.x, max.y), ImVec2(max.x, mask_min.y), IM_COL32(230, 60, 70, 255), 2.0f);
        }
        if(selected) { // 描き込む側を枠で示す
          const ImVec2 m = st.editing_mask() ? mask_min : image_min;
          dl->AddRect(ImVec2(m.x - 2, m.y - 2), ImVec2(m.x + thumb.x + 2, m.y + thumb.y + 2), IM_COL32(255, 200, 40, 255), 0.0f, 0, 2.0f);
        }
      }
      // 1行目は不透明度と合成モードと設定の印、2行目は名前。右端で切る
      char info[64];
      std::snprintf(info, sizeof(info), "%d%% %s", percent(layer.opacity), blend_name(layer.blend));
      std::string line = info;
      if(layer.lock_alpha) line += "  " ICON_FA_LOCK;
      if(layer.reference) line += "  " ICON_FA_LIGHTBULB;
      if(layer.draft) line += "  " ICON_FA_PEN_RULER;
      const ImVec4 clip(text_x, pos.y, pos.x + w, pos.y + row_h);
      dl->AddText(nullptr, 0.0f, ImVec2(text_x, pos.y + 2), disabled, line.c_str(), nullptr, 0.0f, &clip);
      dl->AddText(nullptr, 0.0f, ImVec2(text_x, pos.y + 4 + ImGui::GetTextLineHeight()), layer.visible ? text : disabled, layer.name.c_str(), nullptr, 0.0f, &clip);
      ImGui::PopID();
    }
    // 一覧の下の余白に落とすと一番下へ(フォルダーの外へ出せる)
    const ImVec2 rest = ImGui::GetContentRegionAvail();
    ImGui::Dummy(ImVec2(std::max(rest.x, 1.0f), std::max(rest.y, row_h * 0.5f)));
    if(ImGui::BeginDragDropTarget()) {
      if(const auto* payload = ImGui::AcceptDragDropPayload("PAINT_LAYER")) {
        const LayerId from = *static_cast<const LayerId*>(payload->Data), bottom = doc->root.children.front().id;
        action = [&st, from, bottom] { st.move_layer_to(from, bottom, DropZone::Below); };
      }
      ImGui::EndDragDropTarget();
    }
  }
  ImGui::EndChild();
  if(action) action();
  ImGui::End();
}

// ---- レイヤープロパティ ----
void LayerPropertyPanel::Update() {
  if(!ImGui::Begin(paint_window_title("layer_prop").c_str(), &open)) {
    ImGui::End();
    return;
  }
  if(!ImGui::IsAnyItemActive()) live_.commit();
  auto& st           = paint_editor();
  PaintDocument* doc = st.doc();
  if(!doc || doc->root.children.empty()) {
    ImGui::TextDisabled("キャンバスがありません");
  } else if(wd_table_begin("##layer_props")) {
    const LayerId id    = st.active_layer();
    const PaintLayer& L = *doc->find(id);
    const auto check    = [&](const char* label, bool LayerProps::* member, bool enabled = true) {
      wd_row(label);
      bool v = L.*member;
      ImGui::BeginDisabled(!enabled);
      ImGui::PushID(label);
      if(ImGui::Checkbox("##v", &v)) toggle_prop(st, id, member);
      ImGui::PopID();
      ImGui::EndDisabled();
    };

    wd_row("レイヤー名");
    if(!rename_) std::snprintf(name_, sizeof(name_), "%s", L.name.c_str());
    ImGui::InputText("##name", name_, sizeof(name_));
    if(ImGui::IsItemActivated()) rename_ = LayerTarget{doc->handle(), id};
    if(ImGui::IsItemDeactivated()) {
      // 編集中に別のレイヤーを選んでも、編集を始めたレイヤーに反映する
      if(ImGui::IsItemDeactivatedAfterEdit() && alive(rename_, *doc) && name_[0]) {
        LayerProps p = *doc->find(rename_->id);
        p.name       = name_;
        st.set_layer_props(rename_->id, p);
      }
      rename_.reset();
    }
    wd_row("種類");
    ImGui::TextUnformatted(kKindNames[(int)L.kind]);
    if(L.kind == LayerKind::Adjustment) {
      wd_row("色調補正");
      ImGui::TextUnformatted(adjust_name(L.adjust.type));
      adjustment_rows(st, id, live_);
    }

    wd_row("合成モード");
    BlendType blend;
    if(blend_combo(L.blend, blend)) {
      LayerProps p = L;
      p.blend      = blend;
      st.set_layer_props(id, p);
    }
    wd_row("不透明度");
    int opacity = percent(L.opacity);
    if(ImGui::SliderInt("##opacity", &opacity, 0, 100, "%d%%", ImGuiSliderFlags_AlwaysClamp)) {
      LayerProps p = L;
      p.opacity    = opacity / 100.0f;
      live_.preview(*doc, id, p);
    }
    if(L.kind == LayerKind::Paper) {
      wd_row("用紙の色");
      float c[3] = {L.color[0] / 255.0f, L.color[1] / 255.0f, L.color[2] / 255.0f};
      if(ImGui::ColorEdit3("##paper", c)) {
        LayerProps p = L;
        for(int i = 0; i < 3; i++) p.color[i] = (unsigned char)std::lround(c[i] * 255.0f);
        live_.preview(*doc, id, p);
      }
    }
    check("クリッピング", &LayerProps::clipping);
    check("透明ピクセルをロック", &LayerProps::lock_alpha, L.kind == LayerKind::Raster);
    check("下描きレイヤー", &LayerProps::draft);
    check("参照レイヤー", &LayerProps::reference);
    check("表示", &LayerProps::visible);

    if(L.mask) {
      check("マスクを有効", &LayerProps::mask_enabled);
      wd_row("編集対象");
      if(L.kind != LayerKind::Adjustment) {
        if(ImGui::RadioButton("画像", !st.editing_mask())) st.edit_mask = false;
        ImGui::SameLine();
      }
      if(ImGui::RadioButton("マスク", st.editing_mask())) st.edit_mask = true;
    } else {
      wd_row("マスク");
      ImGui::BeginDisabled(doc->busy());
      if(ImGui::Button("作成")) add_mask(st);
      ImGui::EndDisabled();
    }
    wd_table_end();
  }
  ImGui::End();
}

} // namespace mu
