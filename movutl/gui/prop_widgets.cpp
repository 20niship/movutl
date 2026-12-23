#include <IconsFontAwesome6.h>
#include <algorithm>
#include <cfloat>
#include <cstring>
#include <imgui.h>
#include <imgui_internal.h>
#include <movutl/gui/graph_editor_window.hpp>
#include <movutl/gui/prop_widgets.hpp>
#include <movutl/gui/widgets.hpp>
#include <string>
#include <vector>

namespace mu {

std::vector<std::string> split_choices(const char* text) {
  std::vector<std::string> items;
  if(!text || !text[0]) return items;
  const std::string s = text;
  size_t pos          = 0;
  while(true) {
    const size_t end = s.find('|', pos);
    items.push_back(s.substr(pos, end - pos));
    if(end == std::string::npos) return items;
    pos = end + 1;
  }
}

namespace {

constexpr ImU32 kKeyColor = IM_COL32(255, 166, 38, 255);

struct EaseOption {
  AniInterpType type;
  const char* name;
};
constexpr EaseOption kEaseOptions[] = {
  {AniInterpType::LINEAR, "Linear"},
  {AniInterpType::EaseInSine, "In Sine"},
  {AniInterpType::EaseOutSine, "Out Sine"},
  {AniInterpType::EaseInOutSine, "InOut Sine"},
  {AniInterpType::EaseInQuad, "In Quad"},
  {AniInterpType::EaseOutQuad, "Out Quad"},
  {AniInterpType::EaseInOutQuad, "InOut Quad"},
  {AniInterpType::EaseInCubic, "In Cubic"},
  {AniInterpType::EaseOutCubic, "Out Cubic"},
  {AniInterpType::EaseInOutCubic, "InOut Cubic"},
  {AniInterpType::EaseInQuart, "In Quart"},
  {AniInterpType::EaseOutQuart, "Out Quart"},
  {AniInterpType::EaseInOutQuart, "InOut Quart"},
  {AniInterpType::EaseInQuint, "In Quint"},
  {AniInterpType::EaseOutQuint, "Out Quint"},
  {AniInterpType::EaseInOutQuint, "InOut Quint"},
  {AniInterpType::EaseInExpo, "In Expo"},
  {AniInterpType::EaseOutExpo, "Out Expo"},
  {AniInterpType::EaseInOutExpo, "InOut Expo"},
  {AniInterpType::EaseInCirc, "In Circ"},
  {AniInterpType::EaseOutCirc, "Out Circ"},
  {AniInterpType::EaseInOutCirc, "InOut Circ"},
  {AniInterpType::EaseInBack, "In Back"},
  {AniInterpType::EaseOutBack, "Out Back"},
  {AniInterpType::EaseInOutBack, "InOut Back"},
  {AniInterpType::EaseInElastic, "In Elastic"},
  {AniInterpType::EaseOutElastic, "Out Elastic"},
  {AniInterpType::EaseInOutElastic, "InOut Elastic"},
  {AniInterpType::EaseInBounce, "In Bounce"},
  {AniInterpType::EaseOutBounce, "Out Bounce"},
  {AniInterpType::EaseInOutBounce, "InOut Bounce"},
  {AniInterpType::Custom, "Custom (Bezier)"},
};
// 旧EaseIn/EaseOut/EaseInOut(EaseInSine等と同式のレガシー別名)はコンボ非表示、見つからない場合はLinear扱いで表示する
const char* ease_name(AniInterpType t) {
  for(auto& o : kEaseOptions)
    if(o.type == t) return o.name;
  return "Linear";
}

// イージング曲線のサムネイル(名前+曲線)。クリックされたらtrue
bool draw_ease_thumb(AniInterpType type, const char* name, bool selected) {
  const ImVec2 size(58, 52);
  ImVec2 o = ImGui::GetCursorScreenPos();
  ImGui::PushID((int)type);
  bool clicked = ImGui::InvisibleButton("##ease_thumb", size);
  ImGui::PopID();
  bool hovered   = ImGui::IsItemHovered();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  ImVec2 mx(o.x + size.x, o.y + size.y);
  dl->AddRectFilled(o, mx, hovered ? IM_COL32(90, 90, 100, 255) : IM_COL32(60, 60, 66, 255));
  if(selected) dl->AddRect(o, mx, IM_COL32(80, 150, 255, 255), 0.0f, 0, 2.0f);
  dl->PushClipRect(o, mx, true); // 名前がセル幅を超える場合は切り詰める
  dl->AddText(ImVec2(o.x + 3, o.y + 1), IM_COL32(230, 230, 230, 255), name);
  dl->PopClipRect();
  const float x0 = o.x + 7, x1 = mx.x - 7, y0 = mx.y - 7, y1 = o.y + 18; // y0=値0, y1=値1(オーバーシュート用に上下へ余白)
  dl->PushClipRect(ImVec2(o.x, o.y + 11), mx, true);
  ImVec2 prev;
  for(int i = 0; i <= 40; i++) {
    float t = i / 40.0f;
    float v = (float)detail::apply_ease(type, t);
    ImVec2 pt(x0 + (x1 - x0) * t, y0 + (y1 - y0) * v);
    if(i > 0) dl->AddLine(prev, pt, IM_COL32(90, 160, 255, 255), 1.5f);
    prev = pt;
  }
  dl->PopClipRect();
  return clicked;
}

// ---- 型ごとの値ウィジェット。幅はSetNextItemWidthで指定済み。編集されたらtrueを返し、vを書き換える ----

// 表示桁はドラッグの刻みと範囲から決める(細かい値だけ小数3桁)
const char* float_format(const cutil::PropInfo::Field& f) {
  const float span = f.max_value - f.min_value;
  if(f.drag_speed >= 0.5f && (span == 0 || span >= 10)) return "%.1f";
  return "%.3f";
}
bool has_range(const cutil::PropInfo::Field& f) { return f.min_value != 0 || f.max_value != 0; }

bool edit_float(const cutil::PropInfo::Field& f, float& v) {
  if(std::strcmp(f.name, "alpha_") == 0) { // 内部値は0-1だが表示・編集は%
    float pct = v * 100.0f;
    if(!ImGui::DragFloat("##v", &pct, 1.0f, 0.0f, 100.0f, "%.0f%%")) return false;
    v = std::clamp(pct, 0.0f, 100.0f) / 100.0f;
    return true;
  }
  return has_range(f) ? ImGui::SliderFloat("##v", &v, f.min_value, f.max_value, float_format(f)) : ImGui::DragFloat("##v", &v, f.drag_speed, 0, 0, float_format(f));
}
bool edit_int(const cutil::PropInfo::Field& f, int& v) { return has_range(f) ? ImGui::SliderInt("##v", &v, (int)f.min_value, (int)f.max_value) : ImGui::DragInt("##v", &v, f.drag_speed); }
bool edit_checkbox(const cutil::PropInfo::Field&, bool& v) { return ImGui::Checkbox("##v", &v); }
bool edit_combo(const cutil::PropInfo::Field& f, int& v) {
  const auto items = split_choices(f.desc);
  const int count  = (int)items.size();
  const int cur    = std::clamp(v, 0, std::max(count - 1, 0));
  bool changed     = false;
  if(ImGui::BeginCombo("##v", count ? items[cur].c_str() : "")) {
    for(int i = 0; i < count; i++) {
      if(ImGui::Selectable((items[i] + "##" + std::to_string(i)).c_str(), i == cur)) {
        v       = i;
        changed = true;
      }
    }
    ImGui::EndCombo();
  }
  return changed;
}
bool edit_vec2(const cutil::PropInfo::Field& f, Vec2& v) { return ImGui::DragFloat2("##v", v.value, f.drag_speed, 0, 0, "%.1f"); }
bool edit_vec3(const cutil::PropInfo::Field& f, Vec3& v) { return ImGui::DragFloat3("##v", v.value, f.drag_speed, 0, 0, "%.1f"); }
bool edit_vec4(const cutil::PropInfo::Field& f, Vec4& v) { return ImGui::DragFloat4("##v", v.value, f.drag_speed, 0, 0, "%.1f"); }
bool edit_color(const cutil::PropInfo::Field&, Vec4b& v) { return wd_color_edit("##v", &v); }
bool edit_string(const cutil::PropInfo::Field&, std::string& v) {
  char buf[256];
  std::snprintf(buf, sizeof(buf), "%s", v.c_str());
  if(!ImGui::InputText("##v", buf, sizeof(buf))) return false;
  v = buf;
  return true;
}

// read_frameの値を表示し、編集されたらwrite_frameへ書く
template <typename T, bool (*Edit)(const cutil::PropInfo::Field&, T&)> bool edit_at(const cutil::PropInfo::Field& f, AnimProps& anim, int idx, uint32_t frame) {
  T v = anim.get<T>(idx, frame);
  if(!Edit(f, v)) return false;
  anim.set_value<T>(idx, frame, v);
  return true;
}

struct ValueEditor {
  const cutil::PropInfo* (*type)();
  cutil::PropWidget widget; // Autoはどのwidget指定にも一致する(表の上から順に調べる)
  bool (*draw)(const cutil::PropInfo::Field&, AnimProps&, int, uint32_t);
  bool keyed_pair; // アニメ中は前後の中間点の値を並べて編集する。falseなら現在frameの値1つ
  int components;
};

// 型/PropWidgetを増やすときはここに1行足す
const ValueEditor kEditors[] = {
  {&cutil::prop_info_of<int32_t>, cutil::PropWidget::Combo, &edit_at<int, edit_combo>, false, 1},
  {&cutil::prop_info_of<bool>, cutil::PropWidget::Auto, &edit_at<bool, edit_checkbox>, false, 1},
  {&cutil::prop_info_of<float>, cutil::PropWidget::Auto, &edit_at<float, edit_float>, true, 1},
  {&cutil::prop_info_of<int32_t>, cutil::PropWidget::Auto, &edit_at<int, edit_int>, true, 1},
  {&cutil::prop_info_of<Vec2>, cutil::PropWidget::Auto, &edit_at<Vec2, edit_vec2>, true, 2},
  {&cutil::prop_info_of<Vec3>, cutil::PropWidget::Auto, &edit_at<Vec3, edit_vec3>, true, 3},
  {&cutil::prop_info_of<Vec4>, cutil::PropWidget::Auto, &edit_at<Vec4, edit_vec4>, true, 4},
  {&cutil::prop_info_of<Vec4b>, cutil::PropWidget::Auto, &edit_at<Vec4b, edit_color>, true, 1},
  {&cutil::prop_info_of<std::string>, cutil::PropWidget::Auto, &edit_at<std::string, edit_string>, false, 1},
};

// プラグイン(.mso)側のPropInfoは実体が別になりうるので、型名でも一致とみなす
bool same_type(const cutil::PropInfo* a, const cutil::PropInfo* b) { return a == b || (a && b && a->size == b->size && std::strcmp(a->id, b->id) == 0); }

const ValueEditor* find_editor(const cutil::PropInfo::Field& f) {
  for(const auto& e : kEditors)
    if(same_type(e.type(), f.type) && (e.widget == cutil::PropWidget::Auto || e.widget == f.widget)) return &e;
  return nullptr;
}

// 中間点が無ければ、現在値のまま区間アニメ(開始と終端)にする
void start_animation(const PropRowContext& c, uint32_t end) {
  c.anim.collapse_to_single(c.index, c.frame);
  c.anim.add_keyframe_here(c.index, end);
}

// 名前の右クリック/クリックで開くメニュー(移動方式・中間点・初期値)
bool draw_anim_menu(const cutil::PropInfo::Field& f, const PropRowContext& c, bool animated, uint32_t pf, bool& open_settings) {
  bool changed            = false;
  const AniInterpType cur = animated ? c.anim.get_ease_type(c.index, pf) : AniInterpType::LINEAR;
  auto pick               = [&](AniInterpType t) {
    if(!animated) {
      start_animation(c, c.length > 0 ? (uint32_t)c.length : 30);
      pf = 0;
    }
    c.anim.set_ease_type(c.index, pf, t);
    changed = true;
  };
  if(ImGui::MenuItem("移動無し", nullptr, !animated) && animated) {
    c.anim.collapse_to_single(c.index, c.frame);
    changed = true;
  }
  struct Preset {
    const char* name;
    AniInterpType type;
  };
  static constexpr Preset kPresets[] = {{"直線移動", AniInterpType::LINEAR}, {"加減速移動", AniInterpType::EaseInOutSine}, {"曲線移動", AniInterpType::Custom}, {"加速", AniInterpType::EaseInQuad}, {"減速", AniInterpType::EaseOutQuad}};
  for(auto& pr : kPresets)
    if(ImGui::MenuItem(pr.name, nullptr, animated && cur == pr.type)) pick(pr.type);
  if(ImGui::BeginMenu("easing")) {
    int n = 0;
    for(auto& opt : kEaseOptions) {
      if(opt.type == AniInterpType::Custom) continue; // ベジエは「曲線移動」から
      if(n++ % 5 != 0) ImGui::SameLine();
      if(draw_ease_thumb(opt.type, opt.name, animated && cur == opt.type)) {
        pick(opt.type);
        ImGui::CloseCurrentPopup();
      }
    }
    ImGui::EndMenu();
  }
  if(animated) {
    ImGui::Separator();
    if(cur == AniInterpType::Custom && ImGui::MenuItem("設定")) open_settings = true;
  }
  if(c.defaults) {
    ImGui::Separator();
    if(ImGui::MenuItem(ICON_FA_ROTATE_LEFT " 初期値に戻す")) {
      AnimProps tmp;
      tmp.add_props(*c.defaults);
      const int src = tmp.index_of(f.name);
      if(src >= 0) {
        c.anim[c.index] = tmp[src];
        changed         = true;
      }
    }
  }
  return changed;
}

// 中間点ボタン。現在frameに中間点があれば点灯し、押すと追加/削除する
bool draw_key_button(const PropRowContext& c, bool animated) {
  const bool on_key = animated && c.anim.has_key_at(c.index, c.frame);
  ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0, 0, 0, 0));
  ImGui::PushStyleColor(ImGuiCol_Text, on_key ? kKeyColor : animated ? IM_COL32(200, 160, 100, 255) : ImGui::GetColorU32(ImGuiCol_TextDisabled));
  const bool clicked = ImGui::Button(ICON_FA_DIAMOND "##key", ImVec2(ImGui::GetFrameHeight(), 0));
  ImGui::PopStyleColor(2);
  if(ImGui::IsItemHovered()) ImGui::SetTooltip(on_key ? "このフレームの中間点を削除" : "このフレームに中間点を追加");
  if(!clicked) return false;
  if(on_key) return c.anim.erase_keyframe(c.index, c.frame);
  if(animated)
    c.anim.add_keyframe_here(c.index, c.frame);
  else
    start_animation(c, c.frame > 0 ? c.frame : (uint32_t)std::max(c.length, 1));
  return true;
}

} // namespace

bool wd_prop_supported(const cutil::PropInfo::Field& field) { return find_editor(field) != nullptr; }

bool wd_prop_row(const cutil::PropInfo::Field& f, const PropRowContext& c) {
  const ValueEditor* editor = find_editor(f);
  if(!editor) return false;
  ImGui::PushID(f.name);
  bool changed        = false;
  const char* label   = f.label[0] ? f.label : f.name;
  const bool animated = c.anim.has_animation(c.index);
  const auto [pf, nf] = c.anim.neighbor_frames(c.index, c.frame);
  const char* desc    = f.widget == cutil::PropWidget::Combo ? "" : f.desc; // Comboのdescは選択肢
  bool open_settings  = false;                                              // OpenPopupはポップアップ内側だとIDスコープがずれるため、EndPopup後に開く

  // 名前の列: クリックでメニュー、ドラッグでグラフエディタへ
  ImGui::TableNextRow();
  ImGui::TableSetColumnIndex(0);
  ImGui::AlignTextToFramePadding();
  const ImVec2 pos = ImGui::GetCursorScreenPos();
  const float w    = std::max(1.0f, ImGui::GetContentRegionAvail().x);
  const float h    = ImGui::GetTextLineHeight();
  if(ImGui::Selectable("##name", false, ImGuiSelectableFlags_None, ImVec2(w, h))) ImGui::OpenPopup("##anim_popup");
  if(ImGui::IsItemHovered() && (desc[0] || ImGui::CalcTextSize(label).x > w)) {
    ImGui::BeginTooltip();
    ImGui::TextUnformatted(label);
    if(desc[0]) ImGui::TextDisabled("%s", desc);
    ImGui::EndTooltip();
  }
  if(ImGui::BeginDragDropSource(ImGuiDragDropFlags_SourceAllowNullID)) {
    GraphDragPayload payload;
    payload.entity_guid  = c.entity_guid;
    payload.filter_index = c.filter_index;
    strncpy(payload.prop_name, f.name, sizeof(payload.prop_name) - 1);
    ImGui::SetDragDropPayload(kGraphDragDropId, &payload, sizeof(payload));
    ImGui::Text("%s", label);
    ImGui::EndDragDropSource();
  }
  ImGui::OpenPopupOnItemClick("##anim_popup", ImGuiPopupFlags_MouseButtonRight);
  if(animated) ImGui::PushStyleColor(ImGuiCol_Text, kKeyColor);
  ImGui::RenderTextEllipsis(ImGui::GetWindowDrawList(), pos, ImVec2(pos.x + w, pos.y + h), pos.x + w, pos.x + w, label, nullptr, nullptr);
  if(animated) ImGui::PopStyleColor();
  if(ImGui::BeginPopup("##anim_popup")) {
    if(draw_anim_menu(f, c, animated, pf, open_settings)) changed = true;
    ImGui::EndPopup();
  }
  if(open_settings) ImGui::OpenPopup("##anim_settings");
  if(ImGui::BeginPopup("##anim_settings")) {
    auto bez = c.anim.get_ease_bezier(c.index, pf);
    if(wd_bezier_handle_editor(bez, 120.0f)) {
      c.anim.set_ease_bezier(c.index, pf, bez);
      changed = true;
    }
    ImGui::EndPopup();
  }

  // 値の列: 右端に中間点ボタンの幅を空ける
  ImGui::TableSetColumnIndex(1);
  const float spacing = ImGui::GetStyle().ItemInnerSpacing.x;
  const float avail   = ImGui::GetContentRegionAvail().x - ImGui::GetFrameHeight() - spacing;
  const float left    = ImGui::GetCursorPosX();
  auto value          = [&](const char* id, uint32_t frame, float width) {
    ImGui::PushID(id);
    ImGui::SetNextItemWidth(width);
    if(editor->draw(f, c.anim, c.index, frame)) changed = true;
    ImGui::PopID();
  };
  if(animated && editor->keyed_pair) {
    // 左=直前の中間点の値、右=直後の中間点の値。狭くて数値が切れる場合は2段にする
    const float half   = (avail - spacing) * 0.5f;
    const bool stacked = half / editor->components < ImGui::GetFontSize() * 3.0f;
    value("l", pf, stacked ? avail : half);
    if(!stacked) ImGui::SameLine(0, spacing);
    value("r", nf, stacked ? avail : half);
  } else {
    value("v", editor->keyed_pair ? pf : c.frame, avail);
  }
  ImGui::SameLine();
  ImGui::SetCursorPosX(left + avail + spacing);
  if(draw_key_button(c, c.anim.has_animation(c.index))) changed = true;

  ImGui::PopID();
  return changed;
}

} // namespace mu
