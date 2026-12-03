#include <IconsFontAwesome6.h>
#include <algorithm>
#include <movutl/gui/paint/palettes.hpp>
#include <movutl/gui/workspace_presets.hpp>

namespace mu {
namespace {

// 描画色の切替ボタン。透明色(c==nullptr)は市松模様
bool slot_button(const char* id, const Vec4b* c, bool selected, float size) {
  const ImVec2 min   = ImGui::GetCursorScreenPos();
  const bool clicked = ImGui::InvisibleButton(id, ImVec2(size, size));
  const ImVec2 max(min.x + size, min.y + size);
  auto* dl = ImGui::GetWindowDrawList();
  if(c) {
    dl->AddRectFilled(min, max, ImGui::GetColorU32(to_imvec4(*c)));
  } else {
    const float h = size * 0.25f;
    for(int y = 0; y < 4; y++)
      for(int x = 0; x < 4; x++) dl->AddRectFilled(ImVec2(min.x + x * h, min.y + y * h), ImVec2(min.x + (x + 1) * h, min.y + (y + 1) * h), (x + y) % 2 ? IM_COL32(150, 150, 150, 255) : IM_COL32(235, 235, 235, 255));
  }
  // 選択中は目立つ二重枠
  if(selected) {
    dl->AddRect(ImVec2(min.x - 2, min.y - 2), ImVec2(max.x + 2, max.y + 2), IM_COL32(255, 170, 0, 255), 0, 0, 3.0f);
  } else {
    dl->AddRect(min, max, IM_COL32(128, 128, 128, 255));
  }
  return clicked;
}

Vec4b to_color(const float* rgb) {
  const auto b = [](float v) { return (unsigned char)(std::clamp(v, 0.0f, 1.0f) * 255.0f + 0.5f); };
  return Vec4b{b(rgb[0]), b(rgb[1]), b(rgb[2]), 255};
}

} // namespace

void ColorPanel::sliders(PaintEditorState& st) {
  float r, g, b;
  ImGui::ColorConvertHSVtoRGB(hsv_[0], hsv_[1], hsv_[2], r, g, b);
  const float from_hsv[3] = {r, g, b};
  const Vec4b a = to_color(from_hsv), now = to_color(rgb_);
  if(a[0] != now[0] || a[1] != now[1] || a[2] != now[2]) ImGui::ColorConvertRGBtoHSV(rgb_[0], rgb_[1], rgb_[2], hsv_[0], hsv_[1], hsv_[2]);

  const auto slider = [](const char* id, float* v, int max, const char* fmt) {
    int i = (int)std::lround(*v * max);
    ImGui::SetNextItemWidth(-FLT_MIN);
    if(!ImGui::SliderInt(id, &i, 0, max, fmt, ImGuiSliderFlags_AlwaysClamp)) return false;
    *v = (float)i / max;
    return true;
  };
  bool rgb = slider("##r", &rgb_[0], 255, "R %d");
  rgb |= slider("##g", &rgb_[1], 255, "G %d");
  rgb |= slider("##b", &rgb_[2], 255, "B %d");
  if(rgb) st.set_color(to_color(rgb_));
  ImGui::Spacing();
  bool hsv = slider("##h", &hsv_[0], 360, "H %d°");
  hsv |= slider("##s", &hsv_[1], 100, "S %d%%");
  hsv |= slider("##v", &hsv_[2], 100, "V %d%%");
  if(hsv) {
    ImGui::ColorConvertHSVtoRGB(hsv_[0], hsv_[1], hsv_[2], rgb_[0], rgb_[1], rgb_[2]);
    st.set_color(to_color(rgb_));
  }
}

void ColorPanel::color_set(PaintEditorState& st) {
  auto& colors  = st.brushes.color_set;
  const float s = 20.0f;
  int remove    = -1; // 一覧は描画の後で縮める
  for(size_t i = 0; i < colors.size(); i++) {
    if(i) flow_same_line(s);
    ImGui::PushID((int)i);
    if(ImGui::ColorButton("##swatch", to_imvec4(colors[i]), ImGuiColorEditFlags_NoAlpha, ImVec2(s, s))) st.set_color(colors[i]);
    if(ImGui::BeginPopupContextItem("##menu")) {
      if(ImGui::MenuItem("現在の色に置き換え")) colors[i] = st.color();
      if(ImGui::MenuItem("色の削除")) remove = (int)i;
      ImGui::EndPopup();
    }
    ImGui::PopID();
  }
  if(!colors.empty()) flow_same_line(s);
  if(ImGui::Button(ICON_FA_PLUS "##add", ImVec2(s, s))) colors.push_back(st.color());
  ImGui::SetItemTooltip("現在の色を追加");
  if(remove >= 0) colors.erase(colors.begin() + remove);
}

void ColorPanel::Update() {
  if(!ImGui::Begin(paint_window_title("color").c_str(), &open)) {
    ImGui::End();
    return;
  }
  auto& st = paint_editor();

  // 外(スポイトやキー)で色が変わった時だけ取り込む
  const Vec4b cur = st.color();
  const Vec4b own = to_color(rgb_);
  if(own[0] != cur[0] || own[1] != cur[1] || own[2] != cur[2])
    for(int i = 0; i < 3; i++) rgb_[i] = cur[i] / 255.0f;

  // 左にカラーサークル等のタブ、右に切替ボタンを縦に並べる(低いパレットでも両方見えるように)
  const float chip   = 24.0f;
  const ImVec2 avail = ImGui::GetContentRegionAvail();
  const float row    = ImGui::GetFrameHeightWithSpacing();
  const float width  = std::max(90.0f, avail.x - chip - 10.0f);
  const float side   = std::clamp(std::min(width - 6.0f, avail.y - row * 2), 90.0f, 320.0f);
  // 円の下の数値欄までが収まる高さ
  if(ImGui::BeginChild("##tabs", ImVec2(width, side + row * 2)) && ImGui::BeginTabBar("##color_tabs")) {
    // パレットは狭いのでタブはアイコン
    const auto tab = [](const char* label, const char* tip) {
      const bool open = ImGui::BeginTabItem(label);
      ImGui::SetItemTooltip("%s", tip);
      return open;
    };
    if(tab(ICON_FA_CIRCLE_NOTCH "##wheel_tab", "カラーサークル")) {
      ImGui::SetNextItemWidth(side);
      if(ImGui::ColorPicker3("##wheel", rgb_, ImGuiColorEditFlags_PickerHueWheel | ImGuiColorEditFlags_NoSidePreview | ImGuiColorEditFlags_NoSmallPreview | ImGuiColorEditFlags_NoLabel | ImGuiColorEditFlags_DisplayHSV)) st.set_color(to_color(rgb_));
      ImGui::EndTabItem();
    }
    if(tab(ICON_FA_SLIDERS "##slider_tab", "カラースライダー")) {
      sliders(st);
      ImGui::EndTabItem();
    }
    if(tab(ICON_FA_TABLE_CELLS "##set_tab", "カラーセット")) {
      color_set(st);
      ImGui::EndTabItem();
    }
    ImGui::EndTabBar();
  }
  ImGui::EndChild();

  ImGui::SameLine(0, 10);
  ImGui::BeginGroup();
  if(slot_button("##main", &st.main_color, st.color_slot == PaintColorSlot::Main, chip)) st.color_slot = PaintColorSlot::Main;
  ImGui::SetItemTooltip("メインカラー (X でサブカラーと切替)");
  if(slot_button("##sub", &st.sub_color, st.color_slot == PaintColorSlot::Sub, chip)) st.color_slot = PaintColorSlot::Sub;
  ImGui::SetItemTooltip("サブカラー (X でメインカラーと切替)");
  if(slot_button("##transparent", nullptr, st.color_slot == PaintColorSlot::Transparent, chip) && st.color_slot != PaintColorSlot::Transparent) st.toggle_transparent();
  ImGui::SetItemTooltip("透明色 (C)");
  if(ImGui::Button(ICON_FA_RIGHT_LEFT "##swap", ImVec2(chip, chip))) st.swap_color();
  ImGui::SetItemTooltip("メインカラーとサブカラーを切り替え (X)");
  ImGui::EndGroup();

  if(!st.color_history.empty()) {
    ImGui::SeparatorText("カラーヒストリー");
    const float s = 18.0f;
    for(size_t i = 0; i < st.color_history.size(); i++) {
      if(i) flow_same_line(s);
      const Vec4b c = st.color_history[i];
      ImGui::PushID((int)i);
      if(ImGui::ColorButton("##history", to_imvec4(c), ImGuiColorEditFlags_NoAlpha, ImVec2(s, s))) st.set_color(c);
      ImGui::PopID();
    }
  }
  ImGui::End();
}

} // namespace mu
