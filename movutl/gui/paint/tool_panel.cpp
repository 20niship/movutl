#include <IconsFontAwesome6.h>
#include <algorithm>
#include <cctype>
#include <movutl/gui/paint/palettes.hpp>
#include <movutl/gui/workspace_presets.hpp>

namespace mu {
namespace {

const char* tool_icon(const std::string& id) {
  if(id == "pen") return ICON_FA_PEN_NIB;
  if(id == "pencil") return ICON_FA_PENCIL;
  if(id == "brush") return ICON_FA_PAINTBRUSH;
  if(id == "airbrush") return ICON_FA_SPRAY_CAN;
  if(id == "deco") return ICON_FA_WAND_MAGIC_SPARKLES;
  if(id == "eraser") return ICON_FA_ERASER;
  if(id == "eyedropper") return ICON_FA_EYE_DROPPER;
  if(id == "fill") return ICON_FA_FILL_DRIP;
  if(id == "select_rect") return ICON_FA_VECTOR_SQUARE;
  if(id == "select_lasso") return ICON_FA_DRAW_POLYGON;
  if(id == "wand") return ICON_FA_WAND_MAGIC;
  if(id == "move_layer") return ICON_FA_UP_DOWN_LEFT_RIGHT;
  if(id == "crop") return ICON_FA_CROP_SIMPLE;
  if(id == "transform") return ICON_FA_UP_RIGHT_AND_DOWN_LEFT_FROM_CENTER;
  return ICON_FA_QUESTION;
}

} // namespace

void ToolPanel::Update() {
  // 細い列で切れないように余白を詰める
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(4, 4));
  const bool visible = ImGui::Begin(paint_window_title("paint_tool").c_str(), &open);
  ImGui::PopStyleVar();
  if(visible) {
    auto& st         = paint_editor();
    const float size = std::clamp(ImGui::GetContentRegionAvail().x, 24.0f, 36.0f);
    bool first       = true;
    for(const auto& t : st.tools.tools()) {
      if(!first) flow_same_line(size);
      first               = false;
      const bool selected = &st.tools.active() == t.get();
      if(selected) ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
      if(ImGui::Button((std::string(tool_icon(t->id)) + "##" + t->id).c_str(), ImVec2(size, size))) st.tools.select(t->id);
      if(selected) ImGui::PopStyleColor();
      std::string key = t->key;
      for(size_t i = 0; i < key.size(); i++) // "shift+c" → "Shift+C"
        if(i == 0 || key[i - 1] == '+') key[i] = (char)std::toupper((unsigned char)key[i]);
      if(key.empty())
        ImGui::SetItemTooltip("%s", t->name.c_str());
      else
        ImGui::SetItemTooltip("%s (%s)", t->name.c_str(), key.c_str());
    }
  }
  ImGui::End();
}

} // namespace mu
