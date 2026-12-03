#include <IconsFontAwesome6.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <imgui_internal.h>
// --
#include <movutl/app/app_impl.hpp>
#include <movutl/app/export_state.hpp>
#include <movutl/app/wnd_developper.hpp>
#include <movutl/core/logger.hpp>
#include <movutl/core/profiler.hpp>
#include <movutl/gui/composition_settings.hpp>
#include <movutl/gui/export_window.hpp>
#include <movutl/gui/fft_window.hpp>
#include <movutl/gui/graph_editor_window.hpp>
#include <movutl/gui/gui.hpp>
#include <movutl/gui/inspector.hpp>
#include <movutl/gui/paint/canvas_panel.hpp>
#include <movutl/gui/paint/palettes.hpp>
#ifdef MOVUTL_DAW
#include <movutl/gui/piano_roll.hpp>
#endif
#include <movutl/gui/timeline.hpp>
#include <movutl/gui/timeline_window.hpp>
#include <movutl/gui/viewer.hpp>
#include <movutl/gui/workspace_presets.hpp>

namespace mu {
namespace detail {

void init_gui_panels() {
  auto g           = GUIManager::Get();
  const auto named = [](Ref<UIPanel> panel, const char* window_name) {
    panel->window_name = window_name;
    return panel;
  };
  g->panels = {
    named(cutil::make_ref<InspectorWindow>(), ICON_FA_PLUG " エフェクト制御"),
    named(cutil::make_ref<TimelineWindow>(), "タイムライン"),
    named(cutil::make_ref<ViewerWindow>(), "Viewer"),
    cutil::make_ref<CompositionSettingsWindow>(),
    cutil::make_ref<DeveloperWindow>(),
    cutil::make_ref<ExportWindow>(),
    cutil::make_ref<FFTWindow>(),
    named(cutil::make_ref<GraphEditorWindow>(), ICON_FA_CHART_LINE " グラフエディタ"),
#ifdef MOVUTL_DAW
    named(cutil::make_ref<PianoRollWindow>(), ICON_FA_KEYBOARD " ピアノロール"), // MIDIトラック選択中のみ自前で表示する
#endif
  };
  init_workspaces();
  register_paint_palettes();
  set_paint_panel("canvas", make_canvas_panel());
}

void update_gui_panels() {
  MOVUTL_ZONE_SCOPED_N("update_gui_panels");
  auto a = GUIManager::Get();
  // ペイント系のTabはパレットの表示切替に使うので、ImGuiの項目移動に取られないようにする(文字入力中とダイアログ中は除く)
  const auto& io = ImGui::GetIO();
  if(is_paint_workspace() && !io.WantTextInput && !io.KeyCtrl && !ImGui::GetTopMostPopupModal()) ImGui::SetKeyOwner(ImGuiKey_Tab, ImHashStr("movutl_paint_tab"));
  for(auto& panel : a->panels) {
    if(!panel->open || !is_window_in_workspace(panel->window_name) || is_panel_hidden(panel->window_name)) continue;
    const bool disable = is_exporting() && !panel->always_enabled_during_export();
    if(disable) ImGui::BeginDisabled();
    // ドックタブ左の▼(ウィンドウメニュー)と×は使わないので隠して見出しを軽くする(タイムラインは自前のクラス指定で上書きされる)
    static ImGuiWindowClass panel_class;
    panel_class.DockNodeFlagsOverrideSet = ImGuiDockNodeFlags_NoWindowMenuButton | ImGuiDockNodeFlags_NoCloseButton;
    ImGui::SetNextWindowClass(&panel_class);
    panel->Update();
    if(disable) ImGui::EndDisabled();
  }
}

} // namespace detail

const char* get_entt_icon(const Ref<Entity>& entt) {
  if(!entt) return ICON_FA_QUESTION;
  switch(entt->getType()) {
    case EntityType::EntityType_Movie: return ICON_FA_VIDEO;
    case EntityType::EntityType_Audio: return ICON_FA_MUSIC;
    case EntityType::EntityType_Image: return ICON_FA_IMAGE;
    case EntityType::EntityType_3DText: return ICON_FA_FONT;
    case EntityType::EntityType_Primitive: return ICON_FA_CUBE;
    case EntityType::EntityType_Framebuffer: return ICON_FA_TV;
    case EntityType::EntityType_Polygon: return ICON_FA_DRAW_POLYGON;
    case EntityType::EntityType_Group: return ICON_FA_LAYER_GROUP;
    case EntityType::EntityType_Scene: return ICON_FA_GLOBE;
    case EntityType::EntityType_SceneAudio: return ICON_FA_GLOBE ICON_FA_MUSIC;
    case EntityType::EntityType_LayerCopy: return ICON_FA_COPY;
    case EntityType::EntityType_Particle: return ICON_FA_FIRE;
    case EntityType::EntityType_Custom: return ICON_FA_CIRCLE_NODES;
    case EntityType::EntityType_3DModel: return ICON_FA_CUBE;
    case EntityType::EntityType_Camera: return ICON_FA_VIDEO;
    case EntityType::EntityType_Effect: return ICON_FA_PLUG;
    case EntityType::EntityType_Midi: return ICON_FA_KEYBOARD;
    case EntityType::EntityType_Paint: return ICON_FA_PAINTBRUSH;
    default: return ICON_FA_QUESTION;
  }
  return ICON_FA_QUESTION;
}

ImU32 get_entt_color(const Ref<Entity>& entt) {
  if(!entt) return IM_COL32(150, 150, 150, 150);
  switch(entt->getType()) {
    case EntityType::EntityType_Movie: return IM_COL32(80, 120, 220, 150);
    case EntityType::EntityType_Audio: return IM_COL32(90, 200, 120, 150);
    case EntityType::EntityType_Image: return IM_COL32(220, 160, 60, 150);
    case EntityType::EntityType_3DText: return IM_COL32(220, 90, 200, 150);
    case EntityType::EntityType_Primitive: return IM_COL32(200, 200, 90, 150);
    case EntityType::EntityType_Framebuffer: return IM_COL32(90, 200, 200, 150);
    case EntityType::EntityType_Polygon: return IM_COL32(160, 120, 220, 150);
    case EntityType::EntityType_Group: return IM_COL32(150, 150, 150, 150);
    case EntityType::EntityType_Scene: return IM_COL32(60, 160, 220, 150);
    case EntityType::EntityType_SceneAudio: return IM_COL32(60, 200, 160, 150);
    case EntityType::EntityType_LayerCopy: return IM_COL32(180, 180, 180, 150);
    case EntityType::EntityType_Particle: return IM_COL32(230, 120, 60, 150);
    case EntityType::EntityType_Custom: return IM_COL32(140, 140, 220, 150);
    case EntityType::EntityType_3DModel: return IM_COL32(120, 220, 160, 150);
    case EntityType::EntityType_Camera: return IM_COL32(220, 220, 90, 150);
    case EntityType::EntityType_Effect: return IM_COL32(220, 90, 90, 150);
    case EntityType::EntityType_Midi: return IM_COL32(220, 170, 60, 150);
    case EntityType::EntityType_Paint: return IM_COL32(230, 100, 140, 150);
    default: return IM_COL32(150, 150, 150, 150);
  }
}

void register_imgui_style(const char* name, const ImGuiStyle& style) {
  auto app                = detail::AppMain::Get();
  app->imgui_styles[name] = style;
}

void apply_imgui_style(const char* name) {
  auto app = detail::AppMain::Get();
  if(!app->imgui_styles.contains(name)) {
    LOG_F(1, "apply_imgui_style: style %s not found", name);
    return;
  }
  LOG_F(1, "apply_imgui_style: %s", name);
  auto it           = app->imgui_styles[name];
  ImGui::GetStyle() = it;
}

void remove_imgui_style(const char* name) {
  auto app = detail::AppMain::Get();
  app->imgui_styles.erase(name);
}

} // namespace mu
