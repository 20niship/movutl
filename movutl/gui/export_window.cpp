#include <cstring>
#include <filesystem>
#include <imgui.h>
#include <movutl/app/app_impl.hpp>
#include <movutl/app/export_state.hpp>
#include <movutl/app/prop_editor.hpp>
#include <movutl/asset/composition.hpp>
#include <movutl/audio/audio_mixer.hpp>
#include <movutl/core/filesystem.hpp>
#include <movutl/core/status_log.hpp>
#include <movutl/gui/export_window.hpp>
#include <movutl/render2d/renderer.hpp>
#include <thread>
#include <vector>

namespace mu {

namespace {

int g_plugin_index        = -1;
bool g_current_frame_only = false;
char g_path_buf[512]      = "";
cutil::Prop g_props;
ExportSourceFactory g_source;

bool composition_has_audio(Composition* comp) {
  for(auto& e : comp->get_all_entities())
    if(e->getType() == EntityType_Audio) return true;
  return false;
}

ExportSource composition_source(Composition* comp) {
  ExportSource s;
  s.width     = (int)comp->size[0];
  s.height    = (int)comp->size[1];
  s.framerate = comp->framerate;
  s.fstart    = comp->fstart;
  s.fend      = comp->fend;
  s.current   = comp->get_frame();
  s.video     = [comp, renderer = std::make_shared<CPURenderer>()](int f, Ref<Image>& out) { return renderer->render_frame(comp, f, out); };
  if(composition_has_audio(comp)) {
    s.audio_sample_rate = comp->audio_sample_rate;
    s.audio_channels    = comp->audio_channels;
    s.audio             = [comp](int f, std::vector<int16_t>& out) {
      const int64_t s0 = comp->frame_to_sample(f), s1 = comp->frame_to_sample(f + 1);
      const int n = (int)std::max<int64_t>(1, s1 - s0);
      out.assign((size_t)n * comp->audio_channels, 0);
      mix_audio_range(comp, s0, n, out.data());
    };
  }
  return s;
}

// バックグラウンドスレッドで実行(gui.cpp/mainmenu.cppがis_exporting()中UIを無効化するためplugin/source/path/propsは実行中不変)
void export_thread_func(OutputPluginTable* plugin, ExportSource src, std::string path, cutil::Prop props) {
  auto& prog         = get_export_progress();
  prog.total_frames  = src.fend - src.fstart + 1;
  prog.current_frame = 0;
  void* handle       = plugin->fn_open(path.c_str(), src.width, src.height, src.framerate, src.audio_sample_rate, src.audio_channels, props);
  if(handle != nullptr) {
    Ref<Image> frame_buf;
    std::vector<int16_t> audio_buf;
    for(int f = src.fstart; f <= src.fend; f++) {
      if(prog.cancel_requested.load()) break;
      if(src.video(f, frame_buf)) plugin->fn_write_frame(handle, frame_buf.get(), f - src.fstart);
      if(src.audio && plugin->fn_write_audio != nullptr) {
        src.audio(f, audio_buf);
        plugin->fn_write_audio(handle, audio_buf.data(), (int)(audio_buf.size() / src.audio_channels));
      }
      prog.current_frame = f - src.fstart + 1;
    }
    plugin->fn_close(handle);
    const std::string fname = std::filesystem::path(path).filename().string();
    if(prog.cancel_requested.load())
      push_status_log(StatusLevel::Warning, "書き出しをキャンセルしました: " + fname);
    else
      push_status_log(StatusLevel::Success, "書き出しが完了しました: " + fname);
  } else {
    push_status_log(StatusLevel::Error, "書き出しを開始できませんでした: " + std::filesystem::path(path).filename().string());
  }
}

void start_export() {
  auto& plugins = detail::AppMain::Get()->output_plugins;
  if(g_plugin_index < 0 || g_plugin_index >= (int)plugins.size()) return;
  auto* comp = Composition::GetActiveComp();
  if(!g_source && comp == nullptr) return;
  ExportSource src = g_source ? g_source(plugins[g_plugin_index].is_sequence) : composition_source(comp);
  if(!src.video) return;
  if(g_current_frame_only) src.fstart = src.fend = src.current;

  auto& prog            = get_export_progress();
  prog.cancel_requested = false;
  prog.running          = true;
  // runningはsrc(レンダラーや文書の参照)を破棄してから下ろす。終了処理(wait_export_finished)はこれを待つ
  std::thread([plugin = &plugins[g_plugin_index], src = std::move(src), path = std::string(g_path_buf), props = g_props]() mutable {
    try {
      export_thread_func(plugin, std::move(src), path, props);
    } catch(const std::exception& e) { // 別スレッドの例外はアプリごと落とすので、書き出しの失敗として扱う
      push_status_log(StatusLevel::Error, std::string("書き出しに失敗しました: ") + e.what());
    }
    get_export_progress().running = false;
  }).detach();
}

} // namespace

void open_export_window(int plugin_index, ExportSourceFactory source) {
  auto& plugins = detail::AppMain::Get()->output_plugins;
  if(plugin_index < 0 || plugin_index >= (int)plugins.size()) return;
  g_plugin_index = plugin_index;
  g_source       = std::move(source);
  g_props        = plugins[plugin_index].defaults;
}

bool ExportWindow::always_enabled_during_export() const { return true; }

void ExportWindow::Update() {
  static bool was_running = false;
  const bool running      = is_exporting();
  if(was_running && !running) g_plugin_index = -1; // 完了/キャンセルで自動的にウィンドウを閉じる
  was_running = running;
  if(!running && g_plugin_index < 0) return;

  if(ImGui::Begin("エクスポート", &open)) {
    if(running) {
      auto& prog      = get_export_progress();
      const int total = prog.total_frames.load();
      const int done  = prog.current_frame.load();
      ImGui::ProgressBar(total > 0 ? (float)done / (float)total : 1.0f);
      ImGui::Text("%d / %d フレーム", done, total);
      ImGui::TextUnformatted("Escキーでキャンセルできます");
      if(ImGui::Button("キャンセル")) request_cancel_export();
    } else {
      auto& plugins = detail::AppMain::Get()->output_plugins;
      if(g_plugin_index < 0 || g_plugin_index >= (int)plugins.size()) {
        ImGui::TextUnformatted("出力プラグインが選択されていません");
      } else {
        auto& plg = plugins[g_plugin_index];
        ImGui::Text("出力形式: %s", plg.name);
        if(g_source) ImGui::TextUnformatted("対象: ペイントのタイムライン");

        ImGui::InputText("出力先", g_path_buf, sizeof(g_path_buf));
        ImGui::SameLine();
        if(ImGui::Button("...")) {
          std::vector<std::string> exts;
          for(auto* e : plg.extensions)
            if(e && e[0]) exts.push_back(e);
          std::string picked = select_save_file_dialog("エクスポート先を選択", g_path_buf, exts);
          if(!picked.empty()) std::strncpy(g_path_buf, picked.c_str(), sizeof(g_path_buf) - 1);
        }

        ImGui::Checkbox("現在フレームのみ", &g_current_frame_only);
        draw_props_editor(&plg.props, &g_props);

        if(ImGui::Button("エクスポート") && g_path_buf[0] != '\0') start_export();
      }
    }
  }
  ImGui::End();
}

} // namespace mu
