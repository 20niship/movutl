#include <IconsFontAwesome6.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
// --
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <movutl/app/app.hpp>
#include <movutl/app/app_impl.hpp>
#include <movutl/app/export_state.hpp>
#include <movutl/asset/image.hpp>
#include <movutl/asset/project.hpp>
#include <movutl/core/command.hpp>
#include <movutl/core/filesystem.hpp>
#include <movutl/core/logger.hpp>
#include <movutl/core/profiler.hpp>
#include <movutl/core/status_log.hpp>
#include <movutl/core/vector.hpp>
#include <movutl/gui/gui.hpp>
#include <movutl/gui/paint/canvas_input.hpp>
#include <movutl/gui/paint/document_ui.hpp>
#include <movutl/gui/workspace_presets.hpp>
#include <stdio.h>
#include <vector>

#include <GL/glew.h>
#include <GLFW/glfw3.h>

#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <imgui_internal.h>

// ImGui - standalone example application for Glfw + OpenGL 3, using programmable pipeline
// If you are new to ImGui, see examples/README.txt and documentation at the top of imgui.cpp.
static void error_callback(int error, const char* description) { fprintf(stderr, "Error %d: %s\n", error, description); }

namespace mu {

void GUIManager::init() {
  glfwSetErrorCallback(error_callback);
#if defined(__linux__) && defined(GLFW_PLATFORM)
  // ペン入力(XInput2)はX11のウィンドウが必要。WaylandではXWaylandで動く。XWaylandが無い環境はGLFWの自動選択に任せる
  if(const char* display = std::getenv("DISPLAY"); display && *display) glfwInitHint(GLFW_PLATFORM, GLFW_PLATFORM_X11);
#endif

  if(!glfwInit()) {
    LOG_F(ERROR, "Could not initialize GLFW");
    return;
  }

  glfwWindowHint(GLFW_SAMPLES, 4);
#if __APPLE__
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
#else
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 6);
#endif
  // 古い機能を削除したプロファイルを使用するか
  glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE); // To make MacOS happy; should not be needed
  // OpenGLのプロファイルを指定する
  glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

  LOG_F(2, "ImGui::CheckVersion();");
  IMGUI_CHECKVERSION();
  LOG_F(2, "ImGui::CreateContext with docking enabled");
  ImGui::CreateContext();
  ImGui::StyleColorsDark();
  detail::init_workspace_settings();

  // start docking
  ImGuiIO& io = ImGui::GetIO();
  (void)io;
  io.ConfigFlags |= ImGuiConfigFlags_DockingEnable; // | ImGuiConfigFlags_ViewportsEnable;
  io.ConfigFlags |= ImGuiWindowFlags_NoBackground;
  // io.ConfigFlags |= ImGuiConfigFlags_ViewportsEnable;
  io.ConfigDockingWithShift = false;
  io.ConfigDockingNoSplit   = false;

  // MOVUTL_WINDOW_SIZE="1280x1400" で初期サイズを変えられる(画面撮影での動作確認用)
  int win_w = 1280, win_h = 720;
  if(const char* sz = std::getenv("MOVUTL_WINDOW_SIZE")) std::sscanf(sz, "%dx%d", &win_w, &win_h);
  glfw_window = glfwCreateWindow(win_w, win_h, "movutl", NULL, NULL);
  glfwMakeContextCurrent(glfw_window);

  glewInit();
  open_pen_input(glfw_window);

  // Setup ImGui binding
  ImGui_ImplOpenGL3_Init();
  ImGui_ImplGlfw_InitForOpenGL(glfw_window, true);
  glfwSetDropCallback(glfw_window, [](GLFWwindow*, int n, const char** paths) {
    for(int i = 0; i < n; i++) {
      LOG_F(INFO, "drop: %s", paths[i]);
      if(!drop_paint_file(paths[i])) open_file(paths[i]);
    }
  });
  LOG_F(INFO, "glfw drop callback registered");

  const float fontSize      = 18.0f;
  auto font_path            = fs_get_font_path();
  std::string font_fnames[] = {
    fs_get_japanese_font(),
    font_path + "/fa-solid-900.ttf",
  };

  auto font   = io.Fonts->AddFontDefault();
  font->Scale = 1.0f;
  if(font_fnames[0].empty())
    LOG_F(WARNING, "日本語フォントが見つかりません");
  else
    io.FontDefault = io.Fonts->AddFontFromFileTTF(font_fnames[0].c_str(), fontSize, nullptr, io.Fonts->GetGlyphRangesJapanese());

  ImFontConfig config;
  config.MergeMode                    = true;
  config.MergeMode                    = true;
  config.GlyphMinAdvanceX             = fontSize;
  static const ImWchar icons_ranges[] = {ICON_MIN_FA, ICON_MAX_FA, 0};
  io.Fonts->AddFontFromFileTTF(font_fnames[1].c_str(), fontSize * 0.8, &config, icons_ranges);
  LOG_F(2, "[imgui] Building font %s %f", font_fnames[1].c_str(), fontSize);
  io.Fonts->Build();

  detail::init_gui_panels();
}

ImVec4 clear_color = ImColor(20, 20, 20);

namespace detail {

void gui_new_frame() {
  MOVUTL_ZONE_SCOPED_N("gui_new_frame");
  auto window = GUIManager::Get()->glfw_window;

  bool should_close               = glfwWindowShouldClose(window);
  GUIManager::Get()->should_close = should_close;

  glfwPollEvents();
  {
    // タイトルは変化したときだけ更新する(毎フレームのglfwSetWindowTitleを避ける)
    static std::string last_title;
    auto pj           = Project::Get();
    std::string title = "movutl - " + ((pj && !pj->path.empty()) ? std::filesystem::path(pj->path).filename().string() : std::string("(無題)"));
    if(status_log_dirty()) title += " *";
    if(title != last_title) {
      glfwSetWindowTitle(window, title.c_str());
      last_title = title;
    }
  }
  switch_pending_workspace();
  ImGui_ImplOpenGL3_NewFrame();
  ImGui_ImplGlfw_NewFrame();
  ImGui::NewFrame();

  render_main_menu_bar();

  // メインメニューバーとステータスバー(固定フッター)を除く領域をドッキングスペースとする
  const ImGuiViewport* viewport = ImGui::GetMainViewport();
  const float footer_height     = ImGui::GetFrameHeight();
  const ImVec2 dock_pos         = viewport->WorkPos;
  const ImVec2 dock_size(viewport->WorkSize.x, viewport->WorkSize.y - footer_height);

  static ImGuiID main_dockspace_id = 0;
  if(main_dockspace_id == 0) main_dockspace_id = ImGui::GetID("MainDockSpace");

  ImGui::SetNextWindowPos(dock_pos);
  ImGui::SetNextWindowSize(dock_size);
  ImGui::SetNextWindowViewport(viewport->ID);

  const auto c = ImGui::GetStyle().Colors;
  ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(c[ImGuiCol_WindowBg].x, c[ImGuiCol_WindowBg].y, c[ImGuiCol_WindowBg].z, 0.0f));
  ImGui::PushStyleColor(ImGuiCol_DockingEmptyBg, ImVec4(c[ImGuiCol_DockingEmptyBg].x, c[ImGuiCol_DockingEmptyBg].y, c[ImGuiCol_DockingEmptyBg].z, 0.0f));
  ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
  ImGui::Begin("##MainDockHost", nullptr, ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNavFocus | ImGuiWindowFlags_NoBackground);
  ImGui::PopStyleVar(3);
  auto app               = GUIManager::Get();
  const bool first_frame = app->dockspace_id == 0;
  app->dockspace_id      = ImGui::DockSpace(main_dockspace_id, ImVec2(0.0f, 0.0f));
  ImGui::End();
  ImGui::PopStyleColor(2);

  render_status_bar();

  if(first_frame) init_first_frame_layout();
  if(app->rebuild_layout) {
    app->rebuild_layout = false;
    build_workspace_layout();
  }
}

void gui_render_to_screen() {
  MOVUTL_ZONE_SCOPED_N("gui_render_to_screen");
  auto window = GUIManager::Get()->glfw_window;
  int display_w, display_h;
  glfwGetFramebufferSize(window, &display_w, &display_h);
  glViewport(0, 0, display_w, display_h);
  glClearColor(clear_color.x, clear_color.y, clear_color.z, clear_color.w);
  glClear(GL_COLOR_BUFFER_BIT);
  ImGui::Render();
  _Vec<int, 2> window_size;
  glfwGetFramebufferSize(window, &window_size[0], &window_size[1]);
  ImGui::SetNextWindowBgAlpha(0.35f);
  glViewport(0, 0, window_size[0], window_size[1]);
  ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

  glfwSwapBuffers(window);
}

} // namespace detail

Ref<Image> capture_screen() {
  auto window = GUIManager::Get()->glfw_window;
  if(!window) return nullptr;
  int w, h;
  glfwGetFramebufferSize(window, &w, &h);
  if(w <= 0 || h <= 0) return nullptr;

  glReadBuffer(GL_FRONT); // 直近にswapされた(=表示中の)バッファを読む
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  std::vector<uint8_t> buf((size_t)w * h * 4);
  glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, buf.data());

  auto img       = cutil::make_ref<Image>(w, h);
  img->has_alpha = false;
  // OpenGLは画像を下から上に読み出すため、Y反転してコピーする
  for(int y = 0; y < h; y++) std::memcpy(&img->data()[(size_t)(h - 1 - y) * w], &buf[(size_t)y * w * 4], (size_t)w * 4);
  img->dirty();
  return img;
}

void update() {
  MOVUTL_ZONE_SCOPED_N("mu::update");
  {
    MOVUTL_ZONE_SCOPED_N("sleep");
    std::this_thread::sleep_for(std::chrono::milliseconds(3));
  }
  { // gui thread
    detail::gui_new_frame();
    poll_canvas_input();
    detail::process_command_shortcuts();
    detail::AppMain::Get()->update_frame_impl();
    tick_running_commands();
    detail::update_gui_panels();
    detail::gui_render_to_screen();
  }

  { // レンダーワーカーへのenqueueとキャッシュ済みフレームの取得のみ(実際のレンダリングはバックグラウンドスレッドで行う)
    detail::update_renderer_thread();
    detail::update_audio_thread();
  }
  MOVUTL_FRAME_MARK;
}

void GUIManager::terminate() {
  wait_export_finished(); // 書き出しスレッドがアプリの破棄後もレンダリングやエンコードを続けると落ちる
  detail::AppMain::Get()->render_pool.stop();
  detail::AppMain::Get()->audio_worker.stop();
  detail::AppMain::Get()->audio_player.stop();
  if(const char* ini = ImGui::GetIO().IniFilename) ImGui::SaveIniSettingsToDisk(ini); // 直前の配置変更も残す
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  glfwTerminate();
}

void terminate() { GUIManager::Get()->terminate(); }

bool should_terminate() {
  auto* gui = GUIManager::Get();
  if(gui->should_close && !confirm_quit()) { // 未保存のキャンバスがある
    gui->should_close = false;
    glfwSetWindowShouldClose(gui->glfw_window, GLFW_FALSE);
  }
  return gui->should_close;
}

GUIManager* GUIManager::singleton_ = nullptr;

} // namespace mu
