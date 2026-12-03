#include <imgui.h>
// --
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <movutl/app/app.hpp>
#include <movutl/asset/paint.hpp>
#include <movutl/asset/project.hpp>
#include <movutl/core/command.hpp>
#include <movutl/core/filesystem.hpp>
#include <movutl/core/platform.hpp>
#include <movutl/core/status_log.hpp>
#include <movutl/format/layered.hpp>
#include <movutl/gui/gui.hpp>
#include <movutl/gui/paint/adjust_panel.hpp>
#include <movutl/gui/paint/document_ui.hpp>
#include <movutl/gui/paint/editor_state.hpp>
#include <movutl/gui/widgets.hpp>
#include <movutl/gui/workspace_presets.hpp>
#include <movutl/paint/paint_image.hpp>

#include <GLFW/glfw3.h>

namespace mu {

namespace {

namespace fs = std::filesystem;
using Action = std::function<void()>;

enum class Dialog { None, NewSize, Path, Confirm, ImageSize, CanvasSize };
Dialog requested = Dialog::None; // 次のdraw_document_dialogs()で開く

int new_size[2] = {1920, 1080};

char path_buf[1024] = "";
bool path_for_save  = false;
bool path_export    = false; // PSD/ORAの書き出し先
bool overwrite_ok   = false; // 上書きの確認済み
std::string overwrite_path;
std::function<void(const std::string&)> on_path;
std::string path_label;
bool path_image  = false; // 画像(PNG/JPEG)の書き出し先
int jpeg_quality = 92;

int size_edit[2]    = {0, 0}; // 画像解像度/キャンバスサイズの入力
int size_anchor     = 4;      // キャンバスサイズの基準点(0〜8。左上から)
bool size_keep      = true;   // 画像解像度の縦横比固定
int resample_choice = 0;      // PaintDocument::Resampleの順

std::string confirm_message;
const char* confirm_ok = "破棄して続行";
Action on_save_then_continue; // 空なら「保存して続行」を出さない
Action on_continue;
bool quit_approved = false;

std::string file_name(const std::string& path) { return fs::path(path).filename().string(); }

// 変換で変わった/落ちた情報を1件にまとめて知らせる
void push_format_warnings(const std::string& title, const std::vector<std::string>& warnings) {
  if(warnings.empty()) return;
  std::string m = title + ": " + warnings.front();
  for(size_t i = 1; i < warnings.size(); i++) m += " / " + warnings[i];
  push_status_log(StatusLevel::Warning, m);
}

void choose_path(bool for_save, std::function<void(const std::string&)> next, bool as_export = false, bool image = false) {
  const auto& source = paint_editor().image_source;
#if defined(MOVUTL_PLATFORM_WINDOWS) || defined(MOVUTL_PLATFORM_MACOS)
  const std::string path = image       ? select_save_file_dialog("画像を書き出し", "untitled.png", {"png", "jpg"})
                           : as_export ? select_save_file_dialog("PSD / ORA を書き出し", "untitled.psd", {"psd", "ora"})
                           : for_save  ? select_save_file_dialog("名前を付けて保存", "untitled.mup", {"mup"})
                                       : select_file_dialog("開く", {"mup", "psd", "ora", "png", "jpg", "jpeg"});
  if(!path.empty()) next(path);
#else
  // ponytail: LinuxはOSのファイルダイアログが未実装なのでパス入力。file_dialog.cppに実装されたらこの分岐を消す
  const auto& current = paint_editor().path();
  const char* home    = std::getenv("HOME");
  std::string initial = !current.empty() ? current : std::string(home ? home : ".") + (for_save ? "/untitled.mup" : "/");
  // 画像から作った文書は、元の画像の隣を初期値にする(書き出しは元と違う名前)
  if(for_save && current.empty() && !source.empty()) initial = fs::path(source).replace_extension(".mup").string();
  if(image) {
    const fs::path base = initial;
    initial             = (base.parent_path() / (base.stem().string() + (source.empty() ? ".png" : is_jpeg_path(source) ? "_export.jpg" : "_export.png"))).string();
  } else if(as_export) {
    initial = fs::path(initial).replace_extension(".psd").string();
  }
  path_image = image;
  path_label = image ? "書き出し先のパス (.png / .jpg)" : as_export ? "書き出し先のパス (.psd / .ora)" : for_save ? "保存先のパス (.mup)" : "開くファイルのパス (.mup / .psd / .ora / .png / .jpg)";
  std::snprintf(path_buf, sizeof(path_buf), "%s", initial.c_str());
  path_for_save = for_save;
  path_export   = as_export;
  overwrite_ok  = false;
  on_path       = std::move(next);
  requested     = Dialog::Path;
#endif
}

void export_document(const std::string& path) {
  if(!paint_editor().doc()) return;
  paint_editor().commit_transform(); // 変形の途中の画素をそのまま書き出さない
  const LayeredExport r = export_layered(*paint_editor().doc(), path);
  if(!r.ok) {
    push_status_log(StatusLevel::Error, "書き出せませんでした: " + file_name(path) + " (" + r.error + ")");
    return;
  }
  push_status_log(StatusLevel::Success, "書き出しました: " + file_name(path));
  push_format_warnings("書き出しで失われた情報があります", r.warnings);
}

void confirm(std::string message, Action save_then_continue, Action next, const char* ok = "破棄して続行");

void write_image_file(const std::string& path) {
  if(paint_editor().export_image(path, jpeg_quality))
    push_status_log(StatusLevel::Success, "書き出しました: " + file_name(path));
  else
    push_status_log(StatusLevel::Error, "画像を書き出せませんでした: " + file_name(path));
}

// 開いた元の画像を上書きする時は、経路(ダイアログ/コマンド)によらず確認する
void export_image(const std::string& path) {
  std::error_code ec;
  const std::string source = paint_editor().image_source;
  if(!source.empty() && fs::equivalent(path, source, ec))
    confirm("元の画像「" + file_name(source) + "」を上書きします。元の画像には戻せません。", {}, [path] { write_image_file(path); }, "上書き");
  else
    write_image_file(path);
}

void place_image(const std::string& path) {
  if(paint_editor().place_image(path))
    push_status_log(StatusLevel::Success, "配置しました: " + file_name(path));
  else
    push_status_log(StatusLevel::Error, "画像を配置できませんでした: " + file_name(path));
}

void write_document(const std::string& path, const Action& then) {
  // PSD/ORAは情報が落ちるので書き出し扱いにして、保存先は変えず続きの操作(破棄)もしない
  if(is_layered_path(path)) return export_document(path);
  if(is_image_path(path)) return export_image(path);
  if(!paint_editor().save_as(path)) {
    push_status_log(StatusLevel::Error, "保存できませんでした: " + path);
    return;
  }
  push_status_log(StatusLevel::Success, "保存しました: " + file_name(path));
  if(then) then();
}

// 保存先が未定かas_newなら保存先を聞く。thenは保存に成功した時だけ呼ぶ
bool save_document(bool as_new, Action then = {}) {
  auto& st = paint_editor();
  if(!st.doc()) return false;
  if(!as_new && !st.path().empty())
    write_document(st.path(), then);
  else
    choose_path(true, [then](const std::string& p) { write_document(p, then); });
  return true;
}

void confirm(std::string message, Action save_then_continue, Action next, const char* ok) {
  confirm_ok            = ok;
  confirm_message       = std::move(message);
  on_save_then_continue = std::move(save_then_continue);
  on_continue           = std::move(next);
  requested             = Dialog::Confirm;
}

// 未保存のキャンバスを破棄する操作の前に確認する
void guard_document(Action next) {
  if(!paint_editor().modified() || paint_editor().shared()) return next();
  confirm("キャンバスの変更は保存されていません。", [next] { save_document(false, next); }, next);
}

void open_document(const std::string& path) {
  guard_document([path] {
    std::vector<std::string> warnings;
    if(is_layered_path(path)) {
      LayeredImport r = import_layered(path);
      if(!r.doc) {
        push_status_log(StatusLevel::Error, "開けませんでした: " + file_name(path) + " (" + r.error + ")");
        return;
      }
      warnings = std::move(r.warnings);
      paint_editor().adopt(std::move(r.doc), path);
    } else if(is_image_path(path) ? !paint_editor().open_image(path) : !paint_editor().open(path)) {
      push_status_log(StatusLevel::Error, "開けませんでした: " + path);
      return;
    }
    if(!detail::is_paint_workspace()) apply_workspace(is_image_path(path) ? "Photo" : "Illust");
    push_status_log(StatusLevel::Success, "開きました: " + file_name(path));
    push_format_warnings("読み込めなかった情報があります", warnings);
  });
}

struct DocumentCommand final : mCommand {
  explicit DocumentCommand(bool (*fn)(const std::string&)) : fn_(fn) {}
  CommandStatus on_start() override { return fn_(arg) ? CommandStatus::Finished : CommandStatus::Failed; }
  bool (*fn_)(const std::string&);
};

void draw_new_size() {
  if(!ImGui::BeginPopupModal("新規キャンバス", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) return;
  ImGui::InputInt2("幅 x 高さ (px)", new_size);
  constexpr int presets[][2]    = {{1920, 1080}, {2480, 3508}, {4096, 4096}, {1280, 720}};
  constexpr const char* names[] = {"1920x1080", "A4 300dpi", "4096x4096", "1280x720"};
  for(int i = 0; i < 4; i++) {
    if(i) ImGui::SameLine();
    if(ImGui::Button(names[i])) std::copy_n(presets[i], 2, new_size);
  }
  for(int& v : new_size) v = std::clamp(v, 1, PaintEditorState::kMaxCanvasSize);
  ImGui::Separator();
  if(ImGui::Button("作成") || ImGui::IsKeyPressed(ImGuiKey_Enter, false)) {
    paint_editor().new_document(new_size[0], new_size[1]);
    ImGui::CloseCurrentPopup();
  }
  ImGui::SameLine();
  if(ImGui::Button("キャンセル") || ImGui::IsKeyPressed(ImGuiKey_Escape, false)) ImGui::CloseCurrentPopup();
  ImGui::EndPopup();
}

void draw_path() {
  if(!ImGui::BeginPopupModal("キャンバスのファイル", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) return;
  ImGui::TextUnformatted(path_label.c_str());
  if(ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
  ImGui::SetNextItemWidth(520);
  const bool enter = ImGui::InputText("##path", path_buf, sizeof(path_buf), ImGuiInputTextFlags_EnterReturnsTrue);

  std::string path = path_buf;
  if(const char* home = std::getenv("HOME"); home && path.rfind("~/", 0) == 0) path = home + path.substr(1);
  if(path_for_save && !path.empty() && !fs::path(path).has_extension()) path += path_image ? ".png" : path_export ? ".psd" : ".mup";
  if(path_image && is_jpeg_path(path)) ImGui::SliderInt("JPEG の画質", &jpeg_quality, 1, 100);
  std::error_code ec;
  const bool exists = path_for_save && path != paint_editor().path() && fs::exists(path, ec);
  if(overwrite_ok && path != overwrite_path) overwrite_ok = false;
  if(overwrite_ok) ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.3f, 1.0f), "同じ名前のファイルがあります。もう一度押すと上書きします。");

  const char* label = !path_for_save ? "開く" : overwrite_ok ? "上書き保存" : path_export ? "書き出し" : "保存";
  if(ImGui::Button(label) || enter) {
    if(path.empty() || fs::is_directory(path, ec)) {
      push_status_log(StatusLevel::Warning, "ファイル名を指定してください");
    } else if(exists && !overwrite_ok) {
      overwrite_ok   = true;
      overwrite_path = path;
    } else {
      ImGui::CloseCurrentPopup();
      std::exchange(on_path, {})(path);
    }
  }
  ImGui::SameLine();
  if(ImGui::Button("キャンセル") || ImGui::IsKeyPressed(ImGuiKey_Escape, false)) ImGui::CloseCurrentPopup();
  ImGui::EndPopup();
}

// OKとキャンセルのボタン。どちらかを押したらtrue
bool ok_cancel(bool& accepted) {
  ImGui::Separator();
  accepted = ImGui::Button("OK") || ImGui::IsKeyPressed(ImGuiKey_Enter, false);
  ImGui::SameLine();
  const bool cancel = ImGui::Button("キャンセル") || ImGui::IsKeyPressed(ImGuiKey_Escape, false);
  return accepted || cancel;
}

void draw_image_size() {
  if(!ImGui::BeginPopupModal("画像解像度", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) return;
  auto& st                 = paint_editor();
  const PaintDocument& doc = *st.doc();
  ImGui::Text("現在: %d x %d px", doc.width(), doc.height());
  // 比率固定は元の大きさから計算する(入力のたびに丸め誤差が積もらないように)
  if(ImGui::InputInt("幅 (px)", &size_edit[0]) && size_keep) size_edit[1] = (int)std::lround((double)size_edit[0] * doc.height() / doc.width());
  if(ImGui::InputInt("高さ (px)", &size_edit[1]) && size_keep) size_edit[0] = (int)std::lround((double)size_edit[1] * doc.width() / doc.height());
  for(int& v : size_edit) v = std::clamp(v, 1, PaintEditorState::kMaxCanvasSize);
  ImGui::Checkbox("縦横比を固定", &size_keep);
  ImGui::Combo("再サンプル", &resample_choice, "自動\0ニアレストネイバー\0バイリニア\0バイキュービック\0");
  if(bool ok = false; ok_cancel(ok)) {
    if(ok) st.resize_image(size_edit[0], size_edit[1], (PaintDocument::Resample)resample_choice);
    ImGui::CloseCurrentPopup();
  }
  ImGui::EndPopup();
}

void draw_canvas_size() {
  if(!ImGui::BeginPopupModal("キャンバスサイズ", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) return;
  auto& st                 = paint_editor();
  const PaintDocument& doc = *st.doc();
  ImGui::Text("現在: %d x %d px", doc.width(), doc.height());
  ImGui::InputInt("幅 (px)", &size_edit[0]);
  ImGui::InputInt("高さ (px)", &size_edit[1]);
  for(int& v : size_edit) v = std::clamp(v, 1, PaintEditorState::kMaxCanvasSize);
  ImGui::TextUnformatted("基準位置");
  if(int picked = 0; wd_grid9("##anchor", size_anchor, &picked)) size_anchor = picked;
  if(size_edit[0] < doc.width() || size_edit[1] < doc.height()) ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.3f, 1.0f), "はみ出す部分は切り落とされます(取り消しできます)");
  if(bool ok = false; ok_cancel(ok)) {
    // 基準の位置が動かないように中身をずらす(0:左/上、1:中央、2:右/下)
    if(ok) st.resize_canvas(size_edit[0], size_edit[1], (size_edit[0] - doc.width()) * (size_anchor % 3) / 2, (size_edit[1] - doc.height()) * (size_anchor / 3) / 2);
    ImGui::CloseCurrentPopup();
  }
  ImGui::EndPopup();
}

void draw_confirm() {
  const std::string title = std::string(std::string(confirm_ok) == "上書き" ? "上書きの確認" : "未保存の変更") + "###doc_confirm";
  if(!ImGui::BeginPopupModal(title.c_str(), nullptr, ImGuiWindowFlags_AlwaysAutoResize)) return;
  ImGui::TextUnformatted(confirm_message.c_str());
  ImGui::Separator();
  Action run;
  if(on_save_then_continue) {
    if(ImGui::Button("保存して続行")) run = on_save_then_continue;
    ImGui::SameLine();
  }
  if(ImGui::Button(confirm_ok)) run = on_continue;
  ImGui::SameLine();
  const bool cancel = ImGui::Button("キャンセル") || ImGui::IsKeyPressed(ImGuiKey_Escape, false);
  if(run || cancel) ImGui::CloseCurrentPopup();
  ImGui::EndPopup();
  if(run) run();
}

} // namespace

void draw_document_dialogs() {
  switch(std::exchange(requested, Dialog::None)) {
    case Dialog::NewSize: ImGui::OpenPopup("新規キャンバス"); break;
    case Dialog::Path: ImGui::OpenPopup("キャンバスのファイル"); break;
    case Dialog::Confirm: ImGui::OpenPopup("###doc_confirm"); break;
    case Dialog::ImageSize: ImGui::OpenPopup("画像解像度"); break;
    case Dialog::CanvasSize: ImGui::OpenPopup("キャンバスサイズ"); break;
    case Dialog::None: break;
  }
  draw_new_size();
  draw_path();
  draw_confirm();
  draw_image_size();
  draw_canvas_size();
}

void draw_paint_menus() {
  auto& st = paint_editor();
  if(ImGui::BeginMenu("イメージ", st.doc() != nullptr)) {
    if(ImGui::MenuItem("画像解像度...", "Ctrl+Alt+I")) run_command("paint_image_size");
    if(ImGui::MenuItem("キャンバスサイズ...", "Ctrl+Alt+C")) run_command("paint_canvas_size");
    ImGui::Separator();
    if(ImGui::MenuItem("切り抜き(選択範囲)", nullptr, false, st.doc()->selection() != nullptr)) run_command("paint_crop_selection");
    if(ImGui::MenuItem("切り抜きツール", "Shift+C")) run_command("paint_tool_crop");
    ImGui::EndMenu();
  }
  if(ImGui::BeginMenu("レイヤー", st.doc() != nullptr)) {
    if(ImGui::BeginMenu("新規色調補正レイヤー")) {
      if(AdjustType type; adjustment_menu_items(type)) st.add_adjustment(type);
      ImGui::EndMenu();
    }
    if(ImGui::MenuItem("新規ラスターレイヤー", "Ctrl+Shift+N")) run_command("paint_new_layer");
    if(ImGui::MenuItem("画像を配置...")) run_command("paint_place_image");
    ImGui::EndMenu();
  }
}

bool drop_paint_file(const std::string& path) {
  if(!detail::is_paint_workspace() || !is_image_path(path)) return false;
  // 何も描いていない新規文書なら開き、作業中の文書があればレイヤーとして配置する
  if(paint_editor().pristine())
    open_document(path);
  else
    place_image(path);
  return true;
}

bool confirm_quit() {
  if(quit_approved) return true;
  const bool canvas = paint_editor().modified() && !paint_editor().shared();
  if(!canvas && !has_unsaved_project_paint()) return true;
  static Action quit;
  quit = [] {
    quit_approved = true;
    glfwSetWindowShouldClose(GUIManager::Get()->glfw_window, GLFW_TRUE);
  };
  // キャンバスの確認の後に、プロジェクトのペイントを確認する
  static Action ask_project;
  ask_project = [] {
    if(!has_unsaved_project_paint()) return quit();
    const Action save = has_project_path() ? Action([] {
      if(save_project()) quit();
    })
                                           : Action();
    confirm(save ? "プロジェクトのペイントの変更は保存されていません。終了しますか。" : "プロジェクトのペイントの変更は保存されていません(保存先が未定のプロジェクトは、先にプロジェクトを保存してください)。終了しますか。", save, quit);
  };
  if(!canvas)
    ask_project();
  else
    confirm("キャンバスの変更は保存されていません。終了しますか。", [] { save_document(false, ask_project); }, ask_project);
  return false;
}

bool edit_paint_entity(const Ref<Entity>& e) {
  if(!e || e->getType() != EntityType_Paint) return false;
  auto* paint    = static_cast<PaintEntt*>(e.get());
  const auto doc = paint->document();
  if(!doc) {
    push_status_log(StatusLevel::Error, "ペイントのファイルを読み込めません: " + paint->path_);
    return false;
  }
  const Action open = [e] {
    pause();
    if(!paint_editor().attach(e)) {
      push_status_log(StatusLevel::Error, "ペイントを開けませんでした");
      return;
    }
    apply_workspace("Anime");
  };
  if(doc.get() == paint_editor().doc())
    open();
  else
    guard_document(open);
  return true;
}

namespace detail {

void register_document_commands() {
  const auto add = [](CommandInfo info, bool (*fn)(const std::string&)) { register_command<DocumentCommand>(std::move(info), fn); };
  add({"paint_new", "新規キャンバス", "大きさを指定して新しいキャンバスを作る", "ctrl+n", {}, "paint"}, [](const std::string&) {
    guard_document([] { requested = Dialog::NewSize; });
    return true;
  });
  add({"paint_place_image", "画像を配置", "PNG/JPEGを新しいレイヤーとして配置する", "", {}, "paint"}, [](const std::string& path) {
    if(!paint_editor().doc()) return false;
    if(path.empty()) {
      choose_path(false, place_image);
      path_label = "配置する画像のパス (.png / .jpg)";
    } else {
      place_image(path);
    }
    return true;
  });
  add({"paint_export_image", "画像を書き出し", "キャンバスをPNG/JPEGに書き出す", "", {}, "paint"}, [](const std::string& path) {
    if(!paint_editor().doc()) return false;
    if(path.empty())
      choose_path(true, export_image, true, true);
    else
      export_image(path);
    return true;
  });
  static const auto open_size = [](Dialog d) {
    const PaintDocument* doc = paint_editor().doc();
    if(!doc) return false;
    size_edit[0] = doc->width();
    size_edit[1] = doc->height();
    size_anchor  = 4;
    requested    = d;
    return true;
  };
  add({"paint_image_size", "画像解像度", "画像全体を拡大縮小する", "ctrl+alt+i", {}, "paint"}, [](const std::string&) { return open_size(Dialog::ImageSize); });
  add({"paint_canvas_size", "キャンバスサイズ", "キャンバスの大きさを変える(中身は拡大縮小しない)", "ctrl+alt+c", {}, "paint"}, [](const std::string&) { return open_size(Dialog::CanvasSize); });
  add({"paint_open", "キャンバスを開く", ".mup / .psd / .ora / PNG / JPEG ファイルを開く", "ctrl+o", {"mup", "psd", "ora"}, "paint"}, [](const std::string& path) {
    if(path.empty())
      choose_path(false, open_document);
    else
      open_document(path);
    return true;
  });
  add({"paint_save", "キャンバスを保存", "キャンバスを.mupに保存する", "ctrl+s", {}, "paint"}, [](const std::string&) { return save_document(false); });
  add({"paint_save_as", "キャンバスに名前を付けて保存", "キャンバスを別名の.mupに保存する", "ctrl+shift+s", {}, "paint"}, [](const std::string&) { return save_document(true); });
  add({"paint_export_layered", "PSD / ORA を書き出し", "キャンバスをレイヤーを保ったまま.psdか.oraに書き出す", "", {}, "paint"}, [](const std::string& path) {
    if(!paint_editor().doc()) return false;
    if(path.empty())
      choose_path(true, export_document, true);
    else
      export_document(path);
    return true;
  });
  add({"new_project_cmd", "新規プロジェクト", "新しいプロジェクトを作成する", "ctrl+n"}, [](const std::string&) {
    // dirtyはコマンド経由の変更しか追わない(追加/移動/インスペクタ編集は漏れる)ので、中身があれば必ず確認する
    const auto* pj         = Project::Get();
    const bool has_content = !pj->entities.empty() || std::any_of(pj->compos_.begin(), pj->compos_.end(), [](const auto& c) { return !c->get_all_entities().empty(); });
    if(status_log_dirty() || has_content)
      confirm("現在のプロジェクトを破棄します。保存していない変更は失われます。", {}, new_project);
    else
      new_project();
    return true;
  });
}

} // namespace detail
} // namespace mu
