// アニメのタイムライン(ドープシート)。操作はすべてpaint_editor()経由
#include <IconsFontAwesome6.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <movutl/core/status_log.hpp>
#include <movutl/gui/paint/cel_timeline_panel.hpp>
#include <movutl/gui/paint/palettes.hpp>
#include <movutl/gui/workspace_presets.hpp>

namespace mu {
namespace {

// ドラッグで移動するもの。どれも無ければframe<0
struct Cell {
  LayerId folder = 0; // セル指定
  int frame      = -1;
  bool camera    = false; // カメラのキー
  int audio      = -1;    // 音声トラックの添字
};

constexpr struct {
  AniInterpType type;
  const char* name;
} kCameraEases[] = {{LINEAR, "等速"}, {EaseInOutSine, "ゆっくり開始・終了"}, {EaseInSine, "ゆっくり開始"}, {EaseOutSine, "ゆっくり終了"}};

class CelTimelinePanel final : public UIPanel {
public:
  void Update() override;

private:
  void toolbar(PaintEditorState& st, PaintDocument& d);
  void sheet(PaintEditorState& st, PaintDocument& d);
  void cel_menu(PaintEditorState& st, const PaintDocument& d, LayerId folder);
  void camera_button(PaintEditorState& st, PaintDocument& d);
  void camera_key_menu(PaintEditorState& st, const PaintCamera& c, int frame);
  void audio_button(PaintEditorState& st, PaintDocument& d);

  int fps_ = 24, frames_ = 24; // 設定ポップアップで編集中の値
  Cell press_;                 // 押し始めたセル指定(ドラッグで移動)
  LayerId menu_folder_ = 0;
  int shown_frame_     = -1; // 表示位置を合わせ済みのフレーム
  int menu_frame_      = 0;
  int menu_audio_      = 0;
  std::optional<CameraPose> camera_input_; // 数値を操作中の値
  char audio_path_[512] = {};
  std::optional<float> audio_volume_; // スライダーを操作中の値
};

bool button(const char* label, const char* tip, bool enabled = true) {
  flow_same_line(ImGui::CalcTextSize(label, nullptr, true).x + ImGui::GetStyle().FramePadding.x * 2);
  ImGui::BeginDisabled(!enabled);
  const bool clicked = ImGui::Button(label);
  ImGui::EndDisabled();
  if(tip) ImGui::SetItemTooltip("%s", tip);
  return clicked;
}

// folder直下のセルを選んで現在のフレームに指定する
void CelTimelinePanel::cel_menu(PaintEditorState& st, const PaintDocument& d, LayerId folder) {
  const PaintLayer* f = d.find(folder);
  if(!f || f->children.empty()) {
    ImGui::TextDisabled("セルがありません");
    return;
  }
  const LayerId current = d.timeline() ? d.timeline()->cel_at(folder, d.frame()) : 0;
  LayerId picked        = 0;
  if(ImGui::MenuItem("空セル(何も表示しない)", nullptr, current == kEmptyCel)) picked = kEmptyCel;
  for(const auto& c : f->children) {
    ImGui::PushID((int)c.id);
    if(ImGui::MenuItem(c.name.c_str(), nullptr, c.id == current)) picked = c.id;
    ImGui::PopID();
  }
  if(picked) st.expose_cel(folder, picked);
}

// frameのキーに対する操作(ツールバーと右クリックメニュー)
void CelTimelinePanel::camera_key_menu(PaintEditorState& st, const PaintCamera& c, int frame) {
  const bool has = c.clip.has_key_at((uint32_t)frame);
  if(ImGui::MenuItem("キーを追加", nullptr, false, !has)) edit_paint_timeline(st, "カメラのキーを追加", [&](PaintTimeline& t) { t.camera->set_key(frame, t.camera->pose(frame)); });
  if(ImGui::MenuItem("キーを削除", nullptr, false, has && c.clip.has_animation())) edit_paint_timeline(st, "カメラのキーを削除", [&](PaintTimeline& t) { t.camera->clip.erase_keyframe((uint32_t)frame); });
  // 補間はframeを含む区間の開始キーが持つ
  const uint32_t key = c.clip.keys[c.clip.segment_index((uint32_t)frame)].frame_;
  if(ImGui::BeginMenu("次のキーまでの補間", c.clip.has_animation())) {
    for(const auto& e : kCameraEases)
      if(ImGui::MenuItem(e.name, nullptr, c.clip.get_ease_type(key) == e.type)) edit_paint_timeline(st, "カメラの補間", [&](PaintTimeline& t) { t.camera->clip.set_ease_type(key, e.type); });
    ImGui::EndMenu();
  }
}

void CelTimelinePanel::camera_button(PaintEditorState& st, PaintDocument& d) {
  if(button(ICON_FA_VIDEO " 2Dカメラ", d.timeline()->camera ? "2Dカメラの設定" : "2Dカメラを追加する。書き出しと動画編集にはカメラ枠の中が映ります")) {
    if(!d.timeline()->camera && edit_paint_timeline(st, "2Dカメラを追加", [](PaintTimeline& t) { t.camera.emplace(); })) paint_camera_editing() = true;
    ImGui::OpenPopup("##camera");
  }
  if(!ImGui::BeginPopup("##camera")) {
    camera_input_.reset();
    return;
  }
  const PaintTimeline* t = d.timeline();
  if(t && t->camera) {
    const int frame = d.frame();
    ImGui::Checkbox("キャンバスでカメラ枠を操作", &paint_camera_editing());
    ImGui::SetItemTooltip("枠の中をドラッグで移動、四隅で拡大縮小、上の丸で回転。操作中は描けません");
    CameraPose p  = camera_input_ ? *camera_input_ : t->camera->pose(frame);
    float percent = p.scale * 100.0f;
    bool active = false, done = false;
    const auto input = [&](const char* label, float* v, float speed) {
      ImGui::SetNextItemWidth(140);
      ImGui::DragFloat(label, v, speed, 0, 0, "%.1f");
      active |= ImGui::IsItemActive();
      done |= ImGui::IsItemDeactivatedAfterEdit();
    };
    input("位置X", &p.x, 1.0f);
    input("位置Y", &p.y, 1.0f);
    input("枠の大きさ(%)", &percent, 0.5f);
    input("回転(度)", &p.angle, 0.5f);
    p.scale = std::clamp(percent / 100.0f, PaintCamera::kMinScale, PaintCamera::kMaxScale);
    if(done) edit_paint_timeline(st, "2Dカメラ", [&](PaintTimeline& n) { n.camera->set_key(frame, p); });
    if(active && !done)
      camera_input_ = p;
    else
      camera_input_.reset();
    ImGui::Separator();
    camera_key_menu(st, *d.timeline()->camera, frame);
    ImGui::Separator();
    if(d.timeline()->camera && ImGui::MenuItem("2Dカメラを削除")) edit_paint_timeline(st, "2Dカメラを削除", [](PaintTimeline& n) { n.camera.reset(); });
  }
  ImGui::EndPopup();
}

void CelTimelinePanel::audio_button(PaintEditorState& st, PaintDocument& d) {
  if(button(ICON_FA_MUSIC " 音声", "タイムラインに音声ファイルを置く")) ImGui::OpenPopup("##audio");
  if(!ImGui::BeginPopup("##audio")) return;
  ImGui::SetNextItemWidth(320);
  const bool enter = ImGui::InputTextWithHint("##path", "音声ファイルのパス(WAV/MP3など)", audio_path_, sizeof(audio_path_), ImGuiInputTextFlags_EnterReturnsTrue);
  ImGui::SameLine();
  if(ImGui::Button("追加") || enter) {
    std::error_code ec;
    const std::string path = std::filesystem::absolute(audio_path_, ec).string();
    PaintTimeline probe;
    probe.audio = {{path}};
    if(std::filesystem::is_regular_file(path, ec) && make_paint_audio(probe)->clips[0]->get_info().audio_n > 0) {
      edit_paint_timeline(st, "音声を追加", [&](PaintTimeline& t) { t.audio.push_back({path, d.frame()}); });
      audio_path_[0] = '\0';
    } else {
      push_status_log(StatusLevel::Error, std::string("音声を読み込めません: ") + audio_path_);
    }
  }
  const PaintTimeline* t = d.timeline();
  if(t && t->audio.empty()) ImGui::TextDisabled("現在のフレームから鳴る位置に追加します。行はドラッグで移動できます");
  ImGui::EndPopup();
}

void CelTimelinePanel::toolbar(PaintEditorState& st, PaintDocument& d) {
  const PaintTimeline* t = d.timeline();
  if(button(t ? ICON_FA_GEAR "##settings" : ICON_FA_FILM " 新規タイムライン", t ? "タイムライン設定(フレームレート、フレーム数)" : "フレームレートとフレーム数を指定する")) {
    fps_    = t ? t->fps : 24;
    frames_ = t ? t->frame_count : 24;
    ImGui::OpenPopup("##timeline_settings");
  }
  if(ImGui::BeginPopup("##timeline_settings")) {
    ImGui::SetNextItemWidth(120);
    ImGui::InputInt("フレームレート(fps)", &fps_);
    ImGui::SetNextItemWidth(120);
    ImGui::InputInt("フレーム数", &frames_);
    fps_    = std::clamp(fps_, 1, PaintTimeline::kMaxFps);
    frames_ = std::clamp(frames_, 1, PaintTimeline::kMaxFrames);
    if(ImGui::Button("OK")) {
      st.set_timeline(fps_, frames_);
      ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
  }
  t = d.timeline();
  if(t) {
    if(button(ICON_FA_BACKWARD_FAST "##first", "最初のフレーム")) st.set_frame(0);
    if(button(ICON_FA_BACKWARD_STEP "##prev", "前のフレーム (←)")) st.step_frame(-1);
    if(button(st.playing() ? ICON_FA_PAUSE "##play" : ICON_FA_PLAY "##play", "再生/停止 (Space)")) st.toggle_play();
    if(button(ICON_FA_STOP "##stop", "停止して最初に戻る")) {
      st.stop();
      st.set_frame(0);
    }
    if(button(ICON_FA_FORWARD_STEP "##next", "次のフレーム (→)")) st.step_frame(+1);
    if(button(ICON_FA_FORWARD_FAST "##last", "最後のフレーム")) st.set_frame(t->frame_count - 1);
  }
  if(button(ICON_FA_FOLDER_PLUS "##folder", "新規アニメーションフォルダー")) st.add_animation_folder();
  const LayerId folder = st.animation_folder();
  if(button(ICON_FA_FILE_CIRCLE_PLUS " 新規アニメーションセル", "現在のフレームに新しいセルを作る", folder != 0)) st.add_cel();
  t = d.timeline();
  if(!t) return;
  if(button(ICON_FA_LINK " セルを指定", "現在のフレームに既存のセルを指定する(同じセルを何度でも指定できる)", folder != 0)) ImGui::OpenPopup("##expose");
  if(ImGui::BeginPopup("##expose")) {
    cel_menu(st, d, folder);
    ImGui::EndPopup();
  }
  const CelTrack* track = t->track(folder);
  const int i           = track ? track->index_at(d.frame()) : -1;
  if(button(ICON_FA_LINK_SLASH " セル指定を削除", "現在のフレームから始まるセル指定を消す", i >= 0 && track->exposures[i].start == d.frame())) st.erase_exposure(folder);
  camera_button(st, d);
  audio_button(st, d);
  t = d.timeline(); // 操作で差し替わることがある
  if(!t) return;

  flow_same_line(150);
  ImGui::Checkbox("オニオンスキン", &st.onion.enabled);
  if(button(ICON_FA_SLIDERS "##onion", "オニオンスキンの設定")) ImGui::OpenPopup("##onion_settings");
  if(ImGui::BeginPopup("##onion_settings")) {
    OnionSkin& o     = st.onion;
    const auto color = [](const char* label, Vec4b& c) {
      float v[3] = {c[0] / 255.0f, c[1] / 255.0f, c[2] / 255.0f};
      if(ImGui::ColorEdit3(label, v, ImGuiColorEditFlags_NoInputs))
        for(int k = 0; k < 3; k++) c[k] = (unsigned char)std::lround(v[k] * 255.0f);
    };
    ImGui::Checkbox("表示する", &o.enabled);
    ImGui::SetNextItemWidth(140);
    ImGui::SliderInt("前のセル数", &o.before, 0, 5, "%d", ImGuiSliderFlags_AlwaysClamp);
    ImGui::SetNextItemWidth(140);
    ImGui::SliderInt("後のセル数", &o.after, 0, 5, "%d", ImGuiSliderFlags_AlwaysClamp);
    color("前の色", o.before_color);
    color("後の色", o.after_color);
    int percent = (int)std::lround(o.opacity * 100);
    ImGui::SetNextItemWidth(140);
    if(ImGui::SliderInt("濃さ", &percent, 5, 100, "%d%%", ImGuiSliderFlags_AlwaysClamp)) o.opacity = percent / 100.0f;
    ImGui::EndPopup();
  }

  char info[64];
  std::snprintf(info, sizeof(info), "%dfps  %d / %d", t->fps, d.frame() + 1, t->frame_count);
  flow_same_line(ImGui::CalcTextSize(info).x);
  ImGui::AlignTextToFramePadding();
  ImGui::TextUnformatted(info);
}

void CelTimelinePanel::sheet(PaintEditorState& st, PaintDocument& d) {
  const PaintTimeline* t = d.timeline();
  if(!t) {
    ImGui::TextDisabled("「新規タイムライン」か「アニメーションフォルダー」で始めます");
    return;
  }
  std::vector<LayerId> folders;
  for(const auto& row : d.rows())
    if(d.find(row.id)->kind == LayerKind::AnimationFolder) folders.push_back(row.id);

  if(!ImGui::BeginChild("##sheet", ImVec2(0, 0), ImGuiChildFlags_Borders, ImGuiWindowFlags_HorizontalScrollbar)) {
    ImGui::EndChild();
    return;
  }
  const float name_w = ImGui::GetFontSize() * 9;
  const float cell_w = std::floor(ImGui::GetFontSize() * 1.5f);
  const float row_h  = ImGui::GetFrameHeight();
  const int count    = t->frame_count;
  const ImVec2 o     = ImGui::GetCursorScreenPos(); // スクロール込みの左上
  const float left   = o.x + ImGui::GetScrollX();   // 名前の列は固定する
  const float view_w = ImGui::GetContentRegionAvail().x;
  // 行はフォルダー、カメラ、音声の順
  const int camera_row = t->camera ? (int)folders.size() : -1;
  const int audio_row  = (int)folders.size() + (t->camera ? 1 : 0);
  const int rows       = audio_row + (int)t->audio.size();
  const ImVec2 size(name_w + count * cell_w, row_h * (1 + std::max(rows, 1)));

  // 再生やキー操作で現在のフレームが隠れたら追う(開いた直後は幅が確定していないので待つ)
  const float grid_w = view_w - name_w;
  if(shown_frame_ != d.frame() && !ImGui::IsWindowAppearing() && grid_w > cell_w * 4) {
    shown_frame_  = d.frame();
    const float x = d.frame() * cell_w, scroll = ImGui::GetScrollX();
    if(x < scroll) ImGui::SetScrollX(x);
    if(x + cell_w > scroll + grid_w) ImGui::SetScrollX(x + cell_w - grid_w);
  }

  ImGui::InvisibleButton("##cells", size, ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
  const ImVec2 mouse   = ImGui::GetIO().MousePos;
  const bool on_names  = mouse.x < left + name_w;
  const int col        = std::clamp((int)std::floor((mouse.x - o.x - name_w) / cell_w), 0, count - 1);
  const int row        = (int)std::floor((mouse.y - o.y) / row_h) - 1; // -1はフレーム番号の行
  const LayerId folder = row >= 0 && row < (int)folders.size() ? folders[row] : 0;
  const bool on_camera = row >= 0 && row == camera_row;
  const int audio      = row >= audio_row && row < rows ? row - audio_row : -1;

  const bool left_down  = ImGui::IsItemActivated() && ImGui::IsMouseDown(ImGuiMouseButton_Left);
  const bool right_down = ImGui::IsItemHovered() && ImGui::IsMouseClicked(ImGuiMouseButton_Right);
  if(left_down || right_down) {
    press_ = {};
    if(!on_names) st.set_frame(col);
    if(folder) {
      const LayerId cel = on_names ? 0 : t->cel_at(folder, col);
      st.set_active_layer(cel && d.find(cel) ? cel : folder);
      const CelTrack* track = t->track(folder);
      const int i           = track ? track->index_at(col) : -1;
      if(left_down && !on_names && i >= 0 && track->exposures[i].start == col) press_ = {folder, col};
      if(right_down) {
        menu_folder_ = folder;
        ImGui::OpenPopup("##cell_menu");
      }
    } else if(on_camera) {
      if(left_down && !on_names && t->camera->clip.has_key_at((uint32_t)col)) press_ = {0, col, true};
      if(right_down) {
        menu_frame_ = on_names ? d.frame() : col;
        ImGui::OpenPopup("##camera_menu");
      }
    } else if(audio >= 0) {
      if(left_down && !on_names) press_ = {0, col, false, audio};
      if(right_down) {
        menu_audio_ = audio;
        ImGui::OpenPopup("##audio_menu");
      }
    }
  }
  // フレーム番号の行はドラッグで移動する
  if(ImGui::IsItemActive() && ImGui::IsMouseDown(ImGuiMouseButton_Left) && ImGui::GetIO().MouseClickedPos[0].y < o.y + row_h && col != d.frame()) st.set_frame(col);
  if(press_.frame >= 0 && !ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
    const int from = press_.frame, track = press_.audio;
    if(col != from) {
      if(press_.folder) {
        if(st.move_exposure(press_.folder, from, col)) st.set_frame(col);
      } else if(press_.camera) {
        const auto move = [&](PaintTimeline& n) {
          if(n.camera) n.camera->clip.move_keyframe((uint32_t)from, (uint32_t)col);
        };
        if(edit_paint_timeline(st, "カメラのキーを移動", move)) st.set_frame(col);
      } else if(track >= 0) {
        edit_paint_timeline(st, "音声を移動", [&](PaintTimeline& n) {
          if(track < (int)n.audio.size()) n.audio[track].start += col - from;
        });
      }
    }
    press_ = {};
  }
  t = d.timeline(); // 操作で差し替わることがある

  auto* dl           = ImGui::GetWindowDrawList();
  const ImU32 line   = ImGui::GetColorU32(ImGuiCol_Border);
  const ImU32 text   = ImGui::GetColorU32(ImGuiCol_Text);
  const float grid   = o.x + name_w;
  const float text_y = ImGui::GetStyle().FramePadding.y;
  // 見える範囲のフレームだけ描く
  const int first = std::max(0, (int)(ImGui::GetScrollX() / cell_w)), last = std::min(count, first + (int)(view_w / cell_w) + 2);
  dl->AddRectFilled(ImVec2(grid + d.frame() * cell_w, o.y), ImVec2(grid + (d.frame() + 1) * cell_w, o.y + size.y), ImGui::GetColorU32(ImGuiCol_HeaderActive, 0.45f));
  for(int f = first; f <= last; f++) dl->AddLine(ImVec2(grid + f * cell_w, o.y), ImVec2(grid + f * cell_w, o.y + size.y), line);
  const int step = std::max(1, (int)std::ceil(ImGui::CalcTextSize("0000").x / cell_w)); // 番号が重ならない間隔
  for(int f = first - first % step; f < last; f += step) dl->AddText(ImVec2(grid + f * cell_w + 3, o.y + text_y), text, std::to_string(f + 1).c_str());

  for(size_t r = 0; r < folders.size(); r++) {
    const float y         = o.y + row_h * (r + 1);
    const CelTrack* track = t->track(folders[r]);
    for(int i = 0; track && i < (int)track->exposures.size(); i++) {
      const CelExposure& e = track->exposures[i];
      const int end        = std::min(count, i + 1 < (int)track->exposures.size() ? track->exposures[i + 1].start : count);
      if(e.start >= end || end <= first || e.start >= last) continue;
      const PaintLayer* cel = d.find(e.cel);
      const ImVec2 a(grid + e.start * cell_w + 1, y + 2), b(grid + end * cell_w - 1, y + row_h - 2);
      const bool empty = e.cel == kEmptyCel;
      dl->AddRectFilled(a, b, empty ? IM_COL32(120, 120, 120, 90) : cel ? IM_COL32(90, 130, 200, 150) : IM_COL32(200, 80, 80, 150), 3);
      dl->AddRectFilled(a, ImVec2(a.x + 3, b.y), IM_COL32(220, 230, 255, 255)); // 指定の開始位置
      dl->PushClipRect(a, b, true);
      dl->AddText(ImVec2(a.x + 6, y + text_y), text, empty ? "×" : cel ? cel->name.c_str() : "?");
      dl->PopClipRect();
    }
    dl->AddLine(ImVec2(o.x, y), ImVec2(o.x + size.x, y), line);
  }
  if(t->camera) {
    const float y = o.y + row_h * (camera_row + 1), mid = y + row_h * 0.5f, r = std::min(cell_w, row_h) * 0.32f;
    const auto& keys = t->camera->clip.keys;
    const auto x     = [&](uint32_t f) { return grid + (f + 0.5f) * cell_w; };
    dl->AddLine(ImVec2(x(keys.front().frame_), mid), ImVec2(x(keys.back().frame_), mid), IM_COL32(60, 170, 255, 160), 2.0f);
    for(const auto& k : keys)
      if((int)k.frame_ < count) dl->AddQuadFilled(ImVec2(x(k.frame_), mid - r), ImVec2(x(k.frame_) + r, mid), ImVec2(x(k.frame_), mid + r), ImVec2(x(k.frame_) - r, mid), IM_COL32(60, 170, 255, 255));
    dl->AddLine(ImVec2(o.x, y), ImVec2(o.x + size.x, y), line);
  }
  if(!t->audio.empty()) {
    const PaintAudio& sound = paint_audio(*t);
    for(size_t i = 0; i < t->audio.size(); i++) {
      const float y = o.y + row_h * (audio_row + i + 1), mid = y + row_h * 0.5f;
      const int start = t->audio[i].start, end = sound.clips[i]->fend_ + 1;
      const WaveformData& w = sound.clips[i]->waveform();
      const int a = std::max({start, first, 0}), b = std::min({end, last, count});
      if(a < b) dl->AddRectFilled(ImVec2(grid + a * cell_w, y + 2), ImVec2(grid + b * cell_w, y + row_h - 2), IM_COL32(60, 130, 90, 120));
      constexpr int kBars = 4; // 1コマあたりの波形の本数
      for(int k = a * kBars; k < b * kBars; k++) {
        const int n = w.index_for_second(((double)k / kBars - start) / t->fps);
        if(n < 0 || n >= (int)w.levels.size()) continue;
        const float h = std::min(1.0f, w.levels[n] / 128.0f) * (row_h * 0.5f - 3); // RMSは小さめなので2倍で見せる
        const float x = grid + k * cell_w / kBars;
        dl->AddRectFilled(ImVec2(x, mid - h), ImVec2(x + std::max(1.0f, cell_w / kBars - 1), mid + h + 1), IM_COL32(130, 230, 170, 230));
      }
      dl->AddLine(ImVec2(o.x, y), ImVec2(o.x + size.x, y), line);
    }
  }
  // ドラッグ中の移動先
  if(press_.frame >= 0 && col != press_.frame) {
    const auto it   = std::find(folders.begin(), folders.end(), press_.folder);
    const int moved = press_.folder ? (int)(it - folders.begin()) : press_.camera ? camera_row : audio_row + press_.audio;
    const float y   = o.y + row_h * (moved + 1);
    dl->AddRect(ImVec2(grid + col * cell_w, y + 1), ImVec2(grid + (col + 1) * cell_w, y + row_h - 1), IM_COL32(255, 220, 90, 255), 0, 2.0f);
  }
  dl->AddLine(ImVec2(grid + d.frame() * cell_w, o.y), ImVec2(grid + d.frame() * cell_w, o.y + size.y), IM_COL32(255, 70, 70, 255), 2.0f);

  // 名前の列
  dl->AddRectFilled(ImVec2(left, o.y), ImVec2(left + name_w, o.y + size.y), ImGui::GetColorU32(ImGuiCol_ChildBg) | IM_COL32_A_MASK);
  const LayerId active_folder = d.animation_folder_of(st.active_layer());
  for(size_t r = 0; r < folders.size(); r++) {
    const float y = o.y + row_h * (r + 1);
    if(folders[r] == active_folder) dl->AddRectFilled(ImVec2(left, y), ImVec2(left + name_w, y + row_h), ImGui::GetColorU32(ImGuiCol_Header));
    const std::string name = std::string(ICON_FA_FILM " ") + d.find(folders[r])->name;
    dl->PushClipRect(ImVec2(left, y), ImVec2(left + name_w - 4, y + row_h), true);
    dl->AddText(ImVec2(left + 4, y + text_y), text, name.c_str());
    dl->PopClipRect();
    dl->AddLine(ImVec2(left, y), ImVec2(left + name_w, y), line);
  }
  const auto extra_name = [&](int r, const std::string& name) {
    const float y = o.y + row_h * (r + 1);
    dl->PushClipRect(ImVec2(left, y), ImVec2(left + name_w - 4, y + row_h), true);
    dl->AddText(ImVec2(left + 4, y + text_y), text, name.c_str());
    dl->PopClipRect();
    dl->AddLine(ImVec2(left, y), ImVec2(left + name_w, y), line);
  };
  if(t->camera) extra_name(camera_row, ICON_FA_VIDEO " カメラ");
  for(size_t i = 0; i < t->audio.size(); i++) extra_name(audio_row + (int)i, std::string(ICON_FA_MUSIC " ") + std::filesystem::path(t->audio[i].path).filename().string());
  if(!rows) dl->AddText(ImVec2(left + 4, o.y + row_h + text_y), ImGui::GetColorU32(ImGuiCol_TextDisabled), "フォルダー無し");
  dl->AddLine(ImVec2(left + name_w, o.y), ImVec2(left + name_w, o.y + size.y), line);

  if(ImGui::BeginPopup("##cell_menu")) {
    if(ImGui::MenuItem("新規アニメーションセル")) st.add_cel();
    if(ImGui::BeginMenu("セルを指定")) {
      cel_menu(st, d, menu_folder_);
      ImGui::EndMenu();
    }
    const CelTrack* track = d.timeline() ? d.timeline()->track(menu_folder_) : nullptr;
    const int i           = track ? track->index_at(d.frame()) : -1;
    if(ImGui::MenuItem("セル指定を削除", nullptr, false, i >= 0 && track->exposures[i].start == d.frame())) st.erase_exposure(menu_folder_);
    ImGui::EndPopup();
  }
  if(ImGui::BeginPopup("##camera_menu")) {
    if(d.timeline() && d.timeline()->camera) camera_key_menu(st, *d.timeline()->camera, menu_frame_);
    ImGui::EndPopup();
  }
  if(ImGui::BeginPopup("##audio_menu")) {
    const int i = menu_audio_;
    if(d.timeline() && i < (int)d.timeline()->audio.size()) {
      int percent = (int)std::lround((audio_volume_ ? *audio_volume_ : d.timeline()->audio[i].volume) * 100);
      ImGui::SetNextItemWidth(140);
      if(ImGui::SliderInt("音量", &percent, 0, 200, "%d%%", ImGuiSliderFlags_AlwaysClamp)) audio_volume_ = percent / 100.0f;
      if(ImGui::IsItemDeactivatedAfterEdit() && audio_volume_) {
        edit_paint_timeline(st, "音声の音量", [&](PaintTimeline& n) { n.audio[i].volume = *audio_volume_; });
        audio_volume_.reset();
      }
      if(ImGui::MenuItem("音声を削除")) edit_paint_timeline(st, "音声を削除", [&](PaintTimeline& n) { n.audio.erase(n.audio.begin() + i); });
    }
    ImGui::EndPopup();
  } else {
    audio_volume_.reset();
  }
  ImGui::EndChild();
}

void CelTimelinePanel::Update() {
  if(ImGui::Begin(paint_window_title("cel_timeline").c_str(), &open)) {
    auto& st = paint_editor();
    if(PaintDocument* d = st.doc()) {
      toolbar(st, *d);
      sheet(st, *d);
    } else {
      ImGui::TextDisabled("キャンバスがありません");
    }
  }
  ImGui::End();
}

} // namespace

Ref<UIPanel> make_cel_timeline_panel() { return cutil::make_ref<CelTimelinePanel>(); }

} // namespace mu
