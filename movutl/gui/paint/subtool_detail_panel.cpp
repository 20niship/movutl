#include <IconsFontAwesome6.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <movutl/core/filesystem.hpp>
#include <movutl/core/platform.hpp>
#include <movutl/core/prop_types.hpp>
#include <movutl/core/status_log.hpp>
#include <movutl/gui/paint/palettes.hpp>
#include <movutl/gui/paint/subtool_detail_panel.hpp>
#include <movutl/gui/widgets.hpp>
#include <movutl/gui/workspace_presets.hpp>
#include <movutl/paint/stroke_registry.hpp>

namespace mu {
namespace {

// 0〜1の値を%で編集する
void percent(float* v, int min, int max) {
  int p = (int)std::lround(*v * 100.0f);
  if(ImGui::SliderInt("##v", &p, min, max, "%d%%", ImGuiSliderFlags_AlwaysClamp)) *v = p / 100.0f;
}
void slider(float* v, float min, float max, const char* fmt, ImGuiSliderFlags flags = 0) { ImGui::SliderFloat("##v", v, min, max, fmt, flags | ImGuiSliderFlags_AlwaysClamp); }
void slider(int* v, int min, int max) { ImGui::SliderInt("##v", v, min, max, "%d", ImGuiSliderFlags_AlwaysClamp); }
void angle(float* rad) { ImGui::SliderAngle("##v", rad, -180.0f, 180.0f, "%.0f°", ImGuiSliderFlags_AlwaysClamp); }

// 筆圧を使うかのチェックと、カーブの編集ボタン
void pressure(bool* enabled, BrushCurve& curve) {
  ImGui::Checkbox("##v", enabled);
  ImGui::SameLine();
  ImGui::BeginDisabled(!*enabled);
  if(ImGui::SmallButton(curve == kLinearCurve ? "カーブ" : "カーブ *")) ImGui::OpenPopup("##curve");
  ImGui::SetItemTooltip("筆圧カーブ");
  ImGui::EndDisabled();
  if(ImGui::BeginPopup("##curve")) {
    ImGui::TextUnformatted("筆圧カーブ (横: 筆圧 / 縦: 出力)");
    wd_bezier_handle_editor(curve, 200.0f);
    if(ImGui::Button("直線に戻す")) curve = kLinearCurve;
    ImGui::EndPopup();
  }
}

// assets/brushes/の画像を選ぶ項目を並べる。選ばれたらtrue
bool image_items(std::string& file) {
  bool picked = false;
  for(const auto& f : list_brush_assets())
    if(ImGui::Selectable(f.c_str(), f == file)) file = f, picked = true;
  return picked;
}

void tip_combo(BrushSettings& s) {
  const char* preview = !s.tip_file.empty() ? s.tip_file.c_str() : !s.tip_name.empty() ? s.tip_name.c_str() : "円形";
  if(!ImGui::BeginCombo("##v", preview)) return;
  if(ImGui::Selectable("円形", s.tip_file.empty() && s.tip_name.empty())) s.tip_file.clear(), s.tip_name.clear();
  for(const auto& name : TipRegistry::Get().list()) // プラグインの先端
    if(name != "circle" && ImGui::Selectable(name.c_str(), s.tip_file.empty() && s.tip_name == name)) s.tip_name = name, s.tip_file.clear();
  ImGui::SeparatorText("画像");
  if(image_items(s.tip_file)) s.tip_name.clear();
  ImGui::EndCombo();
}

void texture_combo(BrushSettings& s) {
  if(!ImGui::BeginCombo("##v", s.texture_file.empty() ? "なし" : s.texture_file.c_str())) return;
  if(ImGui::Selectable("なし", s.texture_file.empty())) s.texture_file.clear();
  image_items(s.texture_file);
  ImGui::EndCombo();
}

void engine_combo(BrushSettings& s) {
  const auto* current = StrokeRegistry::Get().find(s.engine);
  if(!ImGui::BeginCombo("##v", current ? current->label : (s.engine + " (未登録)").c_str())) return;
  for(const auto& name : StrokeRegistry::Get().list()) {
    const auto* t = StrokeRegistry::Get().find(name);
    if(ImGui::Selectable(t->label, name == s.engine)) s.engine = name;
    ImGui::SetItemTooltip("%s", t->information);
  }
  ImGui::EndCombo();
}

// プラグインのブラシが宣言した固有パラメータ
template <class T, class F> void param(cutil::Prop& values, const cutil::Prop& defaults, const cutil::PropInfo::Field& f, F&& widget) {
  if(std::strcmp(f.type->id, cutil::prop_info_of<T>()->id) != 0) return; // プラグインはPropInfoの実体を別に持つので型IDで比べる
  T v = cutil::get_or<T>(values, f.name, cutil::get_or<T>(defaults, f.name, T{}));
  if(!widget(f.label[0] ? f.label : f.name, &v)) return;
  // 読み込んだ設定に同名で別の型の値があるとsetが例外を投げるので、作り直す
  const auto wrong = [&](const cutil::PropInfo::Field& o) { return std::strcmp(o.name, f.name) == 0 && o.type != cutil::prop_info_of<T>(); };
  if(std::any_of(values.fields().begin(), values.fields().end(), wrong)) values.erase(f.name);
  values.set<T>(f.name, v);
}
void plugin_params(BrushSettings& s) {
  const auto* t = StrokeRegistry::Get().find(s.engine);
  if(!t) return;
  const float width = ImGui::CalcItemWidth() * 0.5f;
  for(const auto& f : t->props.fields) {
    const bool range = f.min_value != 0 || f.max_value != 0;
    ImGui::SetNextItemWidth(width);
    param<int32_t>(s.params, t->defaults, f, [&](const char* label, int32_t* v) { return range ? ImGui::SliderInt(label, v, (int)f.min_value, (int)f.max_value) : ImGui::DragInt(label, v); });
    param<float>(s.params, t->defaults, f, [&](const char* label, float* v) { return range ? ImGui::SliderFloat(label, v, f.min_value, f.max_value) : ImGui::DragFloat(label, v, f.drag_speed); });
    param<bool>(s.params, t->defaults, f, [&](const char* label, bool* v) { return ImGui::Checkbox(label, v); });
  }
}

constexpr const char* kCategories[] = {"ブラシサイズ", "インク", "アンチエイリアス", "ブラシ形状", "ブラシ先端", "散布効果", "ストローク", "紙質", "水彩境界", "手ブレ補正", "入り抜き", "トーン", "パターン"};
constexpr const char* kAntialias[]  = {"なし", "弱", "中", "強"};
constexpr const char* kBlends[]     = {"通常", "加算", "減算", "乗算", "除算", "スクリーン", "オーバーレイ", "比較(暗)", "比較(明)", "ハードライト"}; // BlendTypeの順

struct FileRequest {
  bool save = false;
  std::string tool, name, group; // 書き出すサブツール、または読み込み先
};
std::optional<FileRequest> requested; // 次のdraw_subtool_dialogs()で開く

void run_file_request(const FileRequest& r, const std::string& path) {
  auto& lib = paint_editor().brushes;
  if(r.save) {
    if(lib.export_preset(r.tool, r.name, path))
      push_status_log(StatusLevel::Success, "サブツールを書き出しました: " + path);
    else
      push_status_log(StatusLevel::Error, "サブツールを書き出せませんでした: " + path);
    return;
  }
  const std::string name = lib.import_preset(path, r.tool, r.group);
  if(name.empty())
    push_status_log(StatusLevel::Error, "サブツールを読み込めませんでした: " + path);
  else
    push_status_log(StatusLevel::Success, "サブツールを読み込みました: " + name);
}

} // namespace

const std::vector<BrushItem>& brush_items() {
  static const std::vector<BrushItem> items = {
    {"size", "ブラシサイズ", "ブラシサイズ", nullptr, [](BrushPreset& p) { slider(&p.current.size, 1.0f, kBrushSizeMax, "%.1f", ImGuiSliderFlags_Logarithmic); }},
    {"hardness", "ブラシ先端", "硬さ", nullptr,
     [](BrushPreset& p) {
       ImGui::BeginDisabled(!p.current.tip_file.empty() || !p.current.tip_name.empty()); // 円形の先端だけに効く
       percent(&p.current.hardness, 0, 100);
       ImGui::EndDisabled();
     }},
    {"opacity", "インク", "不透明度", nullptr, [](BrushPreset& p) { percent(&p.current.opacity, 1, 100); }},
    {"spacing", "ストローク", "間隔", nullptr, [](BrushPreset& p) { percent(&p.current.spacing, 1, 200); }},
    {"stabilization", "手ブレ補正", "手ブレ補正", nullptr, [](BrushPreset& p) { slider(&p.current.stabilization, 0, 100); }},
    {"pressure_size", "ブラシサイズ", "筆圧: サイズ", nullptr, [](BrushPreset& p) { pressure(&p.current.pressure_size, p.current.size_curve); }},
    {"pressure_opacity", "インク", "筆圧: 不透明度", nullptr, [](BrushPreset& p) { pressure(&p.current.pressure_opacity, p.current.opacity_curve); }},
    {"airbrush_rate", "ストローク", "連続吹き付け", "airbrush", [](BrushPreset& p) { slider(&p.current.airbrush_rate, 0.0f, 10.0f, "%.1f"); }},
    {"water_mix", "インク", "下地混色", "watercolor", [](BrushPreset& p) { percent(&p.current.water_mix, 0, 100); }},
    {"edge_darkening", "水彩境界", "水彩境界", "watercolor", [](BrushPreset& p) { percent(&p.current.edge_darkening, 0, 100); }},
    {"tone_pitch", "トーン", "網点の間隔", "tone", [](BrushPreset& p) { slider(&p.current.tone_pitch, 2.0f, 64.0f, "%.1f px"); }},
    {"tone_angle", "トーン", "網点の角度", "tone", [](BrushPreset& p) { angle(&p.current.tone_angle); }},
    {"particle_count", "散布効果", "粒の数", "particle", [](BrushPreset& p) { slider(&p.current.particle_count, 1, 100); }},
    {"particle_size", "散布効果", "粒の大きさ", "particle", [](BrushPreset& p) { percent(&p.current.particle_size, 1, 100); }},
    {"pattern_scale", "パターン", "模様の拡大率", "pattern", [](BrushPreset& p) { percent(&p.current.pattern_scale, 10, 400); }},
    {"flow", "インク", "流量", nullptr, [](BrushPreset& p) { percent(&p.current.flow, 1, 100); }},
    {"blend", "インク", "合成モード", nullptr,
     [](BrushPreset& p) {
       int b = p.current.blend;
       ImGui::BeginDisabled(p.current.engine == "erase");
       if(ImGui::Combo("##v", &b, kBlends, IM_ARRAYSIZE(kBlends))) p.current.blend = (BlendType)b;
       ImGui::EndDisabled();
     }},
    {"antialias", "アンチエイリアス", "アンチエイリアス", nullptr, [](BrushPreset& p) { ImGui::Combo("##v", &p.current.antialias, kAntialias, IM_ARRAYSIZE(kAntialias)); }},
    {"size_jitter", "ブラシサイズ", "サイズのランダム", nullptr, [](BrushPreset& p) { percent(&p.current.size_jitter, 0, 100); }},
    {"tip", "ブラシ先端", "先端の形状", nullptr, [](BrushPreset& p) { tip_combo(p.current); }},
    {"angle", "ブラシ先端", "向き", nullptr, [](BrushPreset& p) { angle(&p.current.angle); }},
    {"angle_follow", "ブラシ先端", "進行方向に向ける", nullptr, [](BrushPreset& p) { ImGui::Checkbox("##v", &p.current.angle_follow); }},
    {"scatter", "散布効果", "散布の偏り", nullptr, [](BrushPreset& p) { percent(&p.current.scatter, 0, 200); }},
    {"seed", "散布効果", "乱数の種", nullptr, [](BrushPreset& p) { ImGui::InputScalar("##v", ImGuiDataType_U32, &p.current.seed); }},
    {"texture", "紙質", "紙質", nullptr, [](BrushPreset& p) { texture_combo(p.current); }},
    {"texture_scale", "紙質", "紙質の拡大率", nullptr, [](BrushPreset& p) { percent(&p.current.texture.scale, 10, 400); }},
    {"texture_depth", "紙質", "紙質の濃度", nullptr, [](BrushPreset& p) { percent(&p.current.texture.depth, 0, 100); }},
    {"taper_in", "入り抜き", "入り", nullptr, [](BrushPreset& p) { slider(&p.current.taper_in, 0.0f, 1000.0f, "%.0f px"); }},
    {"taper_out", "入り抜き", "抜き", nullptr,
     [](BrushPreset& p) {
       slider(&p.current.taper_out, 0.0f, 1000.0f, "%.0f px");
       ImGui::SetItemTooltip("描いている間は、この長さだけ線の表示が遅れます");
     }},
    {"pattern_image", "パターン", "模様の画像", "pattern",
     [](BrushPreset& p) {
       std::string file = p.pattern_file;
       if(!ImGui::BeginCombo("##v", file.empty() ? "なし" : file.c_str())) return;
       if(image_items(file)) p.set_pattern(file);
       ImGui::EndCombo();
     }},
    {"engine", "ブラシ形状", "描画方式", nullptr, [](BrushPreset& p) { engine_combo(p.current); }},
    {"params", "ブラシ形状", "固有の設定", nullptr, [](BrushPreset& p) { plugin_params(p.current); }},
  };
  return items;
}

bool brush_item_applies(const BrushItem& i, const BrushSettings& s) {
  if(std::string_view(i.id) == "params") {
    const auto* t = StrokeRegistry::Get().find(s.engine);
    return t && !t->props.fields.empty();
  }
  return !i.engine || s.engine == i.engine;
}

void request_subtool_export(const std::string& tool, const std::string& name) { requested = FileRequest{true, tool, name, ""}; }

void request_subtool_import() {
  const BrushPreset* p = paint_editor().preset();
  if(p) requested = FileRequest{false, p->tool, "", p->group};
}

void draw_subtool_dialogs() {
#if defined(MOVUTL_PLATFORM_WINDOWS) || defined(MOVUTL_PLATFORM_MACOS)
  if(!requested) return;
  const FileRequest r    = *std::exchange(requested, std::nullopt);
  const std::string path = r.save ? select_save_file_dialog("サブツールの書き出し", r.name + ".json", {"json"}) : select_file_dialog("サブツールの読み込み", {"json"});
  if(!path.empty()) run_file_request(r, path);
#else
  // ponytail: LinuxはOSのファイルダイアログが未実装なのでパス入力(document_ui.cppと同じ)。実装されたらこの分岐を消す
  namespace fs = std::filesystem;
  static FileRequest r;
  static char buf[1024];
  static std::string overwrite; // 上書きを確認中のパス
  constexpr const char* kTitle = "サブツールのファイル";
  if(requested) {
    r                = *std::exchange(requested, std::nullopt);
    const char* home = std::getenv("HOME");
    std::string file = r.name;
    std::replace(file.begin(), file.end(), '/', '_');
    std::snprintf(buf, sizeof(buf), "%s/%s", home ? home : ".", r.save ? (file + ".json").c_str() : "");
    overwrite.clear();
    ImGui::OpenPopup(kTitle);
  }
  if(!ImGui::BeginPopupModal(kTitle, nullptr, ImGuiWindowFlags_AlwaysAutoResize)) return;
  ImGui::TextUnformatted(r.save ? "書き出し先のパス (.json)" : "読み込むファイルのパス (.json)");
  if(ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
  ImGui::SetNextItemWidth(520);
  const bool enter = ImGui::InputText("##path", buf, sizeof(buf), ImGuiInputTextFlags_EnterReturnsTrue);

  std::string path = buf;
  if(const char* home = std::getenv("HOME"); home && path.rfind("~/", 0) == 0) path = home + path.substr(1);
  if(r.save && !path.empty() && !fs::path(path).has_extension()) path += ".json";
  std::error_code ec;
  const bool confirming = r.save && overwrite == path;
  if(confirming) ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.3f, 1.0f), "同じ名前のファイルがあります。もう一度押すと上書きします。");
  if(ImGui::Button(!r.save ? "読み込み" : confirming ? "上書き" : "書き出し") || enter) {
    if(path.empty() || fs::is_directory(path, ec)) {
      push_status_log(StatusLevel::Warning, "ファイル名を指定してください");
    } else if(r.save && !confirming && fs::exists(path, ec)) {
      overwrite = path;
    } else {
      ImGui::CloseCurrentPopup();
      run_file_request(r, path);
    }
  }
  ImGui::SameLine();
  if(ImGui::Button("キャンセル") || ImGui::IsKeyPressed(ImGuiKey_Escape, false)) ImGui::CloseCurrentPopup();
  ImGui::EndPopup();
#endif
}

void SubToolDetailPanel::Update() {
  ImGui::SetNextWindowSize(ImVec2(700, 460), ImGuiCond_FirstUseEver);
  if(!ImGui::Begin(paint_window_title("brush_detail").c_str(), &open)) {
    ImGui::End();
    return;
  }
  auto& st       = paint_editor();
  BrushPreset* p = st.preset();
  if(!p) {
    ImGui::TextDisabled("%s: 設定項目はありません", st.tools.active().name.c_str());
    ImGui::End();
    return;
  }
  const std::string tool = p->tool, name = p->name;
  const std::string key = tool + "/" + name;
  ImGui::AlignTextToFramePadding();
  ImGui::TextUnformatted("サブツール名");
  ImGui::SameLine();
  ImGui::SetNextItemWidth(-FLT_MIN);
  ImGui::InputText("##name", name_, sizeof(name_));
  const bool editing = ImGui::IsItemActive();
  if(ImGui::IsItemDeactivatedAfterEdit() && !named_.empty()) {
    // 入力中に選択が移っても、入力を始めた時のサブツールの名前を変える
    const auto slash    = named_.find('/');
    const std::string t = named_.substr(0, slash), from = named_.substr(slash + 1);
    if(from != name_ && !st.brushes.rename(t, from, name_)) push_status_log(StatusLevel::Warning, "その名前は使えません(空か、同じ名前があります)");
    named_.clear(); // 実際の名前に合わせ直す
    ImGui::End();   // pは名前が変わったので次のフレームで引き直す
    return;
  }
  if(!editing && named_ != key) {
    named_ = key;
    std::snprintf(name_, sizeof(name_), "%s", name.c_str());
  }

  ImGui::PushID(key.c_str()); // サブツールごとに部品の状態を分ける
  const float footer = ImGui::GetFrameHeightWithSpacing();
  BrushSettings& s   = p->current;
  const auto shown   = [&](const char* category) { return std::any_of(brush_items().begin(), brush_items().end(), [&](const BrushItem& i) { return std::string_view(i.category) == category && brush_item_applies(i, s); }); };
  if(!shown(category_.c_str())) category_ = kCategories[0]; // 描画方式で無くなる分類がある

  if(ImGui::BeginChild("##categories", ImVec2(ImGui::GetFontSize() * 10.0f, -footer), ImGuiChildFlags_Borders)) {
    for(const char* c : kCategories)
      if(shown(c) && ImGui::Selectable(c, category_ == c)) category_ = c;
  }
  ImGui::EndChild();
  ImGui::SameLine();
  if(ImGui::BeginChild("##items", ImVec2(0, -footer))) {
    if(ImGui::BeginTable("##table", 3, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_NoSavedSettings)) {
      ImGui::TableSetupColumn("##show", ImGuiTableColumnFlags_WidthFixed);
      ImGui::TableSetupColumn("##label", ImGuiTableColumnFlags_WidthStretch, 0.42f);
      ImGui::TableSetupColumn("##value", ImGuiTableColumnFlags_WidthStretch, 0.58f);
      for(const BrushItem& i : brush_items()) {
        if(category_ != i.category || !brush_item_applies(i, s)) continue;
        ImGui::PushID(i.id);
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        const bool on = p->shows(i.id);
        if(!on) ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
        if(ImGui::Button(on ? ICON_FA_EYE "##show" : ICON_FA_EYE_SLASH "##show", ImVec2(ImGui::GetFrameHeight() * 1.4f, 0))) p->set_shown(i.id, !on);
        if(!on) ImGui::PopStyleColor();
        ImGui::SetItemTooltip("ツールプロパティに表示");
        ImGui::TableNextColumn();
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(i.label);
        ImGui::TableNextColumn();
        ImGui::SetNextItemWidth(-FLT_MIN);
        i.widget(*p);
        ImGui::PopID();
      }
      ImGui::EndTable();
    }
    if(!StrokeRegistry::Get().find(s.engine)) ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.3f, 1.0f), "描画方式「%s」が無いため、このサブツールでは描けません。", s.engine.c_str());
  }
  ImGui::EndChild();

  if(ImGui::Button(ICON_FA_ROTATE_LEFT " 初期設定に戻す")) p->reset();
  ImGui::SameLine();
  if(ImGui::Button(ICON_FA_FLOPPY_DISK " 初期設定に登録")) ImGui::OpenPopup("初期設定に登録##confirm");
  ImGui::SameLine();
  bool duplicate = ImGui::Button(ICON_FA_COPY " 複製");
  ImGui::SameLine();
  if(ImGui::Button(ICON_FA_FILE_EXPORT " 書き出し")) request_subtool_export(tool, name);
  ImGui::SameLine();
  if(ImGui::Button(ICON_FA_FILE_IMPORT " 読み込み")) request_subtool_import();
  // 登録すると以前の初期設定は失われるので確認する
  if(ImGui::BeginPopupModal("初期設定に登録##confirm", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
    ImGui::Text("現在の設定を「%s」の初期設定にします。", name.c_str());
    if(ImGui::Button("登録")) {
      p->initial = p->current;
      ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    if(ImGui::Button("キャンセル") || ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
  }
  ImGui::PopID();
  if(duplicate) st.brushes.duplicate(tool, name); // pが無効になるので最後に行う
  ImGui::End();
}

} // namespace mu
