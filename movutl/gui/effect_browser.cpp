#include <IconsFontAwesome6.h>
#include <algorithm>
#include <imgui.h>
#include <imgui_internal.h>
#include <movutl/app/app_impl.hpp>
#include <movutl/app/effect_catalog.hpp>
#include <movutl/app/effect_ops.hpp>
#include <movutl/gui/effect_browser.hpp>
#include <string>

namespace mu {

namespace {

bool open_requested = false;

FilterPluginTable* find_plugin(uint64_t guid, bool audio) {
  for(auto& t : detail::AppMain::Get()->filters)
    if(t.guid == guid && (t.flag == FilterAudioOnly) == audio) return &t;
  return nullptr;
}

// 1行(名前 ...... [分類] ★)。名前が押されたらtrue
bool effect_row(const FilterPluginTable& t, bool show_category) {
  auto& history  = EffectHistory::Get();
  const float h  = ImGui::GetTextLineHeight();
  const float sw = ImGui::GetFrameHeight();
  const float w  = std::max(1.0f, ImGui::GetContentRegionAvail().x - sw - ImGui::GetStyle().ItemSpacing.x);
  const ImVec2 p = ImGui::GetCursorScreenPos();
  ImGui::PushID(&t);
  const bool clicked = ImGui::Selectable("##effect", false, ImGuiSelectableFlags_DontClosePopups, ImVec2(w, h));
  if(ImGui::IsItemHovered() && ImGui::BeginTooltip()) {
    ImGui::TextUnformatted(t.name.c_str());
    if(t.info.c_str()[0]) ImGui::TextDisabled("%s", t.info.c_str());
    if(!t.category.empty()) ImGui::TextDisabled("分類: %s", t.category.c_str());
    ImGui::EndTooltip();
  }
  float name_w = w;
  auto* dl     = ImGui::GetWindowDrawList();
  if(show_category && !t.category.empty()) {
    const float cw = std::min(ImGui::CalcTextSize(t.category.c_str()).x, w * 0.4f);
    name_w         = w - cw - ImGui::GetStyle().ItemSpacing.x;
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    ImGui::RenderTextEllipsis(dl, ImVec2(p.x + w - cw, p.y), ImVec2(p.x + w, p.y + h), p.x + w, p.x + w, t.category.c_str(), nullptr, nullptr);
    ImGui::PopStyleColor();
  }
  ImGui::RenderTextEllipsis(dl, p, ImVec2(p.x + name_w, p.y + h), p.x + name_w, p.x + name_w, t.name.c_str(), nullptr, nullptr);

  const bool favorite = history.is_favorite(t.guid);
  ImGui::SameLine();
  ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0, 0, 0, 0));
  ImGui::PushStyleColor(ImGuiCol_Text, favorite ? IM_COL32(255, 200, 60, 255) : IM_COL32(120, 120, 125, 110));
  if(ImGui::SmallButton(ICON_FA_STAR "##fav")) history.toggle_favorite(t.guid);
  ImGui::PopStyleColor(2);
  if(ImGui::IsItemHovered()) ImGui::SetTooltip(favorite ? "お気に入りから外す" : "お気に入りに追加");
  ImGui::PopID();
  return clicked;
}

} // namespace

void request_effect_browser() { open_requested = true; }

void draw_effect_browser(Entity& e) {
  static char query[64]     = "";
  constexpr const char* kId = "##effect_browser";
  if(open_requested) {
    open_requested = false;
    query[0]       = '\0';
    ImGui::OpenPopup(kId);
  }
  const ImVec2 display = ImGui::GetIO().DisplaySize;
  ImGui::SetNextWindowSize(ImVec2(std::min(360.0f, display.x), std::min(520.0f, display.y * 0.8f)), ImGuiCond_Always);
  if(!ImGui::BeginPopup(kId)) return;

  const bool audio = e.getType() & (EntityType_Audio | EntityType_SceneAudio | EntityType_Midi); // audio_mixerが音声フィルタを掛ける種類
  ImGui::TextUnformatted(audio ? "音声エフェクトを追加" : "エフェクトを追加");
  if(ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
  ImGui::SetNextItemWidth(-FLT_MIN);
  const bool enter = ImGui::InputTextWithHint("##search", ICON_FA_MAGNIFYING_GLASS " 名前・説明・分類で検索", query, sizeof(query), ImGuiInputTextFlags_EnterReturnsTrue);

  auto& filters                = detail::AppMain::Get()->filters;
  const auto groups            = group_effects(filters, audio, query);
  const FilterPluginTable* add = nullptr;
  size_t total                 = 0;
  for(const auto& g : groups) total += g.items.size();

  ImGui::BeginChild("##list", ImVec2(0, -ImGui::GetTextLineHeightWithSpacing()));
  auto row = [&](const FilterPluginTable& t, bool show_category) {
    if(effect_row(t, show_category)) add = &t;
  };
  if(query[0]) {
    for(const auto& g : groups)
      for(const auto* t : g.items) row(*t, true);
    if(enter && total) add = groups.front().items.front();
  } else {
    auto history_section = [&](const char* title, const std::vector<uint64_t>& guids) {
      std::vector<const FilterPluginTable*> items;
      for(uint64_t guid : guids)
        if(auto* t = find_plugin(guid, audio)) items.push_back(t);
      if(items.empty() || !ImGui::TreeNodeEx(title, ImGuiTreeNodeFlags_DefaultOpen | ImGuiTreeNodeFlags_SpanAvailWidth)) return;
      for(const auto* t : items) row(*t, false);
      ImGui::TreePop();
    };
    const auto favorites = EffectHistory::Get().favorites(); // 描画中のお気に入り切替で配列が変わるためコピー
    history_section(ICON_FA_STAR " お気に入り###fav", favorites);
    history_section(ICON_FA_CLOCK_ROTATE_LEFT " 最近使ったもの###recent", EffectHistory::Get().recent());
    ImGui::Separator();
    for(const auto& g : groups) {
      const std::string title = std::string(ICON_FA_FOLDER " ") + (g.category.empty() ? "その他" : g.category) + "  (" + std::to_string(g.items.size()) + ")###cat_" + g.category;
      if(groups.size() == 1) ImGui::SetNextItemOpen(true, ImGuiCond_Appearing);
      if(!ImGui::TreeNodeEx(title.c_str(), ImGuiTreeNodeFlags_SpanAvailWidth)) continue;
      for(const auto* t : g.items) row(*t, false);
      ImGui::TreePop();
    }
  }
  if(!total) ImGui::TextDisabled("該当するエフェクトがありません");
  ImGui::EndChild();
  ImGui::TextDisabled(query[0] ? "%d件 (Enterで先頭を追加)" : "%d件", (int)total);

  if(add) {
    if(auto* t = find_plugin(add->guid, audio)) {
      add_effect(e, *t);
      EffectHistory::Get().add_recent(t->guid);
    }
    ImGui::CloseCurrentPopup();
  }
  ImGui::EndPopup();
}

} // namespace mu
