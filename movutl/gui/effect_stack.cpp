#include <IconsFontAwesome6.h>
#include <algorithm>
#include <imgui.h>
#include <imgui_internal.h>
#include <movutl/app/effect_catalog.hpp>
#include <movutl/app/effect_ops.hpp>
#include <movutl/asset/composition.hpp>
#include <movutl/core/logger.hpp>
#include <movutl/gui/effect_browser.hpp>
#include <movutl/gui/effect_stack.hpp>
#include <movutl/gui/graph_editor_window.hpp>
#include <movutl/gui/prop_widgets.hpp>
#include <movutl/gui/widgets.hpp>
#ifdef MOVUTL_DAW
#include <movutl/gui/vst_edit_ui.hpp>
#include <movutl/plugin/vst/vst_filter_bridge.hpp>
#endif
#include <string>
#include <vector>

namespace mu {

namespace {

// 操作はループの後でまとめて適用する(描画中にfilters_を並べ替えない)
struct StackAction {
  std::vector<int> order; // 空でなければ並べ替える
  int reset   = -1;
  int set_all = -1; // 0=すべて折りたたむ 1=すべて展開
};

// 並べ替え後も折りたたみ状態がエフェクトに付いてくるようにするための持ち越し
std::vector<int> pending_open;
uint64_t pending_guid = 0;

void effect_menu(Entity& e, int i, StackAction& act) {
  const int n         = (int)e.filters_.size();
  const uint64_t guid = e.filters_[i].plg_->guid;
  const bool favorite = EffectHistory::Get().is_favorite(guid);
  if(ImGui::MenuItem(ICON_FA_ARROW_UP " 上へ移動", nullptr, false, i > 0)) act.order = effect_order_moved(n, i, i - 1);
  if(ImGui::MenuItem(ICON_FA_ARROW_DOWN " 下へ移動", nullptr, false, i + 1 < n)) act.order = effect_order_moved(n, i, i + 1);
  if(ImGui::MenuItem(ICON_FA_CLONE " 複製")) act.order = effect_order_duplicated(n, i);
  if(ImGui::MenuItem(ICON_FA_ROTATE_LEFT " 初期値に戻す")) act.reset = i;
  if(ImGui::MenuItem(ICON_FA_STAR " お気に入り", nullptr, favorite)) EffectHistory::Get().toggle_favorite(guid);
  ImGui::Separator();
  if(ImGui::MenuItem("すべて折りたたむ")) act.set_all = 0;
  if(ImGui::MenuItem("すべて展開")) act.set_all = 1;
  ImGui::Separator();
  if(ImGui::MenuItem(ICON_FA_TRASH " 削除")) act.order = effect_order_removed(n, i);
}

// カード見出し: [有効] [▼ 名前 ............] [初期値][メニュー][削除]。開いていればtrue
bool effect_header(Entity& e, int i, StackAction& act) {
  auto& f         = e.filters_[i];
  const float bw  = ImGui::GetFrameHeight();
  const float gap = 2.0f;
  if(ImGui::Checkbox("##enabled", &f.enabled)) {
    if(auto* comp = e.get_comp()) comp->invalidate_cache_range(e.fstart_, e.fend_);
  }
  if(ImGui::IsItemHovered()) ImGui::SetTooltip(f.enabled ? "無効にする" : "有効にする");
  ImGui::SameLine();

  int buttons = 3;
#ifdef MOVUTL_DAW
  const bool vst = detail::is_vst_filter_guid(f.plg_->guid);
  if(vst) buttons++;
#endif
  const ImVec2 start   = ImGui::GetCursorScreenPos();
  const float width    = ImGui::GetContentRegionAvail().x;
  const bool card_open = ImGui::TreeNodeEx("##card", ImGuiTreeNodeFlags_DefaultOpen | ImGuiTreeNodeFlags_Framed | ImGuiTreeNodeFlags_AllowOverlap | ImGuiTreeNodeFlags_SpanAvailWidth);
  if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayNormal) && ImGui::BeginTooltip()) {
    ImGui::TextUnformatted(f.plg_->name.c_str());
    if(f.plg_->info.c_str()[0]) ImGui::TextDisabled("%s", f.plg_->info.c_str());
    ImGui::TextDisabled("ドラッグで順番を入れ替え / 右クリックでメニュー");
    ImGui::EndTooltip();
  }
  // ドラッグで順番を入れ替える
  if(ImGui::BeginDragDropSource()) {
    ImGui::SetDragDropPayload("MOVUTL_EFFECT", &i, sizeof(i));
    ImGui::TextUnformatted(f.plg_->name.c_str());
    ImGui::EndDragDropSource();
  }
  if(ImGui::BeginDragDropTarget()) {
    if(const ImGuiPayload* p = ImGui::AcceptDragDropPayload("MOVUTL_EFFECT")) act.order = effect_order_moved((int)e.filters_.size(), *(const int*)p->Data, i);
    ImGui::EndDragDropTarget();
  }
  if(ImGui::BeginPopupContextItem("##menu_context")) {
    effect_menu(e, i, act);
    ImGui::EndPopup();
  }
  const float text_x = start.x + ImGui::GetTreeNodeToLabelSpacing();
  const float end_x  = start.x + width - buttons * (bw + gap);
  const float y      = start.y + ImGui::GetStyle().FramePadding.y;
  if(!f.enabled) ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
  ImGui::RenderTextEllipsis(ImGui::GetWindowDrawList(), ImVec2(text_x, y), ImVec2(end_x, y + ImGui::GetTextLineHeight()), end_x, end_x, f.plg_->name.c_str(), nullptr, nullptr);
  if(!f.enabled) ImGui::PopStyleColor();

  ImGui::SameLine();
  ImGui::SetCursorScreenPos(ImVec2(end_x + gap, start.y));
  auto button = [&](const char* label, const char* tip) {
    const bool clicked = ImGui::Button(label, ImVec2(bw, 0));
    if(ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tip);
    ImGui::SameLine(0, gap);
    return clicked;
  };
  ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0, 0, 0, 0));
#ifdef MOVUTL_DAW
  if(vst) {
    draw_vst_edit_button("vst_fx_edit", detail::vst_filter_instance(f.instance_state));
    ImGui::SameLine(0, gap);
  }
#endif
  if(button(ICON_FA_ROTATE_LEFT "##reset", "初期値に戻す(中間点も削除)")) act.reset = i;
  if(button(ICON_FA_ELLIPSIS_VERTICAL "##more", "移動・複製など")) ImGui::OpenPopup("##menu_button");
  if(button(ICON_FA_TRASH "##del", "エフェクトを削除")) act.order = effect_order_removed((int)e.filters_.size(), i);
  ImGui::NewLine();
  ImGui::PopStyleColor();
  if(ImGui::BeginPopup("##menu_button")) {
    effect_menu(e, i, act);
    ImGui::EndPopup();
  }
  return card_open;
}

void effect_params(Entity& e, int i, uint32_t rel_frame) {
  auto& f    = e.filters_[i];
  bool dirty = false;
  if(!f.enabled) ImGui::BeginDisabled();
  if(wd_table_begin("##params")) {
    for(const auto& info : f.plg_->props.fields) {
      if(cutil::has_flag(info.flags, cutil::PropFlags::Hidden)) continue;
      const int k = f.props.index_of(info.name);
      if(k < 0 || !wd_prop_supported(info)) continue;
      if(wd_prop_row(info, {f.props, k, rel_frame, e.guid_, i, e.fend_ - e.fstart_, &f.plg_->defaults})) dirty = true;
    }
    wd_table_end();
  }
  if(!f.enabled) ImGui::EndDisabled();
  if(dirty) {
    if(auto* comp = e.get_comp()) comp->invalidate_cache_range(e.fstart_, e.fend_);
  }
}

} // namespace

void draw_effect_stack(Entity& e, uint32_t cur_frame) {
  const std::string title = std::string("エフェクト (") + std::to_string(e.filters_.size()) + ")###fx_section";
  const bool section_open = ImGui::CollapsingHeader(title.c_str(), ImGuiTreeNodeFlags_DefaultOpen | ImGuiTreeNodeFlags_AllowOverlap);
  {
    const float bw = ImGui::GetFrameHeight();
    ImGui::SameLine(ImGui::GetWindowContentRegionMax().x - bw - 2.0f);
    if(ImGui::SmallButton(ICON_FA_PLUS "##fx_add_top")) request_effect_browser();
    if(ImGui::IsItemHovered()) ImGui::SetTooltip("エフェクトを追加する (Shift+E)");
  }

  if(section_open) {
    StackAction act;
    const bool restore = pending_guid == e.guid_ && pending_open.size() == e.filters_.size();
    std::vector<int> open_now(e.filters_.size(), 1);
    for(int i = 0; i < (int)e.filters_.size(); i++) {
      MU_ASSERT(e.filters_[i].plg_ != nullptr);
      ImGui::PushID(i);
      if(restore) ImGui::SetNextItemOpen(pending_open[i] != 0);
      const bool card_open = effect_header(e, i, act);
      open_now[i]          = card_open;
      if(card_open) {
        effect_params(e, i, e.rel_frame((int)cur_frame));
        ImGui::TreePop();
      }
      ImGui::PopID();
    }
    pending_open.clear();

    if(act.reset >= 0) reset_effect(e, act.reset);
    if(act.set_all >= 0) {
      pending_open.assign(e.filters_.size(), act.set_all);
      pending_guid = e.guid_;
    }
    if(!act.order.empty()) {
      pending_open.clear();
      for(int old : act.order) pending_open.push_back(open_now[old]);
      pending_guid = e.guid_;
      graph_editor_remap_filters(e.guid_, act.order);
      reorder_effects(e, act.order);
    }

    ImGui::Spacing();
    if(ImGui::Button(ICON_FA_PLUS " エフェクトを追加", ImVec2(-FLT_MIN, 0))) request_effect_browser();
  }

  // セクションが閉じていても開けるよう、外側で描画する
  draw_effect_browser(e);
}

} // namespace mu
