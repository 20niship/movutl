// アニメーションセルパレット(ライトテーブル): 他のセルや参考画像を下に敷く
#include <IconsFontAwesome6.h>
#include <cmath>
#include <filesystem>
#include <imgui.h>
#include <movutl/core/status_log.hpp>
#include <movutl/gui/paint/cel_timeline_panel.hpp>
#include <movutl/gui/paint/editor_state.hpp>
#include <movutl/gui/workspace_presets.hpp>
#include <movutl/paint/paint_image.hpp>

namespace mu {
namespace {

class AnimCelPanel final : public UIPanel {
public:
  void Update() override {
    if(ImGui::Begin(paint_window_title("anim_cel").c_str(), &open)) {
      if(PaintDocument* d = paint_editor().doc())
        light_table(*d);
      else
        ImGui::TextDisabled("キャンバスがありません");
    }
    ImGui::End();
  }

private:
  void light_table(PaintDocument& d) {
    ImGui::SeparatorText("ライトテーブル");
    std::vector<LightItem> items = d.light_table();
    const PaintLayer* active     = d.find(paint_editor().active_layer());
    ImGui::BeginDisabled(!active);
    if(ImGui::Button(ICON_FA_LAYER_GROUP " 選択中のセルを登録")) {
      LightItem item;
      item.cel  = active->id;
      item.tint = true;
      items.push_back(std::move(item));
    }
    ImGui::EndDisabled();
    ImGui::SetItemTooltip("選択中のレイヤー(セル)を下に敷く");
    if(ImGui::Button(ICON_FA_IMAGE " 参考画像を登録")) ImGui::OpenPopup("##light_image");
    if(ImGui::BeginPopup("##light_image")) {
      ImGui::SetNextItemWidth(320);
      const bool enter = ImGui::InputTextWithHint("##path", "画像ファイルのパス(PNG/JPEG)", path_, sizeof(path_), ImGuiInputTextFlags_EnterReturnsTrue);
      if(ImGui::Button("登録") || enter) {
        const PixelBuffer8 img = load_image(path_, PaintEditorState::kMaxCanvasSize);
        if(img.width() > 0) {
          LightItem item;
          item.image = place_light_image(img, d.width(), d.height());
          item.name  = std::filesystem::path(path_).filename().string();
          items.push_back(std::move(item));
          ImGui::CloseCurrentPopup();
        } else {
          push_status_log(StatusLevel::Error, std::string("画像を読み込めません: ") + path_);
        }
      }
      ImGui::EndPopup();
    }
    if(items.empty()) ImGui::TextDisabled("登録した絵は表示だけに使い、書き出しには含めません");

    int remove = -1;
    for(int i = 0; i < (int)items.size(); i++) {
      LightItem& item         = items[i];
      const PaintLayer* layer = item.cel ? d.find(item.cel) : nullptr;
      std::string name        = item.name;
      if(item.cel) {
        const auto pos = d.locate(item.cel);
        name           = !layer ? "(削除されたセル)" : pos && pos->parent ? d.find(pos->parent)->name + " / " + layer->name : layer->name;
      }
      ImGui::PushID(i);
      ImGui::Separator();
      if(ImGui::Button(item.visible ? ICON_FA_EYE "##visible" : ICON_FA_EYE_SLASH "##visible")) item.visible = !item.visible;
      ImGui::SetItemTooltip("表示/非表示");
      ImGui::SameLine();
      if(ImGui::Button(ICON_FA_TRASH "##remove")) remove = i;
      ImGui::SetItemTooltip("ライトテーブルから外す");
      ImGui::SameLine();
      ImGui::TextUnformatted(name.c_str());
      int percent = (int)std::lround(item.opacity * 100);
      ImGui::SetNextItemWidth(-ImGui::GetFontSize() * 5);
      if(ImGui::SliderInt("不透明度", &percent, 0, 100, "%d%%", ImGuiSliderFlags_AlwaysClamp)) item.opacity = percent / 100.0f;
      ImGui::Checkbox("色を変える", &item.tint);
      if(item.tint) {
        ImGui::SameLine();
        float v[3] = {item.color[0] / 255.0f, item.color[1] / 255.0f, item.color[2] / 255.0f};
        if(ImGui::ColorEdit3("##color", v, ImGuiColorEditFlags_NoInputs))
          for(int k = 0; k < 3; k++) item.color[k] = (unsigned char)std::lround(v[k] * 255.0f);
      }
      ImGui::PopID();
    }
    if(remove >= 0) items.erase(items.begin() + remove);
    d.set_light_table(std::move(items)); // 変化が無ければ何もしない
  }

  char path_[512] = {};
};

} // namespace

Ref<UIPanel> make_anim_cel_panel() { return cutil::make_ref<AnimCelPanel>(); }

} // namespace mu
