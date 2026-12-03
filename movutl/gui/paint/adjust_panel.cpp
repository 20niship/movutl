#include <IconsFontAwesome6.h>
#include <algorithm>
#include <cmath>
#include <movutl/gui/paint/adjust_panel.hpp>
#include <movutl/gui/widgets.hpp>
#include <movutl/gui/workspace_presets.hpp>

namespace mu {
namespace {

constexpr const char* kIcons[kAdjustTypes] = {ICON_FA_SUN, ICON_FA_CHART_COLUMN, ICON_FA_BEZIER_CURVE, ICON_FA_PALETTE, ICON_FA_SCALE_BALANCED, ICON_FA_CIRCLE_HALF_STROKE, ICON_FA_SQUARE, ICON_FA_FILL}; // AdjustTypeの順
constexpr const char* kChannels            = "RGB\0レッド\0グリーン\0ブルー\0";

struct AdjustPanel final : UIPanel {
  void Update() override {
    if(ImGui::Begin(paint_window_title("adjust").c_str(), &open)) {
      auto& st = paint_editor();
      ImGui::TextUnformatted("色調補正レイヤーを追加");
      ImGui::BeginDisabled(!st.doc() || st.doc()->busy());
      const float w = ImGui::CalcTextSize("グラデーションマップ").x + ImGui::GetFrameHeight() * 1.6f;
      for(int i = 0; i < kAdjustTypes; i++) {
        if(i) flow_same_line(w);
        if(ImGui::Button((std::string(kIcons[i]) + "  " + adjust_name((AdjustType)i)).c_str(), ImVec2(w, 0))) {
          // Photoshopと同じく、追加した補正の設定をすぐ触れるようにプロパティを前に出す
          if(st.add_adjustment((AdjustType)i)) ImGui::SetWindowFocus(paint_window_title("layer_prop").c_str());
        }
      }
      ImGui::EndDisabled();
    }
    ImGui::End();
  }
};

struct ChannelPanel final : UIPanel {
  void Update() override {
    if(ImGui::Begin(paint_window_title("channels").c_str(), &open)) {
      int& view          = paint_editor().channel_view;
      constexpr int kRGB = PaintEditorState::kChannelRGB, kAlpha = PaintEditorState::kChannelAlpha;
      struct Row {
        const char* name;
        int bits;
      };
      constexpr Row kRows[] = {{"RGB", kRGB}, {"レッド", 1}, {"グリーン", 2}, {"ブルー", 4}, {"アルファ(不透明度)", kAlpha}};
      for(const Row& r : kRows) {
        ImGui::PushID(r.bits);
        const bool shown = (view & r.bits) == r.bits;
        if(ImGui::Button(shown ? ICON_FA_EYE "##eye" : "##eye", ImVec2(ImGui::GetFrameHeight() * 1.3f, 0))) {
          // アルファは単独で表示する。色のチャンネルはすべては消せない
          if(r.bits == kAlpha)
            view = shown ? kRGB : kAlpha;
          else if(r.bits == kRGB || view == kAlpha)
            view = r.bits;
          else if(view != r.bits)
            view ^= r.bits;
        }
        ImGui::SetItemTooltip("表示/非表示");
        ImGui::SameLine();
        if(ImGui::Selectable(r.name, view == r.bits)) view = r.bits;
        ImGui::PopID();
      }
      ImGui::Separator();
      ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
      ImGui::TextWrapped("表示だけの切替です(書き出しと保存は変わりません)");
      ImGui::PopStyleColor();
    }
    ImGui::End();
  }
};

} // namespace

Ref<UIPanel> make_adjust_panel() { return cutil::make_ref<AdjustPanel>(); }
Ref<UIPanel> make_channel_panel() { return cutil::make_ref<ChannelPanel>(); }

bool adjustment_menu_items(AdjustType& picked) {
  bool chosen = false;
  for(int i = 0; i < kAdjustTypes; i++)
    if(ImGui::MenuItem((std::string(adjust_name((AdjustType)i)) + "...").c_str())) {
      picked = (AdjustType)i;
      chosen = true;
    }
  return chosen;
}

void adjustment_rows(PaintEditorState& st, LayerId id, LayerLiveEdit& live) {
  const PaintLayer& L = *st.doc()->find(id);
  Adjustment a        = L.adjust;
  auto& v             = a.v;
  bool changed        = false;
  const auto slider   = [&](const char* label, int i, float min, float max, const char* fmt = "%.0f", ImGuiSliderFlags flags = 0) {
    wd_row(label);
    ImGui::PushID(i);
    changed |= ImGui::SliderFloat("##v", &v[i], min, max, fmt, flags | ImGuiSliderFlags_AlwaysClamp);
    ImGui::PopID();
  };
  static int channel = 0, range = 1; // 表示している対象(設定ではない)
  const auto choose = [&](const char* label, int* value, const char* items) {
    wd_row(label);
    ImGui::PushID(label);
    ImGui::Combo("##v", value, items);
    ImGui::PopID();
  };

  switch(a.type) {
    case AdjustType::BrightnessContrast:
      slider("明るさ", 0, -150, 150);
      slider("コントラスト", 1, -100, 100);
      break;
    case AdjustType::Levels: {
      choose("チャンネル", &channel, kChannels);
      const int b = channel * 5;
      slider("入力 シャドウ", b, 0, 253);
      slider("入力 中間調", b + 1, 0.1f, 9.99f, "%.2f", ImGuiSliderFlags_Logarithmic);
      slider("入力 ハイライト", b + 2, 2, 255);
      slider("出力 シャドウ", b + 3, 0, 255);
      slider("出力 ハイライト", b + 4, 0, 255);
      break;
    }
    case AdjustType::Curves: {
      choose("チャンネル", &channel, kChannels);
      wd_row("カーブ", "2つの点をドラッグする(左下が暗部、右上が明部)");
      std::array<float, 4> c;
      std::copy_n(&v[channel * 4], 4, c.begin());
      ImGui::PushID(channel);
      if(wd_bezier_handle_editor(c, std::clamp(ImGui::GetContentRegionAvail().x, 80.0f, 200.0f))) {
        c[1] = std::clamp(c[1], 0.0f, 1.0f);
        c[3] = std::clamp(c[3], 0.0f, 1.0f);
        std::copy_n(c.begin(), 4, &v[channel * 4]);
        changed = true;
      }
      ImGui::PopID();
      break;
    }
    case AdjustType::HueSaturation:
      slider("色相", 0, -180, 180);
      slider("彩度", 1, -100, 100);
      slider("明度", 2, -100, 100);
      break;
    case AdjustType::ColorBalance: {
      choose("階調", &range, "シャドウ\0中間調\0ハイライト\0");
      slider("シアン - レッド", range * 3, -100, 100);
      slider("マゼンタ - グリーン", range * 3 + 1, -100, 100);
      slider("イエロー - ブルー", range * 3 + 2, -100, 100);
      wd_row("輝度を保持");
      bool keep = v[9] != 0;
      if(ImGui::Checkbox("##keep", &keep)) {
        v[9]    = keep;
        changed = true;
      }
      break;
    }
    case AdjustType::Invert: break;
    case AdjustType::Threshold: slider("しきい値", 0, 1, 255); break;
    case AdjustType::GradientMap: {
      const auto color = [&](const char* label, int i) {
        wd_row(label);
        ImGui::PushID(i);
        float c[3] = {v[i] / 255.0f, v[i + 1] / 255.0f, v[i + 2] / 255.0f};
        if(ImGui::ColorEdit3("##v", c)) {
          for(int k = 0; k < 3; k++) v[i + k] = std::round(c[k] * 255.0f);
          changed = true;
        }
        ImGui::PopID();
      };
      color("暗部の色", 0);
      color("明部の色", 3);
      wd_row("逆方向");
      bool reverse = v[6] != 0;
      if(ImGui::Checkbox("##reverse", &reverse)) {
        v[6]    = reverse;
        changed = true;
      }
      break;
    }
  }
  if(a.type != AdjustType::Invert) {
    wd_row("");
    if(ImGui::Button(ICON_FA_ROTATE_LEFT " 初期値に戻す")) {
      LayerProps p = L;
      p.adjust     = Adjustment::make(a.type);
      st.set_layer_props(id, p);
      return;
    }
  }
  if(changed) {
    LayerProps p = L;
    p.adjust     = a;
    live.preview(*st.doc(), id, p);
  }
}

} // namespace mu
