#include <cstring>
#include <imgui.h>
#include <movutl/app/app_impl.hpp>
#include <movutl/app/paint_commands.hpp>
#include <movutl/audio/audio_mixer.hpp>
#include <movutl/core/status_log.hpp>
#include <movutl/gui/paint/anim_export.hpp>
#include <movutl/gui/paint/cel_timeline_panel.hpp>
#include <movutl/gui/paint/editor_state.hpp>
#include <movutl/paint/xdts.hpp>

namespace mu {

ExportSource make_paint_export_source(std::shared_ptr<PaintDocument> d, bool keep_alpha) {
  ExportSource s;
  if(!d) return s;
  const auto lock = d->lock();
  if(!d->timeline()) return s;
  const PaintTimeline& t = *d->timeline();
  s.width                = d->width();
  s.height               = d->height();
  s.framerate            = (float)t.fps;
  s.fend                 = t.frame_count - 1;
  s.current              = d->frame();
  const Vec4b bg         = keep_alpha ? Vec4b() : Vec4b(255, 255, 255, 255);
  s.video                = [d, bg, buf = std::make_shared<PixelBuffer8>()](int f, Ref<Image>& out) {
    render_paint_frame(*d, *buf, f, bg);
    if(!out) out = cutil::make_ref<Image>();
    out->resize(buf->width(), buf->height());
    std::copy_n(buf->data(), (size_t)buf->width() * buf->height(), out->data());
    return true;
  };
  if(!t.audio.empty()) {
    const auto sound    = make_paint_audio(t);
    s.audio_sample_rate = sound->comp->audio_sample_rate;
    s.audio_channels    = sound->comp->audio_channels;
    s.audio             = [sound](int f, std::vector<int16_t>& out) {
      Composition* c   = sound->comp.get();
      const int64_t s0 = c->frame_to_sample(f), s1 = c->frame_to_sample(f + 1);
      const int n = (int)std::max<int64_t>(1, s1 - s0);
      out.assign((size_t)n * c->audio_channels, 0);
      mix_audio_range(c, s0, n, out.data());
    };
  }
  return s;
}

void draw_paint_anim_menu(void (*open_path)(void (*)(const char*))) {
  PaintDocument* d    = paint_editor().doc();
  const bool timeline = d && d->timeline();
  if(ImGui::BeginMenu("アニメーションを書き出し", timeline)) {
    auto& plugins = detail::AppMain::Get()->output_plugins;
    if(plugins.empty()) ImGui::TextDisabled("出力プラグインが登録されていません");
    for(int i = 0; i < (int)plugins.size(); i++) {
      const std::string label = std::string(plugins[i].is_sequence ? "連番画像: " : "") + plugins[i].name;
      if(ImGui::MenuItem(label.c_str())) open_export_window(i, [doc = paint_editor().shared_doc()](bool sequence) { return make_paint_export_source(doc, sequence); });
    }
    ImGui::EndMenu();
  }
  if(ImGui::MenuItem("タイムシート(XDTS)を書き出し", nullptr, false, timeline)) {
    open_path([](const char* p) {
      const PaintDocument* doc = paint_editor().doc();
      const bool ok            = doc && export_xdts(*doc, p);
      push_status_log(ok ? StatusLevel::Success : StatusLevel::Error, std::string(ok ? "タイムシートを書き出しました: " : "タイムシートを書き出せません: ") + p);
    });
  }
  if(ImGui::MenuItem("タイムシート(XDTS)を読み込み", nullptr, false, d != nullptr)) {
    open_path([](const char* p) {
      auto& st = paint_editor();
      if(!st.doc() || st.tools.busy()) return;
      st.commit_transform();
      std::string error;
      if(auto edit = import_xdts(*st.doc(), p, &error)) {
        push_paint_edit(std::move(edit));
        push_status_log(StatusLevel::Success, std::string("タイムシートを読み込みました: ") + p);
      } else {
        push_status_log(StatusLevel::Error, error + ": " + p);
      }
    });
  }
}

} // namespace mu
