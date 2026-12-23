#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <movutl/app/app.hpp>
#include <movutl/app/app_impl.hpp>
#include <movutl/asset/composition.hpp>
#include <movutl/asset/paint.hpp>
#include <movutl/asset/project.hpp>
#include <movutl/core/filesystem.hpp>
#include <movutl/core/logger.hpp>
#include <movutl/core/profiler.hpp>
#include <movutl/core/status_log.hpp>
#include <movutl/core/time.hpp>
#include <movutl/gui/gui.hpp>
#include <movutl/gui/paint/editor_state.hpp>
#include <movutl/gui/workspace_presets.hpp>
#include <movutl/render2d/renderer.hpp>

namespace mu {

namespace detail {
AppMain* AppMain::singleton_ = nullptr;
} // namespace detail

InputPluginTable* get_compatible_plugin(const char* path, EntityType type) {
  auto ext = fs_extension(path);
  auto app = detail::AppMain::Get();
  for(auto& plg : app->input_plugins) {
    if(plg.ext_supports(ext.c_str()) && plg.is_supports(type)) return &plg;
  }
  return nullptr;
}

std::vector<Ref<Entity>> get_selected_entts() { return detail::AppMain::Get()->entt_selected; }
void clear_selected_entts() { detail::AppMain::Get()->entt_selected.clear(); }
void select_entt(const Ref<Entity>& entt) { detail::AppMain::Get()->entt_selected.push_back(entt); }
void select_entts(const std::vector<Ref<Entity>>& entts) { detail::AppMain::Get()->entt_selected = entts; }

namespace detail {
void update_renderer_thread() {
  MOVUTL_ZONE_SCOPED_N("update_renderer_thread");
  invalidate_changed_paint();
  auto cmp = Composition::GetActiveComp();
  if(!cmp) return;
  auto* app = AppMain::Get();
  if(is_paint_workspace() && !is_window_in_workspace("Viewer")) { // コンポは表示されない。先読みが文書のロックを取り合うと描き味が落ちる
    if(app->is_playing()) app->pause();
    return;
  }
  app->render_pool.tick(cmp, app->is_playing());
}

void update_audio_thread() {
  MOVUTL_ZONE_SCOPED_N("update_audio_thread");
  auto cmp = Composition::GetActiveComp();
  if(!cmp || !cmp->audio_buf) return;
  auto* app          = AppMain::Get();
  const bool playing = app->is_playing();
  app->audio_worker.tick(cmp, playing);

  if(app->audio_player.is_running() != playing) {
    app->audio_player.set_composition(cmp);
    if(playing) {
      cmp->audio_buf->seek(cmp->frame_to_sample(cmp->get_frame())); // 再生開始位置をViewerの現在フレームへ合わせる
      app->audio_player.start();
    } else {
      app->audio_player.stop();
    }
    return;
  }

  if(playing) {
    // 前方への手動シーク(0.2秒以上先へ飛んだ)のみ追従。expect<currentは単に描画が実時間に遅れているだけなので巻き戻さない(巻き戻すと毎フレーム音声が止まり音切れする)
    int64_t expect  = cmp->frame_to_sample(cmp->get_frame());
    int64_t current = cmp->audio_buf->read_cursor();
    if(expect - current > cmp->audio_sample_rate / 5) cmp->audio_buf->seek(expect);
  }
}

void AppMain::play() {
  playing_         = true;
  last_frame_time_ = mu_now_seconds();
}

void AppMain::pause() { playing_ = false; }

void AppMain::reset() {
  playing_ = false;
  auto cmp = Composition::GetActiveComp();
  if(!cmp) return;
  cmp->frame = cmp->fstart;
}

void AppMain::goto_frame(int frame) {
  auto cmp = Composition::GetActiveComp();
  if(!cmp) return;
  cmp->frame = std::clamp(frame, cmp->fstart, cmp->fend);
  // Viewer/タイムラインクリック等の明示的なシークはここを必ず通るので、ここで直接音声を追従させる(推測に頼らない)
  if(cmp->audio_buf) cmp->audio_buf->seek(cmp->frame_to_sample(cmp->get_frame()));
}

void AppMain::update_frame_impl() {
  MOVUTL_ZONE_SCOPED_N("AppMain::update_frame_impl");
  if(!playing_) return;
  auto cmp = Composition::GetActiveComp();
  if(!cmp) return;

  double now      = mu_now_seconds();
  const double dt = 1.0 / (double)cmp->framerate;
  double lag      = now - last_frame_time_;
  if(lag < dt) return;
  // last_frame_time_ = nowで上書きすると、描画間隔(vsync)の端数ぶん毎フレーム遅れて音声(実時間)に対し映像が徐々に遅れる。
  // 経過時間を分だけ進めて端数を持ち越し、遅れが大きすぎる(0.5秒超)時のみ追従を諦めて時計を合わせ直す
  if(lag > 0.5) {
    last_frame_time_ = now;
    lag              = dt;
  }
  int steps = (int)(lag / dt);
  last_frame_time_ += steps * dt;
  int next = cmp->frame + steps;
  if(next > cmp->fend) {
    // ループ折り返しもgoto_frame()経由にして音声seekを必ず伴わせる
    goto_frame(cmp->fstart);
    last_frame_time_ = now;
  } else {
    cmp->frame = next;
  }
}

} // namespace detail

void play() { detail::AppMain::Get()->play(); }
void pause() { detail::AppMain::Get()->pause(); }
void reset() { detail::AppMain::Get()->reset(); }
void goto_frame(int frame) { detail::AppMain::Get()->goto_frame(frame); }
bool is_playing() { return detail::AppMain::Get()->is_playing(); }

void new_project() {
  Project::New();
  status_log_set_dirty(false);
  push_status_log(StatusLevel::Info, "新規プロジェクトを作成しました");
}
namespace {
bool report_save(bool ok, const std::string& path) {
  const std::string file = std::filesystem::path(path).filename().string();
  if(ok) {
    status_log_set_dirty(false); // 失敗時は未保存のままにする
    push_status_log(StatusLevel::Success, "保存しました: " + file);
  } else {
    push_status_log(StatusLevel::Error, "保存できませんでした: " + file);
  }
  return ok;
}
} // namespace

bool save_project() {
  paint_editor().commit_transform(); // 変形の途中の画素をそのまま保存しない
  const bool ok = Project::Save();
  return report_save(ok, Project::Get()->path);
}
bool save_project_as(const char* path) {
  paint_editor().commit_transform();
  return report_save(Project::Save(path), path);
}

bool open_project(const char* path) {
  const std::string file = std::filesystem::path(path).filename().string();
  if(has_unsaved_project_paint()) {
    push_status_log(StatusLevel::Error, "保存していないペイントがあります。プロジェクトを保存してから開いてください(破棄する場合は新規プロジェクトを作成)");
    return false;
  }
  if(!Project::Load(path)) {
    push_status_log(StatusLevel::Error, "プロジェクトを開けませんでした: " + file);
    return false;
  }
  status_log_set_dirty(false);
  push_status_log(StatusLevel::Success, "プロジェクトを開きました: " + file);
  return true;
}

// Projectはpygen上シングルトンインスタンスをLuaへ公開していない(beginClassはインスタンス変数アクセサのみ)ため、保存先の有無をLuaから判定するためのヘルパー
bool has_project_path() { return !Project::Get()->path.empty(); }

namespace {
bool add_filter_impl(Entity* e, const char* filter_name) {
  if(!e || !filter_name) return false;
  for(auto& plg : detail::AppMain::Get()->filters) {
    if(std::string(plg.name.c_str()) != filter_name) continue;
    FilterParam fp;
    fp.plg_ = &plg;
    fp.props.add_props(plg.defaults);
    fp.enabled = true;
    e->filters_.push_back(fp);
    if(auto* comp = e->get_comp()) comp->invalidate_cache_range(e->fstart_, e->fend_);
    return true;
  }
  LOG_F(ERROR, "add_filter_to_entity: filter not found: %s", filter_name);
  return false;
}

bool set_filter_param_impl(Entity* e, const char* filter_name, const char* param_name, float value) {
  if(!e || !filter_name || !param_name) return false;
  for(auto& f : e->filters_) {
    if(!f.plg_ || std::string(f.plg_->name.c_str()) != filter_name) continue;
    for(size_t i = 0; i < f.props.size(); i++) {
      bool matched = std::visit([&](auto&& clip) { return clip.keyname == param_name; }, f.props[i]);
      if(!matched) continue;
      f.props.set_value<float>((int)i, 0, value);
      return true;
    }
  }
  return false;
}
} // namespace

bool add_filter_to_entity(const Ref<Entity>& entt, const char* filter_name) { return add_filter_impl(entt.get(), filter_name); }
bool add_filter_to_shape(const Ref<ShapeEntt>& entt, const char* filter_name) { return add_filter_impl(entt.get(), filter_name); }
bool add_filter_to_image(const Ref<Image>& entt, const char* filter_name) { return add_filter_impl(entt.get(), filter_name); }

bool set_shape_filter_param(const Ref<ShapeEntt>& entt, const char* filter_name, const char* param_name, float value) { return set_filter_param_impl(entt.get(), filter_name, param_name, value); }
bool set_image_filter_param(const Ref<Image>& entt, const char* filter_name, const char* param_name, float value) { return set_filter_param_impl(entt.get(), filter_name, param_name, value); }

namespace {
bool save_image_png(const Ref<Image>& img, const char* path, float framerate) {
  if(!img) return false;
  OutputPluginTable* plg = nullptr;
  for(auto& p : detail::AppMain::Get()->output_plugins) {
    if(std::string(p.name) == "PNG Image/Sequence") {
      plg = &p;
      break;
    }
  }
  if(!plg || !plg->fn_init(&plg->props, &plg->defaults)) return false;
  void* handle = plg->fn_open(path, img->width, img->height, framerate, 0, 0, plg->defaults);
  if(!handle) return false;
  bool ok = plg->fn_write_frame(handle, img.get(), 0);
  ok      = plg->fn_close(handle) && ok;
  return ok;
}
} // namespace

bool export_current_frame_png(const char* path) {
  auto cmp = Composition::GetActiveComp();
  if(!cmp) return false;
  auto img = cmp->render_current_frame_main_thread();
  return save_image_png(img, path, cmp->framerate);
}

bool export_composition_video(const char* path) {
  MU_ASSERT(path != nullptr);
  auto cmp = Composition::GetActiveComp();
  if(!cmp) return false;
  std::string ext = fs_extension(path);
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return (char)std::tolower(c); });
  OutputPluginTable* plg = nullptr;
  for(auto& p : detail::AppMain::Get()->output_plugins) {
    if(!p.is_sequence && p.ext_supports(ext.c_str())) {
      plg = &p;
      break;
    }
  }
  if(!plg || (plg->fn_init && !plg->fn_init(&plg->props, &plg->defaults))) {
    LOG_F(ERROR, "export_composition_video: 対応する出力プラグインがありません: %s", path);
    return false;
  }
  void* handle = plg->fn_open(path, (int)cmp->size[0], (int)cmp->size[1], cmp->framerate, 0, 0, plg->defaults);
  if(!handle) return false;
  CPURenderer renderer;
  Ref<Image> img;
  bool ok = true;
  for(int f = cmp->fstart; ok && f <= cmp->fend; f++) {
    cmp->frame.store(f);
    ok = renderer.render_frame(cmp, f, img) && plg->fn_write_frame(handle, img.get(), f - cmp->fstart);
  }
  return plg->fn_close(handle) && ok;
}

// GLFWウィンドウの現在の画面(UI込み)をキャプチャしてPNGへ書き出す(GUIの動作確認用)
bool export_screen_png(const char* path) {
  auto img = capture_screen();
  return save_image_png(img, path, 30.0f);
}

bool select_entt_by_index(int index) {
  auto cmp = Composition::GetActiveComp();
  if(!cmp || index < 0) return false;
  std::lock_guard<std::mutex> lock(cmp->mtx);
  for(auto& layer : cmp->layers) {
    for(auto& e : layer.entts) {
      if(!e) continue;
      if(index-- > 0) continue;
      clear_selected_entts();
      select_entt(e);
      return true;
    }
  }
  return false;
}

bool add_filter_to_selected_entt(const char* filter_name) {
  auto sel = get_selected_entts();
  return !sel.empty() && add_filter_to_entity(sel[0], filter_name);
}

Ref<Entity> duplicate_asset(const Ref<Entity>& src) {
  if(!src) return nullptr;
  auto clone = Entity::fromSaveProps(src->getSaveProps());
  if(!clone) {
    LOG_F(WARNING, "duplicate_asset: unsupported entity type for '%s'", src->name.c_str());
    return nullptr;
  }
  clone->guid_ = Project::NextEntityGuid(); // 複製なのでguidは振り直す
  if(src->getType() == EntityType_Paint) static_cast<PaintEntt*>(clone.get())->share_document(static_cast<const PaintEntt&>(*src));
  return clone;
}

} // namespace mu
