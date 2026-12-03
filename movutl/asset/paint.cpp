#include <algorithm>
#include <cstring>
#include <filesystem>
#include <movutl/asset/composition.hpp>
#include <movutl/asset/paint.hpp>
#include <movutl/asset/project.hpp>
#include <movutl/core/logger.hpp>
#include <movutl/paint/paint_cache.hpp>
#include <movutl/paint/paint_document.hpp>

namespace mu {

namespace {
constexpr int kDefaultPaintFps = 24;
}

Ref<PaintEntt> PaintEntt::Create(const char* name) {
  auto p  = cutil::make_ref<PaintEntt>();
  p->name = name;
  Project::AddEntity(p);
  return p;
}

void PaintEntt::new_document(int w, int h, int frames) {
  auto d               = std::make_shared<PaintDocument>(w, h);
  const LayerId folder = d->add_layer("A", LayerKind::AnimationFolder);
  const LayerId cel    = d->add_layer("1", LayerKind::Raster, folder);
  d->set_timeline(kDefaultPaintFps, frames); // 作成直後の状態はundoしない
  d->expose_cel(folder, 0, cel);
  d->mark_saved(); // 白紙は失っても困らないので、何か描くまで未保存扱いにしない
  std::lock_guard<std::mutex> guard(doc_mtx_);
  doc_ = std::move(d);
  path_.clear();
}

std::shared_ptr<PaintDocument> PaintEntt::document() {
  std::lock_guard<std::mutex> guard(doc_mtx_);
  if(path_.empty()) {
    if(doc_) {
      const auto lock = doc_->lock();
      path_           = doc_->path; // ペイント画面で保存された
    }
    return doc_;
  }
  const std::string want = paint_normalize_path(paint_absolute_path(path_, Project::Get()->path));
  if(doc_) {
    const auto lock = doc_->lock();
    if(doc_->path == want) return doc_;
    if(doc_->modified()) { // 切り替えると未保存の変更が失われる
      if(warned_path_ != want) LOG_F(WARNING, "PaintEntt: %s に未保存の変更があるので切り替えません。先にプロジェクトを保存してください", name.c_str());
      warned_path_ = want;
      return doc_;
    }
  }
  doc_ = open_paint_document(want);
  if(!doc_ && warned_path_ != want) {
    LOG_F(WARNING, "PaintEntt: 読み込めません: %s", want.c_str());
    warned_path_ = want;
  }
  return doc_;
}

void PaintEntt::share_document(const PaintEntt& src) {
  std::scoped_lock guard(doc_mtx_, src.doc_mtx_);
  doc_ = src.doc_;
}

bool PaintEntt::unsaved() {
  const auto d = document();
  if(!d) return false;
  const auto lock = d->lock();
  return d->modified();
}

bool PaintEntt::save_document(const char* project) {
  const auto d = document();
  if(!d) return true; // 読めていないファイルは触らない
  std::string to;
  {
    const auto lock = d->lock();
    if(!d->path.empty() && !d->modified()) return true;
    to = d->path;
  }
  if(to.empty()) {
    namespace fs     = std::filesystem;
    const fs::path p = fs::absolute(project);
    std::error_code ec;
    for(int i = 1; to.empty() || fs::exists(to, ec); i++) to = (p.parent_path() / (p.stem().string() + "_paint" + std::to_string(i) + ".mup")).string();
  }
  if(!save_paint_document(d, to)) {
    LOG_F(ERROR, "PaintEntt: 保存できませんでした: %s", to.c_str());
    return false;
  }
  std::lock_guard<std::mutex> guard(doc_mtx_);
  const auto lock = d->lock();
  path_           = d->path;
  return true;
}

bool PaintEntt::poll_changed() {
  std::shared_ptr<PaintDocument> d;
  {
    std::lock_guard<std::mutex> guard(doc_mtx_);
    d = doc_;
  }
  // 描画中は毎フレーム変わるので、描き終わってから知らせる。書き換えるのはGUIスレッドだけなのでここはロック不要
  if(!d || d->busy()) return false;
  if(!rendered_busy_.exchange(false) && d->content_revision() == seen_revision_) return false;
  seen_revision_ = d->content_revision();
  return true;
}

int PaintEntt::paint_frame(int comp_frame, float comp_fps) {
  const auto d = document();
  if(!d) return 0;
  const auto lock = d->lock();
  return d->timeline() ? paint_frame_from_comp(comp_frame - fstart_, comp_fps, start_frame_, *d->timeline()) : 0;
}

int PaintEntt::comp_frame(int paint_frame, float comp_fps) {
  const auto d = document();
  if(!d) return fstart_;
  const auto lock = d->lock();
  return fstart_ + (d->timeline() ? comp_elapsed_from_paint(paint_frame, comp_fps, start_frame_, *d->timeline()) : 0);
}

bool PaintEntt::render(Composition* cmp, Image* target, int frame) {
  MU_ASSERT(cmp);
  MU_ASSERT(target);
  const auto d = document();
  if(!d) return false;
  const int f = paint_frame(frame, cmp->framerate);
  {
    const auto lock = d->lock();
    if(d->busy()) rendered_busy_ = true;
    if(!img_ || img_revision_ != d->content_revision() || img_frame_ != f) {
      PixelBuffer8 buf;
      render_paint_frame(*d, buf, f);
      if(!img_) img_ = cutil::make_ref<Image>();
      img_->resize(buf.width(), buf.height());
      std::copy(buf.data(), buf.data() + buf.size(), img_->data());
      img_revision_ = d->content_revision();
      img_frame_    = f;
    }
  }
  const Image* src = img_.get();
  if(!filters_.empty()) {
    if(!filtered_) filtered_ = cutil::make_ref<Image>();
    filtered_->resize(img_->width, img_->height);
    std::memcpy(filtered_->data(), img_->data(), img_->size_in_bytes());
    render_filters(cmp, filtered_.get(), frame);
    src = filtered_.get();
  }
  return composite(*src, target);
}

bool PaintEntt::source_size(Vec2& size, Vec2& origin_offset) const {
  std::lock_guard<std::mutex> guard(doc_mtx_);
  origin_offset = Vec2(0, 0);
  if(!doc_) return false;
  const auto lock = doc_->lock(); // 大きさは切り抜きやundoで変わる
  size            = Vec2((float)doc_->width(), (float)doc_->height());
  return true;
}

void invalidate_changed_paint() {
  for(const auto& comp : Project::Get()->compos_)
    for(const auto& e : comp->get_all_entities())
      if(e->getType() == EntityType_Paint && static_cast<PaintEntt*>(e.get())->poll_changed()) comp->invalidate_cache_range(e->fstart_, e->fend_);
}

bool has_unsaved_project_paint() {
  const auto& entities = Project::Get()->entities;
  return std::any_of(entities.begin(), entities.end(), [](const auto& e) { return e->getType() == EntityType_Paint && static_cast<PaintEntt*>(e.get())->unsaved(); });
}

} // namespace mu
