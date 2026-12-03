#include <movutl/paint/paint_document.hpp>
#include <movutl/paint/paint_edit.hpp>

namespace mu {

PaintEdit::PaintEdit(const PaintDocument& d, std::string name) : doc_(d.handle()), name_(std::move(name)) {}

PaintDocument* PaintEdit::document() const {
  auto h = doc_.lock();
  if(!h) return nullptr;
  (*h)->cancel_pending();
  return *h;
}

// 書き換えはmark_changed()と同じロックの中で行う(間に他スレッドが合成すると、古い絵が新しいrevisionで残る)
void PixelEdit::apply(bool after) {
  auto* d = document();
  if(!d) return;
  const auto guard = d->lock();
  d->mark_changed();
  for(const auto& t : targets_) {
    TiledImage* img = d->image(t.layer, t.mask);
    if(!img) continue;
    for(const auto& p : t.patches) img->set_tile(p.tx, p.ty, after ? p.after : p.before);
  }
  if(selection_) d->apply_selection(after ? selection_->second : selection_->first);
}

void LayerEdit::apply(PaintDocument& d) {
  const auto guard = d.lock();
  d.mark_changed();
  toggle_(d);
}

void TimelineEdit::swap() {
  auto* d = document();
  if(!d) return;
  const auto guard = d->lock();
  d->mark_changed();
  std::swap(held_, d->timeline_);
}

void SelectionEdit::apply(const std::shared_ptr<const Selection>& s) {
  if(auto* d = document()) d->apply_selection(s);
}

} // namespace mu
