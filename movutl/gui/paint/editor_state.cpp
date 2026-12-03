#include <algorithm>
#include <cmath>
#include <movutl/app/paint_commands.hpp>
#include <movutl/asset/project.hpp>
#include <movutl/gui/paint/editor_state.hpp>
#include <movutl/paint/paint_cache.hpp>
#include <movutl/paint/paint_image.hpp>

namespace mu {

PaintEditorState& paint_editor() {
  static PaintEditorState s;
  return s;
}

// ---- 文書 ----
void PaintEditorState::set_document(std::shared_ptr<PaintDocument> d) {
  cancel();                        // 操作中のツールは古い文書を参照している
  if(shared()) commit_transform(); // 文書が残るので、変形の途中のままにしない
  stop();
  link_.reset();
  doc_ = std::move(d);
  image_source.clear();
  channel_view    = kChannelRGB;
  followed_frame_ = -1;
  layer_ = prev_layer_ = doc_->top_raster();
  doc_->invalidate_display(); // 一度表示した文書に戻ることがある
  sync_transform();
  follow_cel();
}

bool PaintEditorState::new_document(int w, int h) {
  if(w <= 0 || h <= 0 || w > kMaxCanvasSize || h > kMaxCanvasSize) return false;
  auto d = std::make_shared<PaintDocument>(w, h);
  d->add_layer("レイヤー 1");
  d->mark_saved();
  set_document(std::move(d));
  return true;
}

bool PaintEditorState::open(const std::string& path) {
  auto d = open_paint_document(path, shared() ? nullptr : doc_.get());                // 自分だけが持つ文書はファイルから開き直す
  if(!d || d->width() > kMaxCanvasSize || d->height() > kMaxCanvasSize) return false; // 大きすぎると表示用の合成でメモリが尽きる
  set_document(std::move(d));
  return true;
}

bool PaintEditorState::save() { return !this->path().empty() && save_as(std::string(this->path())); }

bool PaintEditorState::save_as(const std::string& path) {
  if(is_image_path(path)) return false; // 画像ファイルを.mupの中身で上書きしない(画像は書き出し)
  commit_transform();                   // 変形の途中の画素をそのまま保存しない
  if(!save_paint_document(doc_, path)) return false;
  // 別名で保存した場合、クリップは元のファイルを参照し続ける。この後の編集が混ざらないようにすぐ読み直させる
  for(const auto& e : Project::Get()->entities)
    if(e->getType() == EntityType_Paint) static_cast<PaintEntt*>(e.get())->document();
  return true;
}

// ---- レイヤー ----
bool PaintEditorState::commit(std::unique_ptr<PaintEdit> e) {
  if(!e) return false;
  push_paint_edit(std::move(e));
  return true;
}

LayerId PaintEditorState::active_layer() const {
  if(!doc_) return 0;
  for(const LayerId id : {layer_, prev_layer_})
    if(id != kRootLayer && doc_->find(id)) return id;
  return doc_->top_raster();
}

bool PaintEditorState::editing_mask() const {
  const PaintLayer* L = doc_ ? doc_->find(active_layer()) : nullptr;
  // 色調補正レイヤーは画素を持たないので、描画はいつもマスクが対象
  return L && L->mask && (edit_mask || L->kind == LayerKind::Adjustment);
}

bool PaintEditorState::add_layer(LayerKind kind) {
  if(!doc_) return false;
  const LayerId active = active_layer();
  const auto pos       = doc_->locate(active);
  const LayerId parent = pos ? pos->parent : kRootLayer;
  const int index      = pos ? pos->index + 1 : 0;
  const std::string no = " " + std::to_string(doc_->rows().size() + 1);
  std::string name     = "レイヤー" + no;
  if(kind == LayerKind::Folder) name = "フォルダー" + no;
  if(kind == LayerKind::Paper) name = "用紙";
  if(kind == LayerKind::AnimationFolder) name = "アニメーションフォルダー" + no;
  if(!commit(doc_->insert_layer(parent, index, name, kind))) return false;
  set_active_layer(doc_->find(parent)->children[index].id);
  return true;
}

bool PaintEditorState::remove_layer() {
  if(!doc_) return false;
  const LayerId id = active_layer();
  const auto pos   = doc_->locate(id);
  if(!pos || !commit(doc_->remove_layer(id))) return false;
  const PaintLayer* p = doc_->find(pos->parent);
  // 下のレイヤー、無ければフォルダーを選ぶ
  layer_ = prev_layer_ = p->children.empty() ? pos->parent : p->children[std::max(0, pos->index - 1)].id;
  return true;
}

bool PaintEditorState::duplicate_layer() {
  if(!doc_) return false;
  const LayerId id = active_layer();
  const auto pos   = doc_->locate(id);
  if(!pos || !commit(doc_->duplicate_layer(id))) return false;
  set_active_layer(doc_->find(pos->parent)->children[pos->index + 1].id);
  return true;
}

bool PaintEditorState::merge_down() {
  if(!doc_) return false;
  const LayerId id = active_layer();
  const auto pos   = doc_->locate(id);
  if(!pos || !commit(doc_->merge_down(id))) return false;
  set_active_layer(doc_->find(pos->parent)->children[pos->index - 1].id);
  return true;
}

bool PaintEditorState::move_layer(LayerId parent, int index) {
  const LayerId id = active_layer();
  if(!doc_ || !commit(doc_->move_layer(id, parent, index))) return false;
  set_active_layer(id);
  return true;
}

bool PaintEditorState::shift_layer(int dir) {
  const auto pos = doc_ ? doc_->locate(active_layer()) : std::nullopt;
  return pos && move_layer(pos->parent, pos->index + dir);
}

bool PaintEditorState::move_layer_to(LayerId id, LayerId target, DropZone zone) {
  if(!doc_ || id == target) return false;
  const auto from     = doc_->locate(id);
  const PaintLayer* t = doc_->find(target);
  if(!from || !t) return false;
  LayerPos to{target, (int)t->children.size()};
  if(zone == DropZone::Into) {
    if(!t->is_folder()) return false;
  } else {
    const auto pos = doc_->locate(target);
    if(!pos) return false;
    to = {pos->parent, pos->index + (zone == DropZone::Above ? 1 : 0)};
  }
  if(to.parent == from->parent && from->index < to.index) to.index--; // move_layer()のindexは抜いた後の位置
  set_active_layer(id);
  return move_layer(to.parent, to.index);
}

bool PaintEditorState::set_layer_props(LayerId id, const LayerProps& p) { return doc_ && commit(doc_->set_layer_props(id, p)); }
bool PaintEditorState::add_mask() { return doc_ && commit(doc_->add_mask(active_layer())); }
bool PaintEditorState::remove_mask() { return doc_ && commit(doc_->remove_mask(active_layer())); }
bool PaintEditorState::apply_mask() { return doc_ && commit(doc_->apply_mask(active_layer())); }

// ---- 選択範囲と編集 ----
bool PaintEditorState::select_all() { return doc_ && commit(doc_->select_all()); }
bool PaintEditorState::deselect() { return doc_ && commit(doc_->deselect()); }
bool PaintEditorState::invert_selection() { return doc_ && commit(doc_->invert_selection()); }
bool PaintEditorState::clear() { return doc_ && can_edit(false) && commit(doc_->clear(active_layer(), editing_mask())); }

bool PaintEditorState::fill() { return doc_ && can_edit(false) && commit(doc_->fill_all(active_layer(), color(), color_slot == PaintColorSlot::Transparent, editing_mask())); }

bool PaintEditorState::begin_transform() {
  if(!doc_ || tools.busy() || !can_edit(false) || !doc_->begin_transform(active_layer())) return false;
  return_tool_ = tools.selected().id;
  tools.select("transform");
  return true;
}

bool PaintEditorState::commit_transform() {
  if(!doc_ || !doc_->transforming()) return false;
  if(tools.busy()) tools.cancel();
  commit(doc_->commit_transform());
  sync_transform();
  return true;
}

bool PaintEditorState::cancel_transform() {
  if(!doc_ || !doc_->transforming()) return false;
  if(tools.busy()) tools.cancel();
  doc_->cancel_transform();
  sync_transform();
  return true;
}

void PaintEditorState::sync_transform() {
  if(tools.busy()) return; // レイヤー移動のドラッグ中
  if(doc_ && doc_->transforming()) {
    if(tools.selected().id != "transform") commit_transform();
  } else if(!return_tool_.empty()) { // 確定/中止/undoで終わった
    if(tools.selected().id == "transform") tools.select(return_tool_);
    return_tool_.clear();
  }
}

// ---- ブラシと色 ----
BrushPreset* PaintEditorState::preset() { return tools.active().uses_brush() ? brushes.selected(tools.active().id) : nullptr; }

BrushSettings PaintEditorState::brush_settings() {
  auto* p         = preset();
  BrushSettings s = p ? p->current : BrushSettings();
  s.color         = color();
  if(color_slot == PaintColorSlot::Transparent) s.engine = "erase";
  return s;
}

bool PaintEditorState::step_brush_size(int dir) {
  auto* p = preset();
  if(!p) return false;
  float& size = p->current.size;
  // 太いほど刻みを大きくする。下げる時は下の区間の刻みを使い、往復で同じ値に戻るようにする
  const float ref  = dir > 0 ? size : size - 0.5f;
  const float step = ref < 10 ? 1 : ref < 30 ? 2 : ref < 100 ? 5 : ref < 200 ? 10 : 50;
  size             = std::clamp(size + (dir > 0 ? step : -step), 1.0f, kMaxBrushSize);
  return true;
}

bool PaintEditorState::step_brush_opacity(int dir) {
  auto* p = preset();
  if(!p) return false;
  // 10%刻みにそろえる
  const float v      = p->current.opacity * 10.0f;
  const float next   = dir > 0 ? std::floor(v + 1.001f) : std::ceil(v - 1.001f);
  p->current.opacity = std::clamp(next / 10.0f, kMinBrushOpacity, 1.0f);
  return true;
}

void PaintEditorState::set_color(const Vec4b& c) {
  if(color_slot == PaintColorSlot::Transparent) color_slot = PaintColorSlot::Main;
  (color_slot == PaintColorSlot::Sub ? sub_color : main_color) = c;
}

void PaintEditorState::swap_color() { color_slot = color_slot == PaintColorSlot::Main ? PaintColorSlot::Sub : PaintColorSlot::Main; }

void PaintEditorState::toggle_transparent() {
  if(color_slot == PaintColorSlot::Transparent) {
    color_slot = prev_slot_;
  } else {
    prev_slot_ = color_slot;
    color_slot = PaintColorSlot::Transparent;
  }
}

// ---- 入力 ----
void PaintEditorState::finish(bool apply) {
  if(apply)
    commit(tools.release());
  else
    tools.cancel();
  if(std::exchange(pen_eraser_, false)) tools.end_temporary();
}

bool PaintEditorState::pointer(const PenEvent& e) {
  switch(e.phase) {
    case PenPhase::Down: {
      if(!doc_) return false;
      if(tools.busy()) finish(true); // Upを取りこぼした
      sync_transform();
      stop(); // 再生中に描き始めたら止める
      if(e.eraser) pen_eraser_ = tools.begin_temporary("eraser");
      // スポイトと選択系は画素を変えないので、表示されていないセルを選んでいても使える
      const std::string& id = tools.active().id;
      if(id != "eyedropper" && id != "wand" && id != "crop" && !id.starts_with("select") && !can_edit(tools.active().uses_brush())) {
        finish(false);
        return false;
      }
      ToolContext c;
      c.doc           = doc_.get();
      c.layer         = active_layer();
      c.on_mask       = editing_mask();
      c.brush         = brush_settings();
      c.select_op     = select_op;
      c.handle_radius = kHandleRadius / view.zoom;
      c.on_pick_color = [this](const Vec4b& col) { set_color(col); };
      if(tools.press(c, e.sample)) {
        if(tools.active().uses_color() && c.brush.engine != "erase" && !c.on_mask) {
          std::erase(color_history, c.brush.color);
          color_history.insert(color_history.begin(), c.brush.color);
          if(color_history.size() > kMaxColorHistory) color_history.pop_back();
        }
        return true;
      }
      finish(false);
      return false;
    }
    case PenPhase::Move: tools.drag(e.sample); return true;
    case PenPhase::Up:
      tools.drag(e.sample);
      finish(true);
      return true;
  }
  return false;
}

} // namespace mu
