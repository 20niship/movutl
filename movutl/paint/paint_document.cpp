#include <algorithm>
#include <filesystem>
#include <fstream>
#include <movutl/paint/paint_document.hpp>
#include <movutl/paint/stroke_registry.hpp>
#include <movutl/raster/blend.hpp>
#include <nlohmann/json.hpp>
#include <unordered_map>
#include <unordered_set>

namespace mu {

namespace {

const PaintLayer* find_in(const PaintLayer& L, LayerId id) {
  if(L.id == id) return &L;
  for(const auto& c : L.children)
    if(const auto* r = find_in(c, id)) return r;
  return nullptr;
}

std::optional<LayerPos> locate_in(const PaintLayer& L, LayerId id) {
  for(int i = 0; i < (int)L.children.size(); i++) {
    if(L.children[i].id == id) return LayerPos{L.id, i};
    if(auto r = locate_in(L.children[i], id)) return r;
  }
  return std::nullopt;
}

// 自身を1とした入れ子の深さ
int tree_height(const PaintLayer& L) {
  int h = 0;
  for(const auto& c : L.children) h = std::max(h, tree_height(c));
  return h + 1;
}

// parentの下にsubtreeを置けるか
bool fits(const PaintDocument& d, LayerId parent, int subtree_height) {
  int depth = 0;
  for(auto p = d.locate(parent); parent != kRootLayer && p; p = d.locate(parent)) {
    depth++;
    parent = p->parent;
  }
  return depth + subtree_height <= kMaxLayerDepth;
}

bool has_anim_folder(const PaintLayer& L) {
  if(L.kind == LayerKind::AnimationFolder) return true;
  for(const auto& c : L.children)
    if(has_anim_folder(c)) return true;
  return false;
}

template <class F> void for_each_layer(PaintLayer& L, const F& f) {
  f(L);
  for(auto& c : L.children) for_each_layer(c, f);
}

// 呼ぶたびに、parentの[index, index+count)と預かっているレイヤー列を入れ替える。追加/削除/置き換えのすべてがこれで表せる
std::function<void(PaintDocument&)> splice(LayerId parent, int index, int count, std::vector<PaintLayer> held) {
  return [parent, index, count, held = std::move(held)](PaintDocument& d) mutable {
    PaintLayer* p = d.find(parent);
    if(!p || index + count > (int)p->children.size()) return;
    auto& v          = p->children;
    const auto first = v.begin() + index;
    std::vector<PaintLayer> removed(std::make_move_iterator(first), std::make_move_iterator(first + count));
    v.erase(first, first + count);
    count = (int)held.size();
    v.insert(v.begin() + index, std::make_move_iterator(held.begin()), std::make_move_iterator(held.end()));
    held = std::move(removed);
  };
}

std::unique_ptr<PaintEdit> apply_edit(PaintDocument& d, const char* name, std::function<void(PaintDocument&)> toggle) {
  toggle(d);
  d.mark_changed();
  return std::make_unique<LayerEdit>(d, name, std::move(toggle));
}

// マスクを丸ごと入れ替える
std::function<void(PaintDocument&)> swap_mask(LayerId id, std::optional<TiledImage> held) {
  return [id, held = std::move(held)](PaintDocument& d) mutable {
    if(auto* L = d.find(id)) std::swap(L->mask, held);
  };
}

} // namespace

// ---- レイヤー ----
PaintLayer* PaintDocument::find(LayerId id) { return const_cast<PaintLayer*>(find_in(root, id)); }
const PaintLayer* PaintDocument::find(LayerId id) const { return find_in(root, id); }
std::optional<LayerPos> PaintDocument::locate(LayerId id) const { return locate_in(root, id); }

std::vector<LayerRow> PaintDocument::rows() const {
  std::vector<LayerRow> out;
  const auto walk = [&](const auto& self, const PaintLayer& L, int depth) -> void {
    for(auto it = L.children.rbegin(); it != L.children.rend(); ++it) {
      out.push_back({it->id, depth});
      self(self, *it, depth + 1);
    }
  };
  walk(walk, root, 0);
  return out;
}

LayerId PaintDocument::top_raster() const {
  const auto r = rows();
  for(const auto& row : r)
    if(find(row.id)->kind == LayerKind::Raster) return row.id;
  return r.empty() ? kRootLayer : r.front().id;
}

PaintLayer* PaintDocument::folder(LayerId id) {
  PaintLayer* L = find(id);
  return L && L->is_folder() ? L : nullptr;
}

TiledImage* PaintDocument::image(LayerId id, bool mask) {
  PaintLayer* L = find(id);
  if(!L) return nullptr;
  if(mask) return L->mask ? &*L->mask : nullptr;
  return L->kind == LayerKind::Raster ? &L->img : nullptr;
}

PaintLayer PaintDocument::make_layer(const std::string& name, LayerKind kind) {
  PaintLayer L;
  L.name = name;
  L.id   = next_id_++;
  L.kind = kind;
  if(kind == LayerKind::Raster) L.img = TiledImage(w_, h_);
  return L;
}

LayerId PaintDocument::add_layer(const std::string& name, LayerKind kind, LayerId parent) {
  const auto guard = lock();
  cancel_pending(); // childrenの再確保でストロークの書き込み先が無効になるのを防ぐ
  if(!folder(parent) || !fits(*this, parent, 1)) return 0;
  PaintLayer L     = make_layer(name, kind);
  const LayerId id = L.id;
  folder(parent)->children.push_back(std::move(L));
  mark_changed();
  return id;
}

std::unique_ptr<PaintEdit> PaintDocument::insert_layer(LayerId parent, int index, const std::string& name, LayerKind kind) {
  const auto guard    = lock();
  const PaintLayer* p = folder(parent);
  if(busy() || !p || index < 0 || index > (int)p->children.size() || !fits(*this, parent, 1)) return nullptr;
  std::vector<PaintLayer> held;
  held.push_back(make_layer(name, kind));
  return apply_edit(*this, "レイヤーを追加", splice(parent, index, 0, std::move(held)));
}

std::unique_ptr<PaintEdit> PaintDocument::remove_layer(LayerId id) {
  const auto guard = lock();
  const auto pos   = locate(id);
  if(busy() || !pos || (pos->parent == kRootLayer && root.children.size() <= 1)) return nullptr;
  return apply_edit(*this, "レイヤーを削除", splice(pos->parent, pos->index, 1, {}));
}

std::unique_ptr<PaintEdit> PaintDocument::move_layer(LayerId id, LayerId parent, int index) {
  const auto guard    = lock();
  const auto pos      = locate(id);
  const PaintLayer* p = folder(parent);
  if(busy() || !pos || !p || find_in(*find(id), parent)) return nullptr; // 自分の中へは移せない
  const int size = (int)p->children.size() - (parent == pos->parent ? 1 : 0);
  if(index < 0 || index > size || (parent == pos->parent && index == pos->index) || !fits(*this, parent, tree_height(*find(id)))) return nullptr;
  // 呼ぶたびにfrom→to, to→fromを交互に行う
  auto toggle = [from = *pos, to = LayerPos{parent, index}](PaintDocument& d) mutable {
    PaintLayer* a = d.find(from.parent);
    if(!a || from.index >= (int)a->children.size()) return;
    PaintLayer L = std::move(a->children[from.index]);
    a->children.erase(a->children.begin() + from.index);
    PaintLayer* b = d.find(to.parent); // 抜いた後に引き直す(兄弟のアドレスがずれる)
    b->children.insert(b->children.begin() + to.index, std::move(L));
    std::swap(from, to);
  };
  return apply_edit(*this, "レイヤーを移動", std::move(toggle));
}

std::unique_ptr<PaintEdit> PaintDocument::set_layer_props(LayerId id, const LayerProps& props) {
  const auto guard = lock();
  // 属性はストロークの書き込み先(タイル)を動かさないので描画中も変えられる(名前の確定がキャンバスのクリックより後になる)
  const PaintLayer* L = find(id);
  if(id == kRootLayer || !L || props == static_cast<const LayerProps&>(*L)) return nullptr;
  auto toggle = [id, held = props](PaintDocument& d) mutable {
    if(auto* t = d.find(id)) std::swap(held, static_cast<LayerProps&>(*t));
  };
  return apply_edit(*this, "レイヤーの設定を変更", std::move(toggle));
}

std::unique_ptr<PaintEdit> PaintDocument::duplicate_layer(LayerId id) {
  const auto guard = lock();
  const auto pos   = locate(id);
  if(busy() || !pos) return nullptr;
  PaintLayer copy = *find(id);
  std::unordered_map<LayerId, LayerId> ids;
  for_each_layer(copy, [&](PaintLayer& L) {
    ids[L.id] = next_id_;
    L.id      = next_id_++;
  });
  copy.name += " のコピー";
  std::vector<PaintLayer> held;
  held.push_back(std::move(copy));
  auto insert = splice(pos->parent, pos->index + 1, 0, std::move(held));
  if(!timeline_) return apply_edit(*this, "レイヤーを複製", std::move(insert));
  // アニメーションフォルダーはセル指定も複製する
  PaintTimeline next = *timeline_;
  for(const auto& t : timeline_->tracks) {
    if(!ids.count(t.folder)) continue;
    CelTrack c = t;
    c.folder   = ids[t.folder];
    for(auto& e : c.exposures)
      if(ids.count(e.cel)) e.cel = ids[e.cel];
    next.tracks.push_back(std::move(c));
  }
  return apply_edit(*this, "レイヤーを複製", [insert = std::move(insert), held = std::optional<PaintTimeline>(std::move(next))](PaintDocument& d) mutable {
    insert(d);
    std::swap(d.timeline_, held);
  });
}

bool PaintDocument::can_merge_down(LayerId id) const {
  const auto guard = lock();
  const auto pos   = locate(id);
  if(!pos || pos->index == 0) return false;
  const PaintLayer& parent = *find(pos->parent);
  const PaintLayer& up     = parent.children[pos->index];
  const PaintLayer& lo     = parent.children[pos->index - 1];
  if(lo.kind != LayerKind::Raster || (up.kind != LayerKind::Raster && up.kind != LayerKind::Folder && up.kind != LayerKind::Adjustment) || !up.visible || !lo.visible) return false;
  if(up.kind == LayerKind::Adjustment && !up.clipping) return false;        // 補正は下の全レイヤーにかかるので、1枚へ焼くと見た目が変わる
  if(lo.clipping && !up.clipping) return false;                             // 下だけがクリッピングだと、結合後に上の分まで切り抜かれる
  return parent.kind != LayerKind::AnimationFolder && !has_anim_folder(up); // セルやセル指定を壊さない
}

std::unique_ptr<PaintEdit> PaintDocument::merge_down(LayerId id) {
  const auto guard = lock();
  if(busy() || !can_merge_down(id)) return nullptr;
  const auto pos       = locate(id);
  const auto& siblings = find(pos->parent)->children;
  const PaintLayer& up = siblings[pos->index];
  const PaintLayer& lo = siblings[pos->index - 1];

  // 2枚だけを透明の上に合成する。下の合成モードは結果のレイヤーに残すので通常で焼く
  std::vector<PaintLayer> pair{lo, up};
  pair[0].blend = Blend_Alpha;
  pair[0].draft = pair[1].draft = false;
  if(lo.clipping) pair[1].clipping = false; // 同じ下地にクリッピングしている者同士は普通に重ねる

  PaintLayer merged = lo;
  merged.opacity    = 1.0f;
  merged.img        = TiledImage(w_, h_);
  merged.mask.reset();
  constexpr int T = TiledImage::kTile;
  PixelBuffer8 tile(T, T);
  for(int ty = 0; ty * T < h_; ty++) {
    for(int tx = 0; tx * T < w_; tx++) {
      const TileArea a = tile_area(tx, ty, 0, 0, T, T, true, frame());
      tile.fill(Vec4b());
      if(!composite_layers(pair.data(), pair.size(), a, tile.data())) continue;
      bool any = false;
      for(int y = 0; y < T; y++)
        for(int x = 0; x < T; x++) {
          if(tx * T + x >= w_ || ty * T + y >= h_) tile(x, y) = Vec4b(); // フォルダーの用紙等はキャンバス外にも出る
          any |= tile(x, y)[3] != 0;
        }
      if(any) merged.img.set_tile(tx, ty, tile);
    }
  }
  std::vector<PaintLayer> held;
  held.push_back(std::move(merged));
  return apply_edit(*this, "下のレイヤーに結合", splice(pos->parent, pos->index - 1, 2, std::move(held)));
}

std::unique_ptr<PaintEdit> PaintDocument::add_mask(LayerId id) {
  const auto guard    = lock();
  const PaintLayer* L = find(id);
  if(busy() || id == kRootLayer || !L || L->mask) return nullptr;
  TiledImage mask(w_, h_);
  if(sel_) {
    for(int y = 0; y < h_; y++)
      for(int x = 0; x < w_; x++)
        if(const uint8_t s = sel_->m[(size_t)y * w_ + x]; s < 255) mask.at(x, y)[3] = 255 - s;
  }
  return apply_edit(*this, "レイヤーマスクを作成", swap_mask(id, std::move(mask)));
}

std::unique_ptr<PaintEdit> PaintDocument::remove_mask(LayerId id) {
  const auto guard    = lock();
  const PaintLayer* L = find(id);
  if(busy() || !L || !L->mask) return nullptr;
  return apply_edit(*this, "レイヤーマスクを削除", swap_mask(id, std::nullopt));
}

std::unique_ptr<PaintEdit> PaintDocument::apply_mask(LayerId id) {
  const auto guard    = lock();
  const auto pos      = locate(id);
  const PaintLayer* L = find(id);
  if(busy() || !pos || !L->mask || L->kind != LayerKind::Raster) return nullptr;
  PaintLayer baked = *L;
  baked.img.begin_edit();
  for(const auto& [k, hide] : L->mask->tiles()) {
    const int tx = TiledImage::key_tx(k), ty = TiledImage::key_ty(k);
    if(!L->img.find(tx, ty)) continue;
    PixelBuffer8& t = baked.img.writable_tile(tx, ty);
    for(int i = 0; i < TiledImage::kTile * TiledImage::kTile; i++) {
      t.data()[i][3] = (unsigned char)div255(t.data()[i][3] * (255 - hide.data()[i][3]));
      if(!t.data()[i][3]) t.data()[i] = Vec4b();
    }
  }
  baked.img.end_edit();
  baked.mask.reset();
  baked.mask_enabled = true;
  std::vector<PaintLayer> held;
  held.push_back(std::move(baked));
  return apply_edit(*this, "レイヤーマスクを適用", splice(pos->parent, pos->index, 1, std::move(held)));
}

// ---- 選択範囲 ----
void PaintDocument::apply_selection(SelectionPtr s) {
  sel_          = std::move(s);
  sel_revision_ = ++last_revision_;
}

std::unique_ptr<PaintEdit> PaintDocument::set_selection(Selection s) {
  if(busy() || s.w != w_ || s.h != h_ || s.m.size() != (size_t)w_ * h_) return nullptr;
  SelectionPtr next = s.bounds().empty() ? nullptr : std::make_shared<const Selection>(std::move(s));
  if(next && sel_ ? *next == *sel_ : next == sel_) return nullptr;
  SelectionChange change{sel_, next};
  apply_selection(std::move(next));
  return std::make_unique<SelectionEdit>(*this, std::move(change));
}

std::unique_ptr<PaintEdit> PaintDocument::select(const Selection& s, SelectOp op) {
  Selection next = sel_ ? *sel_ : Selection(w_, h_); // 選択なしに対する部分解除と共通部分は、選択なしのまま
  next.combine(s, op);
  return set_selection(std::move(next));
}

std::unique_ptr<PaintEdit> PaintDocument::select_all() { return set_selection(Selection::rect(w_, h_, 0, 0, w_, h_)); }

std::unique_ptr<PaintEdit> PaintDocument::invert_selection() {
  if(!sel_) return nullptr;
  Selection next = *sel_;
  next.invert();
  return set_selection(std::move(next));
}

Selection PaintDocument::find_region(LayerId layer, int x, int y, const RegionOptions& o, const Selection* limit) const {
  if(x < 0 || y < 0 || x >= w_ || y >= h_) return Selection(w_, h_);
  // 参照する画像を作る
  std::vector<const PaintLayer*> refs;
  if(o.refer == LayerRef::Reference) {
    const auto walk = [&](const auto& self, const PaintLayer& L) -> void {
      for(const auto& c : L.children) {
        if(!c.visible) continue;
        if(c.reference)
          refs.push_back(&c);
        else
          self(self, c);
      }
    };
    walk(walk, root);
  }
  PixelBuffer8 ref(w_, h_);
  if(o.refer == LayerRef::All) {
    composite(ref, Vec4b(), false);
  } else {
    if(refs.empty()) {
      if(const PaintLayer* L = find(layer)) refs.push_back(L);
    }
    constexpr int T = TiledImage::kTile;
    const int ntx = (w_ + T - 1) / T, nty = (h_ + T - 1) / T;
#pragma omp parallel
    {
      PixelBuffer8 tile(T, T);
#pragma omp for schedule(dynamic, 8)
      for(int i = 0; i < ntx * nty; i++) {
        const int tx = i % ntx, ty = i / ntx;
        const TileArea a = tile_area(tx, ty, 0, 0, std::min(T, w_ - tx * T), std::min(T, h_ - ty * T), true, frame());
        for(const PaintLayer* L : refs) {
          if(!render_layer(*L, a, tile.data())) continue;
          for(int y2 = 0; y2 < a.h; y2++)
            for(int x2 = 0; x2 < a.w; x2++) {
              const Vec4b& s = tile.data()[y2 * a.w + x2];
              if(s[3]) blend_over_straight(ref(tx * T + x2, ty * T + y2), s, s[3] / 255.0f);
            }
        }
      }
    }
  }
  return flood_select(ref, x, y, o, limit);
}

// ---- 塗りつぶし・消去 ----
std::unique_ptr<PaintEdit> PaintDocument::paint_region(const char* name, LayerId id, const Selection* region, const Vec4b& color, float opacity, bool erase, bool on_mask) {
  const auto guard = lock();
  TiledImage* img  = image(id, on_mask);
  if(busy() || !img) return nullptr;
  // マスクはアルファが「隠す量」なので、塗る=隠す量を消す、消す=隠す量を塗る
  Vec4b c = color;
  if(on_mask) {
    erase = !erase;
    c     = Vec4b{0, 0, 0, 255};
  }
  const bool lock   = !on_mask && find(id)->lock_alpha;
  const PaintRect b = region ? region->bounds() : PaintRect{0, 0, w_, h_};
  if(b.empty() || (erase && lock)) return nullptr;
  constexpr int T = TiledImage::kTile;
  img->begin_edit();
  for(int ty = b.y / T; ty * T < b.y + b.h; ty++) {
    for(int tx = b.x / T; tx * T < b.x + b.w; tx++) {
      if((erase || lock) && !img->find(tx, ty)) continue; // 何も無い所は消せないし、ロック中は塗れない
      PixelBuffer8* t = nullptr;
      for(int y = std::max(b.y, ty * T); y < std::min(b.y + b.h, (ty + 1) * T); y++) {
        for(int x = std::max(b.x, tx * T); x < std::min(b.x + b.w, (tx + 1) * T); x++) {
          const float cov = (region ? region->at(x, y) : 1.0f) * opacity * (erase ? 1.0f : c[3] / 255.0f);
          if(cov <= 0.0f) continue;
          if(!t) t = &img->writable_tile(tx, ty);
          Vec4b& d = (*t)(x - tx * T, y - ty * T);
          if(erase) {
            d[3] = (unsigned char)std::clamp(d[3] * (1.0f - cov) + 0.5f, 0.0f, 255.0f);
            if(!d[3]) d = Vec4b();
          } else if(lock) {
            if(d[3])
              for(int k = 0; k < 3; k++) d[k] = (unsigned char)(d[k] + (c[k] - d[k]) * cov + 0.5f);
          } else {
            blend_over_straight(d, c, cov);
          }
        }
      }
    }
  }
  auto patches = img->end_edit();
  if(patches.empty()) return nullptr;
  bump_revision(); // 変わったタイルだけ再合成すればよい
  std::vector<PixelEdit::Target> targets;
  targets.push_back({id, on_mask, std::move(patches)});
  return std::make_unique<PixelEdit>(*this, name, std::move(targets));
}

std::unique_ptr<PaintEdit> PaintDocument::fill(LayerId layer, int x, int y, const Vec4b& color, const FillOptions& o, bool erase, bool on_mask) {
  const auto guard = lock();
  if(busy() || !image(layer, on_mask)) return nullptr;
  const Selection region = find_region(layer, x, y, o, sel_.get());
  return paint_region("塗りつぶし", layer, &region, color, std::clamp(o.opacity, 0.0f, 1.0f), erase, on_mask);
}

std::unique_ptr<PaintEdit> PaintDocument::clear(LayerId layer, bool on_mask) { return paint_region("消去", layer, sel_.get(), Vec4b{0, 0, 0, 255}, 1.0f, true, on_mask); }

// ---- ストローク ----
bool PaintDocument::begin_stroke(LayerId layer, const BrushSettings& s, bool on_mask) {
  const auto guard = lock();
  TiledImage* img  = image(layer, on_mask);
  if(!img || busy()) return false;
  BrushSettings b = s;
  if(on_mask) { // paint_region()と同じく、塗る=隠す量を消す
    b.engine = s.engine == "erase" ? "paint" : "erase";
    b.color  = Vec4b{0, 0, 0, 255};
    b.blend  = Blend_Alpha;
  }
  auto st = StrokeRegistry::Get().create(b.engine, img, b);
  if(!st) return false;
  stroke_clip_ = sel_;
  st->set_clip(stroke_clip_.get());
  stroke_layer_ = layer;
  stroke_mask_  = on_mask;
  stroke_lock_  = !on_mask && find(layer)->lock_alpha;
  img->begin_edit();
  stroke_           = std::move(st);
  pending_revision_ = revision_;
  return true;
}

void PaintDocument::add_sample(const PenSample& p) {
  const auto guard = lock();
  if(!stroke_) return;
  stroke_->feed(p);
  if(stroke_lock_) image(stroke_layer_, false)->restore_alpha();
  bump_revision();
}

void PaintDocument::tick(float dt) {
  const auto guard = lock();
  if(!stroke_) return;
  stroke_->tick(dt);
  if(stroke_lock_) image(stroke_layer_, false)->restore_alpha();
  // ponytail: tickで画素が変わるかは描画方式次第なので毎回変更扱い。変わったタイルが無ければ再合成は起きない
  bump_revision();
}

std::unique_ptr<PaintEdit> PaintDocument::end_stroke() {
  const auto guard = lock();
  if(!stroke_) return nullptr;
  TiledImage* img = image(stroke_layer_, stroke_mask_);
  stroke_->finish();
  if(stroke_lock_) img->restore_alpha();
  stroke_.reset();
  stroke_clip_.reset();
  auto patches = img->end_edit();
  if(patches.empty()) {
    revert_revision();
    return nullptr;
  }
  bump_revision();
  std::vector<PixelEdit::Target> targets;
  targets.push_back({stroke_layer_, stroke_mask_, std::move(patches)});
  return std::make_unique<PixelEdit>(*this, "ストローク", std::move(targets));
}

void PaintDocument::cancel_stroke() {
  const auto guard = lock();
  if(!stroke_) return;
  stroke_.reset(); // end()は呼ばない(水彩等が確定の書き込みをしないように)
  stroke_clip_.reset();
  if(TiledImage* img = image(stroke_layer_, stroke_mask_))
    for(const auto& p : img->end_edit()) img->set_tile(p.tx, p.ty, p.before);
  revert_revision();
}

void PaintDocument::revert_revision() {
  if(pending_revision_)
    revision_ = pending_revision_;
  else
    bump_revision();
}

// ---- タイムライン ----
std::unique_ptr<PaintEdit> PaintDocument::edit_timeline(const char* name, PaintTimeline next) {
  const auto guard = lock();
  if(busy() || timeline_ == next) return nullptr;
  std::optional<PaintTimeline> held = std::move(timeline_);
  timeline_                         = std::move(next);
  mark_changed();
  return std::make_unique<TimelineEdit>(*this, name, std::move(held));
}

std::unique_ptr<PaintEdit> PaintDocument::set_timeline(int fps, int frame_count) {
  PaintTimeline next = timeline_.value_or(PaintTimeline{});
  next.fps           = std::clamp(fps, 1, PaintTimeline::kMaxFps);
  next.frame_count   = std::clamp(frame_count, 1, PaintTimeline::kMaxFrames);
  return edit_timeline(timeline_ ? "タイムラインの設定" : "新規タイムライン", std::move(next));
}

std::unique_ptr<PaintEdit> PaintDocument::expose_cel(LayerId folder, int frame, LayerId cel) {
  const auto pos      = locate(cel);
  const PaintLayer* f = find(folder);
  if(!timeline_ || !f || f->kind != LayerKind::AnimationFolder || (cel != kEmptyCel && (!pos || pos->parent != folder)) || frame < 0 || frame >= timeline_->frame_count) return nullptr;
  PaintTimeline next = *timeline_;
  next.set_exposure(folder, frame, cel);
  return edit_timeline("セルを指定", std::move(next));
}

std::unique_ptr<PaintEdit> PaintDocument::erase_exposure(LayerId folder, int frame) {
  if(!timeline_) return nullptr;
  PaintTimeline next = *timeline_;
  next.set_exposure(folder, frame, 0);
  return edit_timeline("セル指定を削除", std::move(next));
}

std::unique_ptr<PaintEdit> PaintDocument::move_exposure(LayerId folder, int from, int to) {
  const CelTrack* t = timeline_ ? timeline_->track(folder) : nullptr;
  if(!t || from == to || to < 0 || to >= timeline_->frame_count) return nullptr;
  const int i = t->index_at(from);
  if(i < 0 || t->exposures[i].start != from) return nullptr;
  const LayerId cel  = t->exposures[i].cel;
  PaintTimeline next = *timeline_;
  next.set_exposure(folder, to, cel);
  next.set_exposure(folder, from, 0);
  return edit_timeline("セル指定を移動", std::move(next));
}

std::unique_ptr<PaintEdit> PaintDocument::add_cel(LayerId folder, int frame, const std::string& name) {
  const auto guard    = lock();
  const PaintLayer* f = find(folder);
  if(busy() || !timeline_ || !f || f->kind != LayerKind::AnimationFolder || frame < 0 || frame >= timeline_->frame_count || !fits(*this, folder, 1)) return nullptr;
  std::vector<PaintLayer> held;
  held.push_back(make_layer(name, LayerKind::Raster));
  PaintTimeline next = *timeline_;
  next.set_exposure(folder, frame, held.back().id);
  auto insert = splice(folder, (int)f->children.size(), 0, std::move(held));
  return apply_edit(*this, "新規アニメーションセル", [insert = std::move(insert), t = std::optional<PaintTimeline>(std::move(next))](PaintDocument& d) mutable {
    insert(d);
    std::swap(d.timeline_, t);
  });
}

LayerId PaintDocument::animation_folder_of(LayerId id) const {
  for(auto pos = locate(id); pos; id = pos->parent, pos = locate(id))
    if(find(id)->kind == LayerKind::AnimationFolder) return id;
  return 0;
}

bool PaintDocument::hidden_by_timeline(LayerId id) const {
  if(!timeline_) return false;
  for(auto pos = locate(id); pos; id = pos->parent, pos = locate(id))
    if(find(pos->parent)->kind == LayerKind::AnimationFolder && timeline_->cel_at(pos->parent, frame()) != id) return true;
  return false;
}

void PaintDocument::set_frame(int f) {
  if(!timeline_) return;
  const auto guard = lock();
  const int from = frame(), to = std::clamp(f, 0, timeline_->frame_count - 1);
  frame_ = to;
  // 同じ指定が続く間は絵が変わらないので表示し直さない
  const bool changed = std::any_of(timeline_->tracks.begin(), timeline_->tracks.end(), [&](const CelTrack& t) { return t.index_at(from) != t.index_at(to); });
  if(changed) invalidate_display();
}

void PaintDocument::set_onion(const OnionSkin& o) {
  if(o == onion_) return;
  const bool shown = o.enabled || onion_.enabled;
  onion_           = o;
  if(shown && timeline_) invalidate_display();
}

// ---- 合成 ----
void PaintDocument::set_light_table(std::vector<LightItem> items) {
  const auto guard = lock();
  if(items == light_) return;
  light_ = std::move(items);
  invalidate_display();
}

void PaintDocument::show_light_table(bool show) {
  const auto guard = lock();
  if(show == light_shown_) return;
  light_shown_ = show;
  if(!light_.empty()) invalidate_display();
}

void PaintDocument::composite_tile(PixelBuffer8& out, const TileArea& a, const Vec4b& bg, bool light) const {
  constexpr int T = TiledImage::kTile;
  static thread_local std::vector<Vec4b> buf;
  // 色調補正は下地色にかけない(書き出しと同じ絵にする)ので、透明の上に合成してから下地を敷く
  const bool under = bg[3] && has_adjustment(root);
  buf.assign((size_t)a.w * a.h, under ? Vec4b() : bg);
  size_t paper = 0; // ライトテーブルは一番下の用紙の上に敷く
  if(light && light_shown_ && !light_.empty()) {
    const auto& c = root.children;
    while(paper < c.size() && (c[paper].kind == LayerKind::Paper || (paper && c[paper].clipping))) paper++;
    composite_layers(c.data(), paper, a, buf.data());
    std::vector<const PaintLayer*> cels;
    for(const auto& item : light_) cels.push_back(item.cel ? find(item.cel) : nullptr);
    composite_light_table(light_, cels, a, buf.data());
  }
  composite_layers(root.children.data() + paper, root.children.size() - paper, a, buf.data());
  if(under)
    for(Vec4b& p : buf) {
      Vec4b d = bg;
      blend_over_straight(d, p, p[3] / 255.0f);
      p = d;
    }
  for(int y = 0; y < a.h; y++) std::copy_n(buf.data() + (size_t)y * a.w, a.w, &out(a.tx * T, a.ty * T + y));
}

void PaintDocument::composite_frame(PixelBuffer8& out, int frame, const Vec4b& bg, bool draft) const {
  const auto guard = lock();
  if(out.width() != w_ || out.height() != h_) out.resize(w_, h_);
  constexpr int T = TiledImage::kTile;
  const int ntx = (w_ + T - 1) / T, nty = (h_ + T - 1) / T;
#pragma omp parallel for schedule(dynamic, 8)
  for(int i = 0; i < ntx * nty; i++) {
    const int tx = i % ntx, ty = i / ntx;
    composite_tile(out, tile_area(tx, ty, 0, 0, std::min(T, w_ - tx * T), std::min(T, h_ - ty * T), draft, frame), bg);
  }
}

std::vector<PaintRect> PaintDocument::composite_dirty(PixelBuffer8& out, const Vec4b& bg) {
  const auto guard = lock();
  std::unordered_set<uint64_t> keys;
  for_each_layer(root, [&](PaintLayer& L) {
    L.img.take_dirty(keys);
    if(L.mask) L.mask->take_dirty(keys);
  });
  // 表示用の合成だけオニオンスキンを重ねる
  const auto tile = [&](int tx, int ty) {
    constexpr int T = TiledImage::kTile;
    TileArea a      = tile_area(tx, ty, 0, 0, std::min(T, w_ - tx * T), std::min(T, h_ - ty * T), true, frame());
    a.onion         = &onion_;
    composite_tile(out, a, bg, true);
  };
  if(std::exchange(all_dirty_, false) || out.width() != w_ || out.height() != h_) {
    if(out.width() != w_ || out.height() != h_) out.resize(w_, h_);
    const int ntx = (w_ + TiledImage::kTile - 1) / TiledImage::kTile, nty = (h_ + TiledImage::kTile - 1) / TiledImage::kTile;
#pragma omp parallel for schedule(dynamic, 8)
    for(int i = 0; i < ntx * nty; i++) tile(i % ntx, i / ntx);
    return {{0, 0, w_, h_}};
  }
  std::vector<PaintRect> rects;
  for(const uint64_t k : keys) {
    const int x = TiledImage::key_tx(k) * TiledImage::kTile, y = TiledImage::key_ty(k) * TiledImage::kTile;
    if(x >= 0 && y >= 0 && x < w_ && y < h_) rects.push_back({x, y, std::min(TiledImage::kTile, w_ - x), std::min(TiledImage::kTile, h_ - y)});
  }
#pragma omp parallel for if(rects.size() > 32)
  for(int i = 0; i < (int)rects.size(); i++) tile(rects[i].x / TiledImage::kTile, rects[i].y / TiledImage::kTile);
  return rects;
}

Vec4b PaintDocument::pick(int x, int y) const {
  Vec4b d;
  if(x < 0 || y < 0 || x >= w_ || y >= h_) return d;
  constexpr int T = TiledImage::kTile;
  composite_layers(root.children.data(), root.children.size(), tile_area(x / T, y / T, x % T, y % T, 1, 1, true, frame()), &d);
  return d;
}

// ---- 保存と読み込み ----
namespace {
constexpr char kMagic[4]       = {'M', 'U', 'P', '1'}; // 版はJSONヘッダのversionで区別する
constexpr int kVersion         = 4;                    // 使う機能に応じて2(タイムライン無し)/3/4(カメラか音声)で書き、旧版でも開けるようにする
constexpr uint32_t kMaxHeader  = 1u << 24;
constexpr int kMaxSize         = 65536;
constexpr const char* kKinds[] = {"raster", "folder", "paper", "animation", "adjustment"}; // LayerKindの順

nlohmann::json layer_json(const PaintLayer& L) {
  nlohmann::json j = {
    {"id", L.id},
    {"kind", kKinds[(int)L.kind]},
    {"name", L.name},
    {"visible", L.visible},
    {"opacity", L.opacity},
    {"blend", (int)L.blend},
    {"clipping", L.clipping},
    {"lock_alpha", L.lock_alpha},
    {"draft", L.draft},
    {"reference", L.reference},
    {"mask_enabled", L.mask_enabled},
    {"color", {L.color[0], L.color[1], L.color[2], L.color[3]}},
    {"tiles", L.img.tile_count()},
  };
  if(L.mask) j["mask_tiles"] = L.mask->tile_count();
  if(L.kind == LayerKind::Adjustment) j["adjust"] = adjust_to_json(L.adjust);
  if(L.is_folder()) {
    j["children"] = nlohmann::json::array();
    for(const auto& c : L.children) j["children"].push_back(layer_json(c));
  }
  return j;
}

// タイルはヘッダのツリーを前順(自分の画素、マスク、子)にたどった順で並ぶ
void write_tiles(std::ofstream& f, const TiledImage& img) {
  for(const auto& [k, tile] : img.tiles()) {
    const int32_t t[2] = {TiledImage::key_tx(k), TiledImage::key_ty(k)};
    f.write((const char*)t, sizeof(t));
    f.write((const char*)tile.data(), tile.size_in_bytes());
  }
}
void write_layer(std::ofstream& f, const PaintLayer& L) {
  write_tiles(f, L.img);
  if(L.mask) write_tiles(f, *L.mask);
  for(const auto& c : L.children) write_layer(f, c);
}

bool read_tiles(std::ifstream& f, TiledImage& img, size_t n) {
  const int ntx = (img.width() + TiledImage::kTile - 1) / TiledImage::kTile, nty = (img.height() + TiledImage::kTile - 1) / TiledImage::kTile;
  for(size_t i = 0; i < n; i++) {
    int32_t t[2];
    PixelBuffer8 tile(TiledImage::kTile, TiledImage::kTile);
    if(!f.read((char*)t, sizeof(t)) || t[0] < 0 || t[1] < 0 || t[0] >= ntx || t[1] >= nty) return false;
    if(!f.read((char*)tile.data(), tile.size_in_bytes())) return false;
    img.set_tile(t[0], t[1], tile);
  }
  return true;
}

// 版1のレイヤー(平らな列)は、版2の項目を持たないラスターとして同じように読める
bool read_layer(std::ifstream& f, const nlohmann::json& j, PaintLayer& L, int w, int h, int depth) {
  if(depth > kMaxLayerDepth) return false;
  const std::string kind = j.value("kind", std::string(kKinds[0]));
  const auto k           = std::find(std::begin(kKinds), std::end(kKinds), kind);
  if(k == std::end(kKinds)) return false;
  L.kind         = (LayerKind)(k - std::begin(kKinds));
  L.id           = j.value("id", (LayerId)0);
  L.name         = j.value("name", std::string("レイヤー"));
  L.visible      = j.value("visible", true);
  L.opacity      = j.value("opacity", 1.0f);
  L.blend        = (BlendType)j.value("blend", 0);
  L.clipping     = j.value("clipping", false);
  L.lock_alpha   = j.value("lock_alpha", false);
  L.draft        = j.value("draft", false);
  L.reference    = j.value("reference", false);
  L.mask_enabled = j.value("mask_enabled", true);
  if(j.contains("color"))
    for(int i = 0; i < 4; i++) L.color[i] = j["color"].at(i).get<uint8_t>();
  if(L.kind == LayerKind::Adjustment && (!j.contains("adjust") || !adjust_from_json(j["adjust"], L.adjust))) return false; // 知らない補正は黙って落とさない
  const size_t tiles = j.value("tiles", (size_t)0);
  if(L.kind == LayerKind::Raster) L.img = TiledImage(w, h);
  if(L.kind != LayerKind::Raster && tiles) return false;
  if(!read_tiles(f, L.img, tiles)) return false;
  if(j.contains("mask_tiles")) {
    L.mask.emplace(w, h);
    if(!read_tiles(f, *L.mask, j["mask_tiles"].get<size_t>())) return false;
  }
  if(L.is_folder() && j.contains("children")) {
    for(const auto& cj : j.at("children")) {
      L.children.emplace_back();
      if(!read_layer(f, cj, L.children.back(), w, h, depth + 1)) return false;
    }
  }
  return true;
}
} // namespace

bool PaintDocument::save(const std::string& path) const {
  nlohmann::json j;
  j["version"] = !timeline_ ? 2 : timeline_->camera || !timeline_->audio.empty() ? 4 : 3;
  j["width"]   = w_;
  j["height"]  = h_;
  j["next_id"] = next_id_;
  j["root"]    = nlohmann::json::array();
  for(const auto& L : root.children) j["root"].push_back(layer_json(L));
  if(timeline_) {
    auto tracks = nlohmann::json::array();
    for(const auto& t : timeline_->tracks) {
      auto exposures = nlohmann::json::array();
      for(const auto& e : t.exposures) exposures.push_back({e.start, e.cel});
      tracks.push_back({{"folder", t.folder}, {"exposures", std::move(exposures)}});
    }
    j["timeline"] = {{"fps", timeline_->fps}, {"frames", timeline_->frame_count}, {"tracks", std::move(tracks)}};
    timeline_extras_to_json(j["timeline"], *timeline_, path);
  }
  const std::string head = j.dump();
  if(head.size() > kMaxHeader) return false; // 読み戻せないファイルは作らない
  const std::string tmp = path + ".tmp";     // 書き込みに失敗しても既存のファイルを壊さない
  std::ofstream f(tmp, std::ios::binary);
  if(!f) return false;
  const uint32_t hl = (uint32_t)head.size();
  f.write(kMagic, 4);
  f.write((const char*)&hl, 4);
  f.write(head.data(), head.size());
  for(const auto& L : root.children) write_layer(f, L);
  f.close();
  std::error_code ec;
  if(f) std::filesystem::rename(tmp, path, ec);
  if(f && !ec) return true;
  std::filesystem::remove(tmp, ec);
  return false;
}

std::unique_ptr<PaintDocument> PaintDocument::load(const std::string& path) try {
  std::ifstream f(path, std::ios::binary);
  if(!f) return nullptr;
  char magic[4];
  uint32_t hl = 0;
  if(!f.read(magic, 4) || std::string(magic, 4) != std::string(kMagic, 4) || !f.read((char*)&hl, 4) || hl == 0 || hl > kMaxHeader) return nullptr;
  std::string head(hl, '\0');
  if(!f.read(head.data(), hl)) return nullptr;
  auto j = nlohmann::json::parse(head, nullptr, false);
  if(j.is_discarded() || !j.contains("width") || !j.contains("height")) return nullptr;
  const int version = j.value("version", 1);
  const char* key   = version == 1 ? "layers" : "root";
  if(version < 1 || version > kVersion || !j.contains(key) || !j[key].is_array()) return nullptr; // 新しい版は黙って情報を落とさず読まない
  const int w = j["width"].get<int>(), h = j["height"].get<int>();
  if(w <= 0 || h <= 0 || w > kMaxSize || h > kMaxSize) return nullptr;
  auto doc = std::make_unique<PaintDocument>(w, h);
  for(const auto& lj : j[key]) {
    doc->root.children.emplace_back();
    if(!read_layer(f, lj, doc->root.children.back(), w, h, 1)) return nullptr;
  }
  // idが無い(版1)か重複するレイヤーには振り直す
  LayerId next = std::max<LayerId>(1, j.value("next_id", (LayerId)1));
  for_each_layer(doc->root, [&](PaintLayer& L) { next = std::max(next, L.id + 1); });
  std::unordered_set<LayerId> used{kRootLayer};
  for(auto& top : doc->root.children)
    for_each_layer(top, [&](PaintLayer& L) {
      if(!used.insert(L.id).second) used.insert(L.id = next++);
    });
  doc->next_id_ = next;
  if(j.contains("timeline")) {
    const auto& tj = j.at("timeline");
    PaintTimeline t;
    t.fps         = std::clamp(tj.at("fps").get<int>(), 1, PaintTimeline::kMaxFps);
    t.frame_count = std::clamp(tj.at("frames").get<int>(), 1, PaintTimeline::kMaxFrames);
    for(const auto& track : tj.at("tracks")) {
      const LayerId folder = track.at("folder").get<LayerId>();
      for(const auto& e : track.at("exposures")) {
        const int start = e.at(0).get<int>();
        if(start >= 0 && start < PaintTimeline::kMaxFrames) t.set_exposure(folder, start, e.at(1).get<LayerId>());
      }
    }
    timeline_extras_from_json(tj, t, path);
    doc->timeline_ = std::move(t);
  }
  return doc;
} catch(const nlohmann::json::exception&) {
  return nullptr; // ヘッダの値の型が違う
}

} // namespace mu
