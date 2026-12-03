#include <algorithm>
#include <cmath>
#include <movutl/paint/paint_document.hpp>
#include <movutl/raster/blend.hpp>

namespace mu {

struct PaintDocument::Transform {
  struct Item {
    LayerId layer;
    bool mask;
    int x0, y0;       // 切り出した位置
    PixelBuffer8 src; // 変形する画素
  };
  std::vector<Item> items;
  PaintRect rect; // 変形元の矩形。中心が変形の基準
  PaintTransform t;
  SelectionPtr sel;
};

namespace {

constexpr int T = TiledImage::kTile;

// 変形の座標変換
struct Map {
  float cx, cy, dx, dy, sx, sy, c, s;
  Map(const PaintRect& r, const PaintTransform& t) : cx(r.x + r.w * 0.5f), cy(r.y + r.h * 0.5f), dx(t.dx), dy(t.dy), sx(t.sx), sy(t.sy), c(std::cos(t.angle)), s(std::sin(t.angle)) {
    if(std::abs(sx) < 0.001f) sx = 0.001f;
    if(std::abs(sy) < 0.001f) sy = 0.001f;
  }
  Vec2 apply(float x, float y) const {
    const float lx = (x - cx) * sx, ly = (y - cy) * sy;
    return Vec2(cx + dx + lx * c - ly * s, cy + dy + lx * s + ly * c);
  }
  Vec2 invert(float x, float y) const {
    const float px = x - cx - dx, py = y - cy - dy;
    return Vec2(cx + (px * c + py * s) / sx, cy + (-px * s + py * c) / sy);
  }
};

// ponytail: 2x2の補間なので大きく縮小すると間引きになる。気になれば確定時だけ多点サンプリングにする(画素中心は+0.5)
Vec4b sample(const PixelBuffer8& src, float u, float v, bool smooth) {
  const int w = src.width(), h = src.height();
  if(!(u > -1.0f && v > -1.0f && u < w + 1.0f && v < h + 1.0f)) return Vec4b();
  if(!smooth) {
    const int i = (int)std::floor(u), j = (int)std::floor(v);
    return i >= 0 && j >= 0 && i < w && j < h ? src(i, j) : Vec4b();
  }
  u -= 0.5f;
  v -= 0.5f;
  const int i = (int)std::floor(u), j = (int)std::floor(v);
  const float fx = u - i, fy = v - j;
  float rgb[3] = {}, a = 0;
  for(int k = 0; k < 4; k++) {
    const int x = i + (k & 1), y = j + (k >> 1);
    if(x < 0 || y < 0 || x >= w || y >= h) continue;
    const Vec4b& p = src(x, y);
    const float wa = ((k & 1) ? fx : 1 - fx) * ((k >> 1) ? fy : 1 - fy) * p[3]; // 透明な画素の色は混ぜない
    for(int c = 0; c < 3; c++) rgb[c] += p[c] * wa;
    a += wa;
  }
  Vec4b out;
  if(a < 0.5f) return out;
  for(int c = 0; c < 3; c++) out[c] = (unsigned char)std::min(255.0f, rgb[c] / a + 0.5f);
  out[3] = (unsigned char)std::min(255.0f, a + 0.5f);
  return out;
}

// srcを変形して描く先(キャンバス内に切り詰めた矩形)と、その中身
std::pair<PaintRect, PixelBuffer8> render(const PixelBuffer8& src, int x0, int y0, const Map& m, bool smooth, int cw, int ch) {
  const float w = (float)src.width(), h = (float)src.height();
  const Vec2 q[4] = {m.apply(x0, y0), m.apply(x0 + w, y0), m.apply(x0 + w, y0 + h), m.apply(x0, y0 + h)};
  float l = q[0][0], r = q[0][0], t = q[0][1], b = q[0][1];
  for(const auto& p : q) {
    l = std::min(l, p[0]);
    r = std::max(r, p[0]);
    t = std::min(t, p[1]);
    b = std::max(b, p[1]);
  }
  const int ix = (int)std::clamp(std::floor(l) - 1, 0.0f, (float)cw), iy = (int)std::clamp(std::floor(t) - 1, 0.0f, (float)ch);
  const PaintRect d{ix, iy, (int)std::clamp(std::ceil(r) + 1, (float)ix, (float)cw) - ix, (int)std::clamp(std::ceil(b) + 1, (float)iy, (float)ch) - iy};
  PixelBuffer8 out(d.w, d.h);
#pragma omp parallel for
  for(int y = 0; y < d.h; y++)
    for(int x = 0; x < d.w; x++) {
      const Vec2 p = m.invert(d.x + x + 0.5f, d.y + y + 0.5f);
      out(x, y)    = sample(src, p[0] - x0, p[1] - y0, smooth);
    }
  return {d, std::move(out)};
}

// bufをimgの(d.x,d.y)へ重ねる。何も無いタイルは確保しない
void draw_over(TiledImage& img, const PaintRect& d, const PixelBuffer8& buf) {
  if(d.empty()) return;
  for(int ty = d.y / T; ty * T < d.y + d.h; ty++) {
    for(int tx = d.x / T; tx * T < d.x + d.w; tx++) {
      PixelBuffer8* tile = nullptr;
      for(int y = std::max(d.y, ty * T); y < std::min(d.y + d.h, (ty + 1) * T); y++) {
        for(int x = std::max(d.x, tx * T); x < std::min(d.x + d.w, (tx + 1) * T); x++) {
          const Vec4b& s = buf(x - d.x, y - d.y);
          if(!s[3]) continue;
          if(!tile) tile = &img.writable_tile(tx, ty);
          Vec4b& p = (*tile)(x - tx * T, y - ty * T);
          if(!p[3])
            p = s;
          else
            blend_over_straight(p, s, s[3] / 255.0f);
        }
      }
    }
  }
}

// 変形する画素をimgから抜き出して返す(imgは変えない)。selがあれば選択の濃さを不透明度に掛ける
PixelBuffer8 lift(const TiledImage& img, const PaintRect& r, const Selection* sel) {
  PixelBuffer8 out(r.w, r.h);
  for(int y = 0; y < r.h; y++)
    for(int x = 0; x < r.w; x++) {
      Vec4b p = img.get(r.x + x, r.y + y);
      if(sel) p[3] = (unsigned char)div255(p[3] * sel->m[(size_t)(r.y + y) * sel->w + r.x + x]);
      if(p[3]) out(x, y) = p;
    }
  return out;
}

// 抜き出した画素をimgから消す
void cut(TiledImage& img, const PaintRect& r, const Selection* sel) {
  if(r.empty()) return;
  for(int ty = r.y / T; ty * T < r.y + r.h; ty++) {
    for(int tx = r.x / T; tx * T < r.x + r.w; tx++) {
      if(!img.find(tx, ty)) continue;
      PixelBuffer8& t = img.writable_tile(tx, ty);
      for(int y = std::max(r.y, ty * T); y < std::min(r.y + r.h, (ty + 1) * T); y++) {
        for(int x = std::max(r.x, tx * T); x < std::min(r.x + r.w, (tx + 1) * T); x++) {
          Vec4b& p        = t(x - tx * T, y - ty * T);
          const uint8_t s = sel ? sel->m[(size_t)y * sel->w + x] : 255;
          if(!s) continue;
          p[3] = (unsigned char)div255(p[3] * (255 - s));
          if(!p[3]) p = Vec4b();
        }
      }
    }
  }
}

void restore(TiledImage& img) {
  for(const auto& p : img.end_edit()) img.set_tile(p.tx, p.ty, p.before);
}

} // namespace

// unique_ptr<Transform>の生成と破棄はTransformの定義が見える所に置く
PaintDocument::PaintDocument(int w, int h) : w_(w), h_(h) { root.kind = LayerKind::Folder; }
PaintDocument::~PaintDocument() = default;

bool PaintDocument::begin_transform(LayerId layer) {
  const auto guard = lock();
  PaintLayer* L    = find(layer);
  if(busy() || !L || layer == kRootLayer) return false;
  auto state               = std::make_unique<Transform>();
  state->sel               = sel_;
  const PaintRect sel_rect = sel_ ? sel_->bounds() : PaintRect{};
  bool any                 = false;
  const auto walk          = [&](const auto& self, PaintLayer& l) -> void {
    if(l.kind == LayerKind::Raster) {
      const PaintRect r = sel_ ? sel_rect : l.img.content_bounds();
      if(!r.empty()) {
        PixelBuffer8 src = lift(l.img, r, sel_.get());
        if(!sel_ || std::any_of(src.data(), src.data() + src.size(), [](const Vec4b& p) { return p[3] != 0; })) {
          any         = true;
          state->rect = unite(state->rect, r);
          state->items.push_back({l.id, false, r.x, r.y, std::move(src)});
        }
      }
    }
    if(!sel_ && l.mask) { // マスクは中身と一緒に動かす(枠の大きさには含めない)
      const PaintRect r = l.mask->content_bounds();
      if(!r.empty()) state->items.push_back({l.id, true, r.x, r.y, lift(*l.mask, r, nullptr)});
    }
    for(auto& c : l.children) self(self, c);
  };
  walk(walk, *L);
  if(!any) return false;
  for(const auto& it : state->items) image(it.layer, it.mask)->begin_edit();
  transform_        = std::move(state);
  pending_revision_ = revision_;
  return true;
}

void PaintDocument::set_transform(const PaintTransform& t, bool smooth) {
  const auto guard = lock();
  if(!transform_) return;
  transform_->t = t;
  const Map m(transform_->rect, t);
  // ponytail: 毎回元に戻して全体を描き直す。大きなレイヤーの移動が重ければ、整数移動はタイル単位の複写にする
  for(const auto& it : transform_->items) {
    TiledImage& img = *image(it.layer, it.mask);
    restore(img);
    img.begin_edit();
    cut(img, {it.x0, it.y0, it.src.width(), it.src.height()}, it.mask ? nullptr : transform_->sel.get());
    const auto [rect, buf] = render(it.src, it.x0, it.y0, m, smooth, w_, h_);
    draw_over(img, rect, buf);
  }
  bump_revision();
}

std::unique_ptr<PaintEdit> PaintDocument::commit_transform() {
  const auto guard = lock();
  if(!transform_) return nullptr;
  if(transform_->t == PaintTransform{}) {
    cancel_transform();
    return nullptr;
  }
  set_transform(transform_->t, true);
  const auto state = std::move(transform_);
  std::vector<PixelEdit::Target> targets;
  for(const auto& it : state->items) {
    auto patches = image(it.layer, it.mask)->end_edit();
    if(!patches.empty()) targets.push_back({it.layer, it.mask, std::move(patches)});
  }
  std::optional<SelectionChange> change;
  if(state->sel) {
    const PaintRect& r = state->rect;
    PixelBuffer8 mask(r.w, r.h);
    for(int y = 0; y < r.h; y++)
      for(int x = 0; x < r.w; x++) mask(x, y)[3] = state->sel->m[(size_t)(r.y + y) * w_ + r.x + x];
    const auto [d, buf] = render(mask, r.x, r.y, Map(r, state->t), true, w_, h_);
    Selection moved(w_, h_);
    for(int y = 0; y < d.h; y++)
      for(int x = 0; x < d.w; x++) moved.m[(size_t)(d.y + y) * w_ + d.x + x] = buf(x, y)[3];
    SelectionPtr next = moved.bounds().empty() ? nullptr : std::make_shared<const Selection>(std::move(moved));
    change            = SelectionChange{state->sel, next};
    apply_selection(std::move(next));
  }
  if(targets.empty() && !change) {
    revert_revision();
    return nullptr;
  }
  bump_revision();
  return std::make_unique<PixelEdit>(*this, "変形", std::move(targets), std::move(change));
}

void PaintDocument::cancel_transform() {
  const auto guard = lock();
  if(!transform_) return;
  for(const auto& it : transform_->items)
    if(TiledImage* img = image(it.layer, it.mask)) restore(*img);
  transform_.reset();
  revert_revision();
}

PaintTransform PaintDocument::transform() const { return transform_ ? transform_->t : PaintTransform{}; }

PaintRect PaintDocument::transform_source() const { return transform_ ? transform_->rect : PaintRect{}; }

std::array<Vec2, 4> PaintDocument::transform_corners() const {
  const PaintRect r = transform_source();
  const Map m(r, transform());
  const float x0 = (float)r.x, y0 = (float)r.y, x1 = (float)(r.x + r.w), y1 = (float)(r.y + r.h);
  return {m.apply(x0, y0), m.apply(x1, y0), m.apply(x1, y1), m.apply(x0, y1)};
}

} // namespace mu
