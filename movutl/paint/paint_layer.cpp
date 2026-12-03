#include <array>
#include <movutl/paint/paint_layer.hpp>
#include <movutl/paint/paint_timeline.hpp>
#include <movutl/raster/blend.hpp>

namespace mu {
namespace {

struct Src {
  const Vec4b* p = nullptr; // 無ければ中身なし
  int stride     = 0;
};

// 作業領域。再帰の階層ごとに別の面を使う(確保はスレッドごとに初回だけ)
Vec4b* scratch(int depth, int slot) {
  static thread_local std::array<std::vector<Vec4b>, (kMaxLayerDepth + 1) * 4> pool;
  auto& v = pool[depth * 4 + slot];
  if(v.empty()) v.resize(TiledImage::kTile * TiledImage::kTile);
  return v.data();
}

bool shown(const PaintLayer& L, const TileArea& a) { return L.visible && L.opacity > 0.0f && (a.draft || !L.draft); }

// アニメーションフォルダーの現在のフレームをbufへ重ねる。何か描けばtrue
bool composite_cels(const PaintLayer& L, const TileArea& a, Vec4b* buf, int depth) {
  const CelTrack* t = a.timeline->track(L.id);
  if(!t) return false;
  const auto cel = [&](LayerId id) -> const PaintLayer* {
    for(const auto& c : L.children)
      if(c.id == id) return &c;
    return nullptr;
  };
  bool drawn = false;
  if(a.onion && a.onion->enabled) {
    for(const OnionCel& o : onion_cels(*t, a.frame, *a.onion)) {
      const PaintLayer* c = cel(o.cel);
      if(!c) continue;
      Vec4b* tmp = scratch(depth, 3);
      std::fill_n(tmp, a.w * a.h, Vec4b());
      if(!composite_layers(c, 1, a, tmp, depth + 1)) continue;
      for(int i = 0; i < a.w * a.h; i++)
        if(tmp[i][3]) blend_over_straight(buf[i], Vec4b{o.color[0], o.color[1], o.color[2], tmp[i][3]}, tmp[i][3] / 255.0f * o.opacity);
      drawn = true;
    }
  }
  if(const PaintLayer* c = cel(t->cel_at(a.frame))) drawn |= composite_layers(c, 1, a, buf, depth + 1);
  return drawn;
}

// レイヤーの中身。そのまま使えるタイルは複製せず指すだけで、加工が要る時はbufに作る
Src content(const PaintLayer& L, const TileArea& a, Vec4b* buf, int depth) {
  const PixelBuffer8* mask = L.mask && L.mask_enabled ? L.mask->find(a.tx, a.ty) : nullptr;
  Src s;
  if(L.kind == LayerKind::Raster) {
    const PixelBuffer8* tile = L.img.find(a.tx, a.ty);
    if(!tile) return {};
    s = {&(*tile)(a.x, a.y), TiledImage::kTile};
    if(!mask) return s;
    for(int y = 0; y < a.h; y++) std::copy_n(s.p + y * s.stride, a.w, buf + y * a.w);
  } else if(L.kind == LayerKind::Paper) {
    std::fill_n(buf, a.w * a.h, L.color);
  } else if(L.kind == LayerKind::Adjustment) {
    return {};
  } else {
    if(depth >= kMaxLayerDepth) return {};
    std::fill_n(buf, a.w * a.h, Vec4b());
    const bool cels = L.kind == LayerKind::AnimationFolder && a.timeline;
    if(!(cels ? composite_cels(L, a, buf, depth) : composite_layers(L.children.data(), L.children.size(), a, buf, depth + 1))) return {};
  }
  if(mask) {
    for(int y = 0; y < a.h; y++)
      for(int x = 0; x < a.w; x++) {
        unsigned char& al = buf[y * a.w + x][3];
        al                = (unsigned char)div255(al * (255 - (*mask)(a.x + x, a.y + y)[3]));
      }
  }
  return {buf, a.w};
}

// 1画素を下地dへ重ねる。Clipは下地の不透明度を保ち、下地のある所だけ色を変える
template <BlendType B, bool Clip> void blend_layer_pixel(Vec4b& d, Vec4b s, float opacity) {
  const float a = s[3] / 255.0f * opacity;
  if(a <= 0.0f) return;
  if constexpr(Clip) {
    if(d[3] == 0) return;
    for(int c = 0; c < 3; c++) d[c] = (unsigned char)(d[c] + (blend_channel<B>(d[c], s[c]) - d[c]) * a + 0.5f);
  } else {
    if constexpr(B != Blend_Alpha) {
      // 下地(d)が不透明なほど合成式の結果を使い、透明なら元の色のまま
      const float da = d[3] / 255.0f;
      for(int c = 0; c < 3; c++) s[c] = (unsigned char)(s[c] + (blend_channel<B>(d[c], s[c]) - s[c]) * da + 0.5f);
    }
    blend_over_straight(d, s, a);
  }
}

template <bool Clip> void blend_area(Vec4b* dst, const Src& s, const TileArea& a, BlendType blend, float opacity) {
  with_blend(blend, [&](auto B) {
    for(int y = 0; y < a.h; y++)
      for(int x = 0; x < a.w; x++) blend_layer_pixel<decltype(B)::value, Clip>(dst[y * a.w + x], s.p[y * s.stride + x], opacity);
  });
}

// dst(下の合成結果)を色調補正する
void adjust_below(const PaintLayer& L, const TileArea& a, Vec4b* dst) {
  const PixelBuffer8* mask = L.mask && L.mask_enabled ? L.mask->find(a.tx, a.ty) : nullptr;
  adjust_area(dst, a.w, a.h, L.adjust, L.blend, L.opacity, mask ? &(*mask)(a.x, a.y) : nullptr, TiledImage::kTile);
}

} // namespace

bool has_adjustment(const PaintLayer& folder) {
  return std::any_of(folder.children.begin(), folder.children.end(), [](const PaintLayer& c) { return c.kind == LayerKind::Adjustment || has_adjustment(c); });
}

bool composite_layers(const PaintLayer* layers, size_t n, const TileArea& a, Vec4b* dst, int depth) {
  bool drawn = false;
  for(size_t i = 0, next = 0; i < n; i = next) {
    // クリッピングしていない色調補正は下のすべてにかかる。これを下地にしたクリッピングは無く、上は普通に重ねる
    if(layers[i].kind == LayerKind::Adjustment) {
      next = i + 1;
      if(shown(layers[i], a)) adjust_below(layers[i], a, dst);
      continue;
    }
    // layers[i]を下地として、直後に続くクリッピングレイヤーをまとめて扱う
    for(next = i + 1; next < n && layers[next].clipping;) next++;
    const PaintLayer& base = layers[i];
    if(!shown(base, a)) continue;
    const Src s = content(base, a, scratch(depth, 0), depth);
    if(!s.p) continue;
    drawn        = true;
    Vec4b* group = nullptr;
    for(size_t k = i + 1; k < next; k++) {
      if(!shown(layers[k], a)) continue;
      const bool adjust = layers[k].kind == LayerKind::Adjustment;
      const Src c       = adjust ? Src{} : content(layers[k], a, scratch(depth, 2), depth);
      if(!adjust && !c.p) continue;
      if(!group) {
        group = scratch(depth, 1);
        for(int y = 0; y < a.h; y++) std::copy_n(s.p + y * s.stride, a.w, group + y * a.w);
      }
      if(adjust)
        adjust_below(layers[k], a, group);
      else
        blend_area<true>(group, c, a, layers[k].blend, layers[k].opacity);
    }
    blend_area<false>(dst, group ? Src{group, a.w} : s, a, base.blend, base.opacity);
  }
  return drawn;
}

bool render_layer(const PaintLayer& L, const TileArea& a, Vec4b* dst) {
  const Src s = content(L, a, scratch(0, 0), 0);
  if(!s.p) return false;
  for(int y = 0; y < a.h; y++) std::copy_n(s.p + y * s.stride, a.w, dst + y * a.w);
  return true;
}

} // namespace mu
