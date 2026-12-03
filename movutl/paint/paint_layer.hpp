#pragma once

#include <movutl/core/enums.hpp>
#include <movutl/paint/paint_adjust.hpp>
#include <movutl/raster/tiled_image.hpp>
#include <optional>
#include <string>
#include <vector>

namespace mu {

// 文書内で一意で、移動やundoをまたいで変わらない(削除したidも再利用しない)。0は一番外側(root)
using LayerId                = uint32_t;
constexpr LayerId kRootLayer = 0;
constexpr int kMaxLayerDepth = 16; // rootの直下を1とする入れ子の上限(合成が階層ごとに作業領域を持つ)

enum class LayerKind { Raster, Folder, Paper, AnimationFolder, Adjustment };

// レイヤーの属性(画素と構成以外)。set_layer_props()でまとめて変更する
struct LayerProps {
  std::string name{"レイヤー"};
  bool visible      = true;
  float opacity     = 1.0f;
  BlendType blend   = Blend_Alpha;
  bool clipping     = false; // 下のレイヤーでクリッピング
  bool lock_alpha   = false; // 透明ピクセルをロック
  bool draft        = false; // 下描き(書き出しと塗りつぶしの参照に含めない)
  bool reference    = false; // 参照レイヤー
  bool mask_enabled = true;
  Vec4b color{255, 255, 255, 255}; // 用紙の色(Paperのみ)
  Adjustment adjust{};             // 色調補正の内容(Adjustmentのみ。画素は持たず、下の合成結果を補正する)
  bool operator==(const LayerProps&) const = default;
};

struct PaintLayer : LayerProps {
  LayerId id     = 0;
  LayerKind kind = LayerKind::Raster;
  TiledImage img;                   // Rasterの画素
  std::optional<TiledImage> mask;   // レイヤーマスク。アルファが「隠す量」(タイルが無い所は全部見える)
  std::vector<PaintLayer> children; // Folder/AnimationFolderの中身。[0]が一番下

  bool is_folder() const { return kind == LayerKind::Folder || kind == LayerKind::AnimationFolder; }
};

struct PaintTimeline;
struct OnionSkin;

// タイル(tx,ty)内の矩形。合成の単位
struct TileArea {
  int tx, ty, x, y, w, h; // x,y,w,hはタイル内の位置と大きさ
  bool draft = true;      // 下描きレイヤーを含めるか

  const PaintTimeline* timeline = nullptr; // あればアニメーションフォルダーはframeのセルだけを表示する
  int frame                     = 0;
  const OnionSkin* onion        = nullptr;
};

// 兄弟レイヤー列をdst(w x h)へ下から重ねる。クリッピングとフォルダーを解決する。何か描けばtrue
bool composite_layers(const PaintLayer* layers, size_t n, const TileArea& a, Vec4b* dst, int depth = 0);
bool has_adjustment(const PaintLayer& folder); // 中に色調補正レイヤーがあるか
// レイヤー1枚の中身(マスク適用後、不透明度と合成モードは適用前)をdstへ書く。中身が無ければfalse
bool render_layer(const PaintLayer& L, const TileArea& a, Vec4b* dst);

} // namespace mu
