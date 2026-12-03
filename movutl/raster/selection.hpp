#pragma once

#include <movutl/raster/pixel_buffer.hpp>
#include <vector>

namespace mu {

// キャンバス上の整数矩形
struct PaintRect {
  int x = 0, y = 0, w = 0, h = 0;
  bool empty() const { return w <= 0 || h <= 0; }
  bool operator==(const PaintRect&) const = default;
};
PaintRect unite(const PaintRect& a, const PaintRect& b); // 両方を囲む矩形(空は無視)

// 選択の組み合わせ方(置き換え/追加/部分解除/共通部分)
enum class SelectOp { Replace, Add, Subtract, Intersect };

// 選択範囲の輪郭の1辺(画素の境界に沿った水平か垂直の線分。キャンバス座標)
struct SelectionEdge {
  int x0, y0, x1, y1;
};

// ponytail: 8bitマスク(0〜255)を全面で持つ(4096x4096で16MB、undo履歴にも変更ごとに残る)。重ければタイル化かRLEにする
struct Selection {
  int w = 0, h = 0;
  std::vector<uint8_t> m;

  Selection() = default;
  Selection(int w, int h) : w(w), h(h), m((size_t)w * h, 0) {}
  static Selection rect(int w, int h, int x0, int y0, int x1, int y1);  // [x0,x1) x [y0,y1)
  static Selection polygon(int w, int h, const std::vector<Vec2>& pts); // 多角形(投げなわ)。偶奇規則で中心が内側の画素

  float at(int x, int y) const { return (x < 0 || y < 0 || x >= w || y >= h) ? 0.0f : m[(size_t)y * w + x] / 255.0f; }
  PaintRect bounds() const; // 少しでも選ばれた画素を囲む矩形。何も無ければ空
  void invert();
  void combine(const Selection& s, SelectOp op); // 大きさが違うsは無視する
  std::vector<SelectionEdge> outline() const;    // 半分以上選ばれた画素の輪郭(点線表示用)。全画素を走査するのでキャッシュして使う
  bool operator==(const Selection&) const = default;
};

// 「色の近い領域」の選び方(塗りつぶしと自動選択で共通)
struct FloodOptions {
  int tolerance   = 10;   // 色の許容差(0〜255。乗算済みアルファのチャンネル差の最大)
  int close_gap   = 0;    // 隙間閉じ: この幅(px)程度までの線の切れ目から漏れない
  int expand      = 0;    // 領域拡縮(px)。正で線の下へ広げ、負で縮める
  bool contiguous = true; // falseならつながっていない同色もすべて選ぶ
};
// refの(x,y)と色が近い領域を返す。limitがあればその内側だけを辿り、結果もlimit以下になる。範囲外は何も選ばない
Selection flood_select(const PixelBuffer8& ref, int x, int y, const FloodOptions& o, const Selection* limit = nullptr);

} // namespace mu
