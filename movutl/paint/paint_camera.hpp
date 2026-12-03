#pragma once

#include <array>
#include <movutl/core/anim.hpp>
#include <movutl/raster/tiled_image.hpp>

namespace mu {

class PaintDocument;

// (x,y): キャンバス中央からの枠の中心px、scale: 枠の大きさ(小さいほど大きく映る)、angle: 度・時計回り
struct CameraPose {
  float x = 0, y = 0, scale = 1, angle = 0;
  bool operator==(const CameraPose&) const = default;
};

// 2Dカメラのキーフレーム。位置・拡大率・回転は同じキーにまとめる(Vec4 = x, y, scale, angle)
struct PaintCamera {
  static constexpr float kMinScale = 0.01f, kMaxScale = 100.0f;

  PAniClip<Vec4> clip{"camera", Vec4(0, 0, 1, 0)}; // キーは常に1つ以上

  CameraPose pose(int frame) const;
  void set_key(int frame, const CameraPose& p); // キーが無ければ追加する(補間の種類は保つ)
  bool operator==(const PaintCamera& o) const;
};

// カメラ枠の座標(w x hの出力の画素)をキャンバス座標にする
Vec2 camera_to_canvas(const CameraPose& p, int w, int h, const Vec2& out);
// カメラ枠の左上、右上、右下、左下(キャンバス座標)
std::array<Vec2, 4> camera_corners(const CameraPose& p, int w, int h);
// srcをカメラ枠で切り出して同じ大きさのdstへ(双線形補間)。キャンバスの外はoutside
void apply_camera(const PixelBuffer8& src, PixelBuffer8& dst, const CameraPose& p, const Vec4b& outside = {});
// frameを書き出し用に合成する(下描きを除き、2Dカメラを通す)。大きさは文書と同じ。どのスレッドからでも呼べる
void render_paint_frame(const PaintDocument& d, PixelBuffer8& out, int frame, const Vec4b& bg = {});

} // namespace mu
