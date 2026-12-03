#pragma once

#include <array>
#include <cstdint>
#include <cutil/prop.hpp>
#include <memory>
#include <movutl/core/enums.hpp>
#include <movutl/core/vector.hpp>
#include <movutl/raster/pixel_buffer.hpp>
#include <string>
#include <vector>

namespace mu {

inline constexpr float kBrushSizeMax = 2000.0f; // 直径の上限(px)

// 筆圧カーブ: cubic-bezier(x1,y1,x2,y2)。端点は(0,0)と(1,1)
using BrushCurve = std::array<float, 4>;
inline constexpr BrushCurve kLinearCurve{1.0f / 3, 1.0f / 3, 2.0f / 3, 2.0f / 3};
// 筆圧t(0〜1)をカーブに通した値(0〜1)。直線(x1==y1かつx2==y2)ならtをそのまま返す
float eval_brush_curve(const BrushCurve& c, float t);

// ペン入力1サンプル。座標はキャンバス座標(px)、pressureは0〜1(マウスは1固定)
struct PenSample {
  float x = 0, y = 0;
  float pressure = 1.0f;
};

// ---- ブラシ先端(形) ----
// スタンプ1回につき1回だけ呼ばれる(ピクセルごとの仮想呼び出しにはならない)。派生クラスで任意の形を作れる
struct TipParams {
  float radius = 5;     // 半径(px)
  float angle  = 0;     // 回転(ラジアン、時計回りが正)
  float cx = 0, cy = 0; // スタンプ中心(maskローカルの連続座標。ピクセル(i,j)の中心は(i+0.5,j+0.5))
};
class BrushTip {
public:
  virtual ~BrushTip() = default;
  // w x hのmask(0〜1の被覆率、行優先、0で初期化済み)へ形を書く
  virtual void render(const TipParams& p, int w, int h, float* mask) const = 0;
};

// 円形。hardnessが1で縁までべた塗り、0で中心から縁へ線形に薄くなる。
// aaは縁をぼかす最低の幅(px)。1が標準、0はぼかさない
class CircleTip : public BrushTip {
public:
  explicit CircleTip(float hardness = 0.8f, float aa = 1.0f) : hardness_(hardness), aa_(aa) {}
  void render(const TipParams& p, int w, int h, float* mask) const override;

private:
  float hardness_, aa_;
};

// 画像先端(Photoshopのブラシ先端と同じ規約: 黒=描く、白=描かない、アルファも掛ける)。画像は先端の直径に正規化して貼る
class ImageTip : public BrushTip {
public:
  explicit ImageTip(std::shared_ptr<const PixelBuffer8> img) : img_(std::move(img)) {}
  void render(const TipParams& p, int w, int h, float* mask) const override;

private:
  std::shared_ptr<const PixelBuffer8> img_;
};

// 画像ファイル(png/jpg等)を読む。失敗時はnullptr。ブラシ先端・テクスチャ・パターン画像の読み込みに使う(assets/brushes/)
std::shared_ptr<PixelBuffer8> load_brush_image(const std::string& path);
// assets/brushes/内のファイル名で読む(読めた画像はキャッシュする)。パス区切りを含む名前と読めないファイルはnullptr
std::shared_ptr<const PixelBuffer8> brush_asset(const std::string& file);
std::vector<std::string> list_brush_assets(); // assets/brushes/内の画像のファイル名(名前順)

// ---- 紙目テクスチャ ----
// キャンバス座標に固定され(ストロークが動いても紙目は動かない)、被覆率に掛ける。濃い所ほどよく乗り、薄い所は乗らない
struct BrushTexture {
  std::shared_ptr<const PixelBuffer8> img; // 輝度を使う(白=よく乗る)。nullなら無効
  float scale = 1.0f;                      // 画像1pxがキャンバス何pxか
  float depth = 1.0f;                      // 0で無効、1で最大
  float sample(int x, int y) const;        // 掛ける係数(0〜1)
};

struct BrushSettings {
  std::string engine = "paint"; // StrokeRegistryに登録された描画方式の名前

  float size            = 10.0f; // 直径(px)
  float hardness        = 0.8f;  // tip未指定時の円形先端の硬さ
  float opacity         = 1.0f;  // 0〜1
  float spacing         = 0.1f;  // スタンプ間隔(サイズ比)
  bool pressure_size    = true;
  bool pressure_opacity = false;
  Vec4b color           = Vec4b{0, 0, 0, 255};

  std::shared_ptr<const BrushTip> tip; // 先端。nullならtip_name、それも空なら円形(hardness)
  std::string tip_name;                // TipRegistryに登録された先端の名前
  BrushTexture texture;

  float angle       = 0;     // 先端の回転(ラジアン)
  bool angle_follow = false; // 進行方向に先端を向ける
  float size_jitter = 0;     // 0〜1。スタンプごとにサイズを最大この割合だけ縮める
  float scatter     = 0;     // スタンプ位置のばらつき(サイズ比)
  uint32_t seed     = 1;     // ばらつきの乱数種(ストロークごとに同じ結果になる)

  int stabilization = 0; // 手ブレ補正の強さ(0〜100)。BrushToolで入力に掛ける

  float airbrush_rate = 2.0f; // "airbrush": 止まっている間に1秒あたり積む濃さ(opacityの倍数)

  std::shared_ptr<const PixelBuffer8> pattern; // "pattern": 色の代わりに貼る画像
  float pattern_scale = 1.0f;

  float tone_pitch = 6.0f;   // "tone": 網点の間隔(px)
  float tone_angle = 0.785f; // "tone": 網点の角度(ラジアン)

  int particle_count  = 8;    // "particle": 1スタンプあたりの粒数
  float particle_size = 0.2f; // "particle": 粒の大きさ(スタンプ半径比)

  float water_mix      = 0.5f; // "watercolor": 下地の色との混ざりやすさ(0〜1)
  float edge_darkening = 0.5f; // "watercolor": 縁の濃さ(0〜1)

  cutil::Prop params; // プラグインのブラシ固有パラメータ(StrokePluginTable::fn_initで宣言)

  // ここから下の既定値は「何もしない」。メンバーを増やすとStrokeの配置が変わるのでブラシプラグインは再ビルドが要る
  BrushCurve size_curve    = kLinearCurve; // pressure_sizeの時の筆圧カーブ
  BrushCurve opacity_curve = kLinearCurve; // pressure_opacityの時の筆圧カーブ
  float flow               = 1.0f;         // 流量(0〜1)。スタンプごとの濃さに掛ける
  int antialias            = 2;            // 0:なし 1:弱 2:中 3:強。画像先端は0(2値化)だけが効く
  BlendType blend          = Blend_Alpha;  // ブラシの合成モード(消しゴムには効かない)
  float taper_in           = 0;            // 入り: 描き始めからこの長さ(px)で太くなる
  float taper_out          = 0;            // 抜き: 描き終わりのこの長さ(px)で細くなる。この長さだけ表示が遅れる
  std::string tip_file;                    // 先端の画像(assets/brushes/内のファイル名)。tipが無ければ使う(tip_nameより優先)
  std::string texture_file;                // 紙質の画像。texture.imgが無ければ使う
};

} // namespace mu
