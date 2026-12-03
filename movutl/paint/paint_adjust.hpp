#pragma once

#include <array>
#include <movutl/core/enums.hpp>
#include <movutl/core/vector.hpp>
#include <nlohmann/json_fwd.hpp>

// 色調補正レイヤー(非破壊)。パラメータはLayerPropsが持つので、変更はset_layer_props()でundoできる

namespace mu {

// 保存はadjust_type_key()の文字列なので、並びを変えても読める
enum class AdjustType { BrightnessContrast, Levels, Curves, HueSaturation, ColorBalance, Invert, Threshold, GradientMap };
constexpr int kAdjustTypes = 8;

// vの意味は種類ごと(cはチャンネル。0=RGB, 1=レッド, 2=グリーン, 3=ブルー)
//  明るさ・コントラスト: [0]明るさ(-150〜150) [1]コントラスト(-100〜100)
//  レベル補正: [c*5+0..4] 入力シャドウ, 中間調(ガンマ), 入力ハイライト, 出力シャドウ, 出力ハイライト
//  トーンカーブ: [c*4+0..3] 3次ベジェの制御点 x1,y1,x2,y2(0〜1。端点は(0,0)と(1,1))
//  色相・彩度: [0]色相(-180〜180) [1]彩度(-100〜100) [2]明度(-100〜100)
//  カラーバランス: [r*3+k] 階調r(シャドウ,中間調,ハイライト)のk(赤,緑,青方向, -100〜100)、[9]輝度を保持
//  2階調化: [0]しきい値(1〜255)
//  グラデーションマップ: [0..2]暗部の色 [3..5]明部の色(0〜255) [6]逆方向
struct Adjustment {
  static constexpr int kParams = 20;
  AdjustType type              = AdjustType::BrightnessContrast;
  std::array<float, kParams> v{};
  static Adjustment make(AdjustType type); // 何も変えない初期値(反転/2階調化/グラデーションマップは種類の既定)
  bool operator==(const Adjustment&) const = default;
};

const char* adjust_name(AdjustType t);     // 表示名
const char* adjust_type_key(AdjustType t); // 保存とコマンドidに使う名前

// dst(n画素)を補正する。透明な画素と不透明度は変えない。maskがあればアルファが「隠す量」(strideは1行の画素数)
void adjust_area(Vec4b* dst, int w, int h, const Adjustment& a, BlendType blend, float opacity, const Vec4b* mask = nullptr, int mask_stride = 0);
Vec4b adjust_color(const Adjustment& a, const Vec4b& c); // 1画素(アルファはそのまま)

nlohmann::json adjust_to_json(const Adjustment& a);
bool adjust_from_json(const nlohmann::json& j, Adjustment& out); // 知らない種類や壊れた値はfalse

} // namespace mu
