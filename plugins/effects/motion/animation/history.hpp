// 過去フレームの入力画像の保持。描画したフレームだけが残るので、無いフレームは呼び出し側が現在の画像で代用する
#pragma once
#include "anim.hpp"

namespace anim {

// 今のフレームの入力画像を記録する。keyはフィルタの種類(fnのfp)
void history_push(const void* key, const FilterInData* f);
// absフレーム目の入力画像(サイズが今と違うもの、無いものは空)
cv::Mat history_get(const void* key, const FilterInData* f, int frame);

} // namespace anim
