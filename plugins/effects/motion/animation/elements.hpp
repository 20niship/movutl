// 画像を文字/単語/行/格子の要素に分割する。テキストは字送りから、その他は不透明部分の切れ目から求める
#pragma once
#include "glyph.hpp"
#include "keys.hpp"

namespace anim {

#define ANIM_UNIT_ITEMS "文字|単語|行|全体|格子"
enum Unit { UnitChar, UnitWord, UnitLine, UnitAll, UnitGrid };

struct Elem {
  cv::Rect r;
  int line = 0, word = 0;
  std::string ch; // テキストの文字単位のときだけ、その文字(UTF-8)
};

std::vector<Elem> elements(const FilterInData* f, mu::Image* img, int unit, int grid = 6);
// パラメータ"unit"/"grid"を読む版
inline std::vector<Elem> elements(const FilterInData* f, mu::Image* img, const Prop& p) { return elements(f, img, sel(p, "unit", 0), (int)num(p, "grid", 6)); }

} // namespace anim
