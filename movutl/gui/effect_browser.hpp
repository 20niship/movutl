// エフェクト追加ポップアップ(検索/お気に入り/最近使ったもの/分類ツリー)
#pragma once
#include <movutl/asset/entity.hpp>

namespace mu {

// 次のdraw_effect_browser()でポップアップを開く(ボタンやショートカットから呼ぶ)
void request_effect_browser();

// eへ追加するポップアップを描画する。毎フレーム、同じIDスコープから呼ぶこと
void draw_effect_browser(Entity& e);

} // namespace mu
