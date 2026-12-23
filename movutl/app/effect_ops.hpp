// Entityに付いたエフェクトの追加・並べ替え・複製・削除・初期化。変更後は描画キャッシュを無効化する
#pragma once
#include <vector>

#include <movutl/asset/entity.hpp>
#include <movutl/plugin/filter.hpp>

namespace mu {

void add_effect(Entity& e, FilterPluginTable& plugin);

// 現在のfilters_の添字を新しい順に並べたもの(省けば削除、2回書けば複製)でfilters_を作り直す
void reorder_effects(Entity& e, const std::vector<int>& order);

std::vector<int> effect_order_moved(int count, int from, int to);
std::vector<int> effect_order_duplicated(int count, int index);
std::vector<int> effect_order_removed(int count, int index);

void reset_effect(Entity& e, int index);                   // 全パラメータを初期値にし、中間点も消す
void reset_effect_param(FilterParam& f, const char* name); // 1つのパラメータを初期値にする

} // namespace mu
