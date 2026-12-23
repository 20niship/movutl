#include <doctest/doctest.h>
#include <movutl/app/effect_ops.hpp>
#include <movutl/asset/shape.hpp>

using namespace mu;

namespace {
FilterPluginTable make_plugin(uint64_t guid, const char* name, const char* category, FilterInfoType flag = FilterDefault) {
  FilterPluginTable t{};
  t.guid     = guid;
  t.flag     = flag;
  t.name     = cutil::Str(name);
  t.info     = cutil::Str("");
  t.category = category;
  return t;
}
} // namespace

TEST_CASE("エフェクトの並べ替え・複製・削除・初期化") {
  auto a = make_plugin(1, "a", ""), b = make_plugin(2, "b", "");
  a.defaults.set<float>("x", 1.0f);
  auto e = ShapeEntt::Create("s", ShapeType_Rect);
  add_effect(*e, a);
  add_effect(*e, b);
  reorder_effects(*e, effect_order_moved(2, 1, 0));
  CHECK(e->filters_[0].plg_ == &b);
  reorder_effects(*e, effect_order_duplicated(2, 1));
  REQUIRE(e->filters_.size() == 3);
  CHECK(e->filters_[2].plg_ == &a);
  e->filters_[2].props.set_value<float>(0, 0, 9.0f);
  CHECK(e->filters_[1].props.get<float>(0, 0) == 1.0f); // 複製は独立
  reset_effect_param(e->filters_[2], "x");
  CHECK(e->filters_[2].props.get<float>(0, 0) == 1.0f);
  reorder_effects(*e, effect_order_removed(3, 0));
  CHECK(e->filters_.size() == 2);
}
