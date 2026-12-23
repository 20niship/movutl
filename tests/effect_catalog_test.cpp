#include <cstdio>
#include <deque>
#include <doctest/doctest.h>
#include <movutl/app/effect_catalog.hpp>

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

TEST_CASE("エフェクトは宣言された分類ごとにまとまり、分類なしは最後になる") {
  std::deque<FilterPluginTable> filters{make_plugin(1, "Alpha", ""), make_plugin(2, "Beta", "b"), make_plugin(3, "Gamma", "a"), make_plugin(4, "Sound", "a", FilterAudioOnly)};
  const auto groups = group_effects(filters, false, "");
  REQUIRE(groups.size() == 3);
  CHECK(groups[0].category == "a");
  CHECK(groups[0].items.size() == 1);
  CHECK(groups[2].category == "");
  CHECK(group_effects(filters, true, "").size() == 1);
  CHECK(effect_matches(filters[1], "beT b"));
  CHECK_FALSE(effect_matches(filters[1], "beta zzz"));
}

TEST_CASE("お気に入りと最近使ったエフェクトは保存される") {
  const char* path = "effect_history_test.txt";
  std::remove(path);
  {
    EffectHistory h(path);
    h.toggle_favorite(5);
    for(uint64_t i = 0; i < 12; i++) h.add_recent(i);
    h.add_recent(7);
  }
  EffectHistory h(path);
  CHECK(h.is_favorite(5));
  CHECK(h.recent().size() == EffectHistory::kMaxRecent);
  CHECK(h.recent().front() == 7);
  std::remove(path);
}
