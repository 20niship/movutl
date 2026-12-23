#include <doctest/doctest.h>
#include <movutl/gui/prop_widgets.hpp>

using namespace mu;

TEST_CASE("Comboの選択肢を分割する") {
  CHECK(split_choices("A|B|C").size() == 3);
  CHECK(split_choices("").empty());
}
