#include <doctest/doctest.h>
#include <movutl/app/app_impl.hpp>
#include <movutl/asset/composition.hpp>
#include <movutl/asset/image.hpp>
#include <movutl/asset/shape.hpp>

using namespace mu;

namespace {
Ref<Composition> make_test_comp(int w, int h) { return cutil::make_ref<Composition>("test", w, h, 30); }

Ref<Image> make_target(int w, int h) {
  auto target = cutil::make_ref<Image>();
  target->resize(w, h);
  target->has_alpha = false;
  target->fill_rgba(Vec4b(0, 0, 0, 255));
  return target;
}
} // namespace

TEST_CASE("ShapeEntt::render 四角形を指定位置・指定色で描画する") {
  auto comp   = make_test_comp(100, 80);
  auto target = make_target(100, 80);
  auto shp    = ShapeEntt::Create("rect", ShapeType_Rect);
  shp->pos_   = Vec3(-25, -20, 0); // 中心原点: 左上(10,10)・30x20の矩形の中心
  shp->size_  = Vec2(30, 20);
  shp->color_ = Vec4b(255, 0, 0, 255);
  CHECK(shp->render(comp.get(), target.get(), 0));

  CHECK(target->rgba(20, 20) == Vec4b(255, 0, 0, 255)); // 矩形の内側
  CHECK(target->rgba(5, 5) == Vec4b(0, 0, 0, 255));     // 矩形の外側は背景のまま
}

TEST_CASE("ShapeEntt::render 枠線を指定色・太さで描画する") {
  auto comp          = make_test_comp(100, 80);
  auto target        = make_target(100, 80);
  auto shp           = ShapeEntt::Create("rect", ShapeType_Rect);
  shp->pos_          = Vec3(-25, -20, 0);
  shp->size_         = Vec2(30, 20);
  shp->color_        = Vec4b(255, 0, 0, 255);
  shp->border_color_ = Vec4b(0, 255, 0, 255);
  shp->border_width_ = 3;
  CHECK(shp->render(comp.get(), target.get(), 0));

  CHECK(target->rgba(25, 20) == Vec4b(255, 0, 0, 255)); // 内側は塗り色のまま
  CHECK(target->rgba(10, 20) == Vec4b(0, 255, 0, 255)); // 左端の枠線
  CHECK(target->rgba(1, 1) == Vec4b(0, 0, 0, 255));     // 枠線の外は背景のまま
}

TEST_CASE("ShapeEntt::render 円は矩形の隅を塗らない") {
  auto comp   = make_test_comp(60, 60);
  auto target = make_target(60, 60);
  auto shp    = ShapeEntt::Create("circ", ShapeType_Circle);
  shp->pos_   = Vec3(-5, -5, 0); // 左上(0,0)・50x50の円の中心
  shp->size_  = Vec2(50, 50);
  shp->color_ = Vec4b(0, 255, 0, 255);
  CHECK(shp->render(comp.get(), target.get(), 0));

  CHECK(target->rgba(25, 25) == Vec4b(0, 255, 0, 255)); // 円の中心
  CHECK(target->rgba(1, 1) == Vec4b(0, 0, 0, 255));     // バウンディングボックスの隅は円の外
}

TEST_CASE("ShapeEntt::render カスタムパスは点群のbboxに合わせて配置される") {
  auto comp        = make_test_comp(100, 100);
  auto target      = make_target(100, 100);
  auto shp         = ShapeEntt::Create("custom", ShapeType_Custom);
  shp->pos_        = Vec3(-50, -50, 0);         // パス座標の原点をコンポ左上に置く
  shp->custom_path = "10,10;40,10;40,40;10,40"; // 30x30の正方形
  shp->color_      = Vec4b(0, 0, 255, 255);
  CHECK(shp->render(comp.get(), target.get(), 0));

  CHECK(target->rgba(25, 25) == Vec4b(0, 0, 255, 255)); // パス内部
  CHECK(target->rgba(1, 1) == Vec4b(0, 0, 0, 255));     // パス外
}

TEST_CASE("ShapeEntt: getSaveProps/fromSavePropsの往復でEntity::CreateEntityがEntityType_Polygonを復元できる(#34)") {
  auto shp     = ShapeEntt::Create("rect", ShapeType_Rect);
  shp->pos_    = Vec3(5, 6, 0);
  shp->size_   = Vec2(30, 20);
  shp->color_  = Vec4b(10, 20, 30, 255);
  shp->fstart_ = 3;
  shp->fend_   = 33;

  auto saved    = shp->getSaveProps();
  auto restored = Entity::fromSaveProps(saved);
  REQUIRE(restored != nullptr); // CreateEntity()にEntityType_Polygon caseが無いとnullptrになる(#34の再現条件)
  CHECK(restored->getType() == EntityType_Polygon);

  auto* restored_shape = static_cast<ShapeEntt*>(restored.get());
  CHECK(restored_shape->pos_ == shp->pos_);
  CHECK(restored_shape->size_[0] == doctest::Approx(shp->size_[0]));
  CHECK(restored_shape->color_ == shp->color_);
  CHECK(restored->fstart_ == 3);
  CHECK(restored->fend_ == 33);
}

TEST_CASE("ShapeEntt::render フィルタは描画を繰り返しても累積しない") {
  if(detail::AppMain::Get()->filters.empty()) detail::register_default_filters();
  detail::activate_all_plugins();
  FilterPluginTable* invert = nullptr;
  for(auto& f : detail::AppMain::Get()->filters)
    if(std::string(f.name.c_str()) == "反転") invert = &f;
  REQUIRE(invert != nullptr);
  auto comp   = make_test_comp(100, 80);
  auto first  = make_target(100, 80);
  auto second = make_target(100, 80);
  auto shp    = ShapeEntt::Create("rect", ShapeType_Rect);
  shp->size_  = Vec2(30, 20);
  shp->color_ = Vec4b(255, 0, 0, 255);
  FilterParam fp;
  fp.plg_ = invert; // 2回かかると元の色に戻る
  fp.props.add_props(invert->defaults);
  shp->filters_.push_back(fp);
  CHECK(shp->render(comp.get(), first.get(), 0));
  CHECK(shp->render(comp.get(), second.get(), 0));

  CHECK(first->rgba(50, 40) != Vec4b(255, 0, 0, 255));
  CHECK(second->rgba(50, 40) == first->rgba(50, 40));
}

TEST_CASE("ShapeEntt: アンチエイリアスされた縁の色が黒ずまない") {
  auto comp   = make_test_comp(64, 64);
  auto shp    = ShapeEntt::Create("c", ShapeType_Circle);
  shp->size_  = Vec2(31, 31);
  shp->color_ = Vec4b(255, 255, 255, 255);
  auto out    = cutil::make_ref<Image>(64, 64);
  out->fill_rgba(Vec4b(255, 255, 255, 255));
  CHECK(shp->render(comp.get(), out.get(), 0));
  int dark = 0;
  for(size_t i = 0; i < out->size(); i++)
    if((*out)[i][0] < 253) dark++;
  CHECK(dark == 0);
}

TEST_CASE("ShapeEntt: custom_pathは'|'で複数の輪郭を持てて重なりは抜ける") {
  auto comp        = make_test_comp(100, 100);
  auto out         = make_target(100, 100);
  auto shp         = ShapeEntt::Create("donut", ShapeType_Custom);
  shp->custom_path = "-30,-30;30,-30;30,30;-30,30|-10,-10;10,-10;10,10;-10,10";
  shp->color_      = Vec4b(255, 0, 0, 255);
  CHECK(shp->render(comp.get(), out.get(), 0));
  CHECK(out->rgba(50 + 20, 50) == Vec4b(255, 0, 0, 255)); // 外側の輪
  CHECK(out->rgba(50, 50) != Vec4b(255, 0, 0, 255));      // 中央の穴
}
