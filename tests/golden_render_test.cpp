// 素材/フォント/OpenCVの描画に依存させない。基準画像は意図した仕様変更時のみ build/ で MOVUTL_UPDATE_GOLDEN=1 ./mutest -sf="*golden_render*" で更新
#include <cstdlib>
#include <doctest/doctest.h>
#include <filesystem>
#include <functional>
#include <movutl/asset/camera.hpp>
#include <movutl/asset/composition.hpp>
#include <movutl/asset/group.hpp>
#include <movutl/asset/image.hpp>
#include <movutl/asset/project.hpp>
#include <movutl/asset/scene_change.hpp>
#include <movutl/core/opencv_compat.hpp>
#include <movutl/render2d/renderer.hpp>
#include <string>
#include <vector>

using namespace mu;

namespace {

// 浮動小数の丸めはx86_64(FMA縮約なし)では再現するので完全一致。他のアーキテクチャのみ1LSBを許容する
#if defined(__x86_64__) || defined(_M_X64)
constexpr int kTolerance = 0;
#else
constexpr int kTolerance = 1;
#endif

constexpr int kW = 48, kH = 32;

// 位置で色もアルファも変わる模様。seedで別の模様になる。alphasはx方向の帯ごとのアルファ
Ref<Image> make_pattern(int w, int h, int seed, std::vector<int> alphas = {255}) {
  auto img = cutil::make_ref<Image>(w, h);
  for(int y = 0; y < h; y++)
    for(int x = 0; x < w; x++) {
      const int a = alphas[(size_t)x * alphas.size() / w];
      img->set_rgba(x, y, Vec4b((x * 255 / (w - 1) + seed * 37) % 256, (y * 255 / (h - 1) + seed * 91) % 256, ((x * 13 + y * 7) + seed * 53) % 256, a));
    }
  img->fstart_ = 0;
  img->fend_   = 100;
  return img;
}

Ref<Composition> make_comp(int32_t bg = 0, int w = kW, int h = kH) {
  Project::New();
  auto comp      = cutil::make_ref<Composition>("golden", w, h, 30);
  comp->bg_color = bg;
  return comp;
}

Ref<Image> render(const Ref<Composition>& comp, int frame = 0) {
  CPURenderer renderer;
  Ref<Image> out;
  REQUIRE(renderer.render_frame(comp.get(), frame, out));
  return out;
}

// 同じ大きさのタイルを cols 列に並べて1枚にし、基準PNGと全画素を比べる
void check_golden(const std::string& name, const std::vector<Ref<Image>>& tiles, int cols) {
  REQUIRE(!tiles.empty());
  const int tw = tiles[0]->width, th = tiles[0]->height;
  const int rows = ((int)tiles.size() + cols - 1) / cols;
  cv::Mat actual(rows * th, cols * tw, CV_8UC4, cv::Scalar(0, 0, 0, 0));
  for(int i = 0; i < (int)tiles.size(); i++) {
    cv::Mat m;
    tiles[i]->to_cv_img(&m);
    m.copyTo(actual(cv::Rect((i % cols) * tw, (i / cols) * th, tw, th)));
  }

  const std::string path = "../tests/data/golden/" + name + ".png";
  if(std::getenv("MOVUTL_UPDATE_GOLDEN")) {
    std::filesystem::create_directories("../tests/data/golden");
    REQUIRE(cv::imwrite(path, actual));
    MESSAGE("golden画像を更新: " << path);
    return;
  }
  const cv::Mat expected = cv::imread(path, cv::IMREAD_UNCHANGED);
  INFO(path);
  REQUIRE(!expected.empty());
  REQUIRE(expected.type() == actual.type());
  REQUIRE(expected.size() == actual.size());

  int bad = 0;
  std::string first;
  for(int y = 0; y < actual.rows; y++)
    for(int x = 0; x < actual.cols; x++) {
      const auto a = actual.at<cv::Vec4b>(y, x), e = expected.at<cv::Vec4b>(y, x);
      int diff = 0;
      for(int c = 0; c < 4; c++) diff = std::max(diff, std::abs(a[c] - e[c]));
      if(diff <= kTolerance) continue;
      if(bad++ == 0) {
        char buf[160];
        std::snprintf(buf, sizeof(buf), "tile %d (%d,%d): actual %d,%d,%d,%d expected %d,%d,%d,%d", (y / th) * cols + x / tw, x % tw, y % th, a[0], a[1], a[2], a[3], e[0], e[1], e[2], e[3]);
        first = buf;
      }
    }
  if(bad) cv::imwrite("golden_actual_" + name + ".png", actual); // build/へ出力して目視比較できるようにする
  INFO("最初の不一致: " << first);
  CHECK(bad == 0);
}

} // namespace

// ---------------------------------------------------------------- 合成モード

TEST_CASE("golden: 全合成モードの不透明ピクセルの合成式(手計算値)") {
  const Vec4b d(100, 150, 200, 255), s(200, 100, 50, 255);
  const struct {
    BlendType blend;
    Vec4b expected;
  } cases[] = {
    {Blend_Alpha, Vec4b(200, 100, 50, 255)},   {Blend_Add, Vec4b(255, 250, 250, 255)},     {Blend_Sub, Vec4b(0, 50, 150, 255)},      {Blend_Mul, Vec4b(78, 59, 39, 255)},        {Blend_Div, Vec4b(127, 255, 255, 255)},
    {Blend_Screen, Vec4b(222, 192, 211, 255)}, {Blend_Overlay, Vec4b(156, 128, 167, 255)}, {Blend_Darken, Vec4b(100, 100, 50, 255)}, {Blend_Lighten, Vec4b(200, 150, 200, 255)}, {Blend_HardLight, Vec4b(189, 117, 78, 255)},
  };
  static_assert(Blend_HardLight == 9, "合成モードを増やしたらこの表とgolden画像にも追加する");
  for(const auto& c : cases) {
    auto comp = make_comp();
    auto base = make_pattern(kW, kH, 0);
    auto top  = make_pattern(kW, kH, 0);
    base->fill_rgba(d);
    top->fill_rgba(s);
    top->blend_ = c.blend;
    comp->insert_entity(base, 0);
    comp->insert_entity(top, 1);
    auto out = render(comp);
    INFO("blend=" << (int)c.blend << " actual=" << (int)out->rgba(5, 5)[0] << "," << (int)out->rgba(5, 5)[1] << "," << (int)out->rgba(5, 5)[2]);
    CHECK(out->rgba(5, 5) == c.expected);
  }
}

TEST_CASE("golden: 全合成モード x 半透明/不透明度/半透明の下地") {
  // 列: 不透明な下地に不透明度1.0 / 0.6、半透明な下地(アルファの合成式)
  std::vector<Ref<Image>> tiles;
  for(int mode = 0; mode <= Blend_HardLight; mode++) {
    for(int col = 0; col < 3; col++) {
      auto comp   = make_comp();
      auto base   = make_pattern(kW, kH, 1, col == 2 ? std::vector<int>{0, 90, 200, 255} : std::vector<int>{255});
      auto top    = make_pattern(kW, kH, 2, {255, 192, 128, 64, 1, 0});
      top->blend_ = (BlendType)mode;
      top->alpha_ = col == 1 ? 0.6f : 1.0f;
      comp->insert_entity(base, 0);
      comp->insert_entity(top, 1);
      tiles.push_back(render(comp));
    }
  }
  check_golden("blend_modes", tiles, 3);
}

TEST_CASE("golden: 拡大/回転/X・Y軸回転でも合成モードが効く") {
  std::vector<Ref<Image>> tiles;
  for(int mode = 0; mode <= Blend_HardLight; mode++) {
    for(int col = 0; col < 2; col++) {
      auto comp = make_comp();
      auto base = make_pattern(kW, kH, 3);
      auto top  = make_pattern(20, 14, 4, {255, 120});
      // 標本位置が画素境界ちょうどに乗らないよう端数を付ける
      top->pos_      = Vec3(3.3f, -2.7f, 0);
      top->scale_    = 135.0f;
      top->rotation_ = 27.0f;
      top->rot_y_    = col == 1 ? 35.0f : 0.0f; // col1は射影変換(drawquad)の経路
      top->blend_    = (BlendType)mode;
      top->alpha_    = 0.8f;
      comp->insert_entity(base, 0);
      comp->insert_entity(top, 1);
      tiles.push_back(render(comp));
    }
  }
  check_golden("blend_transform", tiles, 2);
}

TEST_CASE("golden: 背景色、非表示レイヤー、非アクティブ、表示範囲、基点と縦横比") {
  auto comp         = make_comp((int32_t)0xC0302010);
  auto a            = make_pattern(18, 12, 5);
  a->pos_           = Vec3(-10, -6, 0);
  a->anchor_        = Vec3(4, 2, 0);
  a->aspect_        = 0.4f;
  a->rotation_      = 13.0f;
  auto b            = make_pattern(18, 12, 6, {200});
  b->pos_           = Vec3(8.25f, 5.25f, 0);
  b->aspect_        = -0.3f;
  b->scale_         = 120.0f;
  auto hidden       = make_pattern(kW, kH, 7); // レイヤー非表示
  auto inactive     = make_pattern(kW, kH, 8);
  auto later        = make_pattern(10, 10, 9);
  inactive->active_ = false;
  later->fstart_    = 5;
  later->fend_      = 6;
  comp->insert_entity(a, 0);
  comp->insert_entity(b, 1);
  comp->insert_entity(hidden, 2);
  comp->insert_entity(inactive, 3);
  comp->insert_entity(later, 4);
  comp->layers[2].active = false;

  std::vector<Ref<Image>> tiles;
  for(int f : {4, 5, 6, 7}) tiles.push_back(render(comp, f));
  CHECK(tiles[0]->rgba(0, kH - 1) == Vec4b(0x10, 0x20, 0x30, 0xC0)); // bg_colorは下位バイトから順に並ぶ
  check_golden("basic_layout", tiles, 4);
}

// ---------------------------------------------------------------- グループ制御 / カメラ制御

namespace {
Ref<GroupEntt> add_group(const Ref<Composition>& comp, int layer, Vec3 pos, float scale, float rot, float alpha, int targets) {
  auto g            = GroupEntt::Create("group");
  g->pos_           = pos;
  g->scale_         = scale;
  g->rotation_      = rot;
  g->alpha_         = alpha;
  g->target_layers_ = targets;
  g->fstart_        = 0;
  g->fend_          = 100;
  comp->insert_entity(g, layer);
  return g;
}

Ref<Camera3D> add_camera(const Ref<Composition>& comp, int layer, Vec3 pos, float rot, int targets) {
  auto c            = Camera3D::Create("camera");
  c->pos_           = pos;
  c->rotation_      = rot;
  c->target_layers_ = targets;
  c->fstart_        = 0;
  c->fend_          = 100;
  comp->insert_entity(c, layer);
  return c;
}

Ref<Image> add_child(const Ref<Composition>& comp, int layer, int seed, Vec3 pos, bool camera = false) {
  auto img          = make_pattern(10, 8, seed);
  img->pos_         = pos;
  img->camera_ctrl_ = camera;
  comp->insert_entity(img, layer);
  return img;
}
} // namespace

TEST_CASE("golden: グループ制御(入れ子/対象レイヤー数/拡大/回転/不透明度/表示期間)") {
  auto comp = make_comp((int32_t)0xFF203040);
  add_child(comp, 0, 1, Vec3(-17.25f, -10.25f, 0)); // グループより上: 効かない
  auto outer = add_group(comp, 1, Vec3(3.3f, 1.7f, 0), 120.f, 20.f, 0.8f, 0);
  add_group(comp, 2, Vec3(-2.2f, 3.1f, 0), 80.f, -45.f, 0.7f, 2); // layer3,4だけ
  add_child(comp, 3, 2, Vec3(-12.4f, 0.3f, 0));
  auto c4       = add_child(comp, 4, 3, Vec3(11.3f, -6.2f, 0));
  c4->rotation_ = 15.f;
  c4->scale_    = 130.f;
  c4->alpha_    = 0.9f;
  add_child(comp, 5, 4, Vec3(6.6f, 8.4f, 0)); // 外側のグループだけ
  outer->fend_ = 10;                          // 11フレーム以降は外側が切れる
  check_golden("group_control", {render(comp, 0), render(comp, 11)}, 2);
}

TEST_CASE("golden: カメラ制御(ON/OFF、対象レイヤー数、近いカメラ優先、グループとの合成順)") {
  auto comp = make_comp((int32_t)0xFF403020);
  add_child(comp, 0, 1, Vec3(-17.25f, -10.25f, 0), true); // カメラより上: 効かない
  auto cam1 = add_camera(comp, 1, Vec3(4.3f, -3.1f, -768.f), 15.f, 0);
  add_child(comp, 2, 2, Vec3(-9.4f, 2.3f, 0), true);
  add_child(comp, 3, 3, Vec3(12.3f, -8.2f, 0), false);            // カメラ制御OFF
  add_camera(comp, 4, Vec3(-5.2f, 2.4f, -1500.f), -30.f, 1);      // layer5だけに効く近いカメラ
  add_group(comp, 5, Vec3(7.1f, 3.3f, 0), 150.f, 10.f, 0.75f, 1); // layer6だけに効くグループ
  add_child(comp, 6, 4, Vec3(-2.6f, 4.4f, 0), true);              // cam1(cam2は範囲外)の内側にグループ
  add_child(comp, 7, 5, Vec3(9.7f, 9.1f, 0), true);               // cam1
  add_child(comp, 5, 6, Vec3(1.3f, -9.6f, 0), true);              // layer5: cam2
  cam1->fend_ = 10;
  check_golden("camera_control", {render(comp, 0), render(comp, 11)}, 2);
}

// ---------------------------------------------------------------- クリッピング

TEST_CASE("golden: 上のオブジェクトでクリッピング(半透明mask/連鎖/空きレイヤー/mask非表示)") {
  auto comp        = make_comp();
  auto base        = make_pattern(30, 22, 1, {0, 70, 160, 255});
  base->pos_       = Vec3(-5, -2, 0);
  auto c1          = make_pattern(30, 22, 2, {255, 130});
  c1->pos_         = Vec3(4, 3, 0);
  auto c2          = make_pattern(40, 14, 3, {220});
  c2->pos_         = Vec3(1, 1, 0);
  auto c3          = make_pattern(16, 10, 4); // 1つ上のレイヤーが空: 通常描画
  c3->pos_         = Vec3(14, -9, 0);
  c1->clipping_up_ = c2->clipping_up_ = c3->clipping_up_ = true;
  c1->alpha_                                             = 0.85f;
  comp->insert_entity(base, 0);
  comp->insert_entity(c1, 1);
  comp->insert_entity(c2, 2); // 直上(c1)単体のアルファで切り抜く
  comp->insert_entity(c3, 4);
  base->fend_ = 10; // 11フレーム以降はc1の上に可視オブジェクトが無い

  auto opaque_comp      = make_comp((int32_t)0xFF335577); // 不透明な背景への合成
  auto mask             = make_pattern(30, 22, 5, {60, 200});
  auto clipped          = make_pattern(kW, kH, 6, {255, 100});
  clipped->clipping_up_ = true;
  opaque_comp->insert_entity(mask, 0);
  opaque_comp->insert_entity(clipped, 1);

  check_golden("clipping", {render(comp, 0), render(comp, 11), render(opaque_comp, 0)}, 3);
}

// ---------------------------------------------------------------- シーンチェンジ

TEST_CASE("golden: シーンチェンジ(全種類 x 反転 x ぼかし x 進行度、直前オブジェクト有無)") {
  constexpr int W = 24, H = 16;
  std::vector<Ref<Image>> tiles;
  for(int type = 0; type < SceneChangeType_Count; type++)
    for(int invert = 0; invert < 2; invert++)
      for(float blur : {0.0f, 0.35f}) {
        auto comp   = make_comp((int32_t)0x80604020, W, H); // 半透明の背景
        auto sc     = SceneChangeEntt::Create("sc");
        sc->type_   = type;
        sc->invert_ = invert != 0;
        sc->blur_   = blur;
        sc->fstart_ = 10;
        sc->fend_   = 20;
        auto a      = make_pattern(W, H, 1, {255, 150});
        a->fstart_  = 0;
        a->fend_    = 9;
        auto b      = make_pattern(W - 6, H, 2, {90, 255, 200});
        b->fstart_  = 10;
        b->fend_    = 40;
        comp->insert_entity(sc, 1);
        comp->insert_entity(a, 2);
        comp->insert_entity(b, 2);
        for(int f : {10, 13, 15, 17, 20, 21}) tiles.push_back(render(comp, f)); // 21は区間外
      }
  check_golden("scene_change", tiles, 6);
}

TEST_CASE("golden: シーンチェンジ(直前オブジェクト無し=フェードイン、直下以外には効かない、直近のAを使う)") {
  auto comp       = make_comp((int32_t)0xFF102030);
  auto sc         = SceneChangeEntt::Create("sc");
  sc->fstart_     = 10;
  sc->fend_       = 20;
  auto old_a      = make_pattern(kW, kH, 1);
  old_a->fend_    = 3;
  auto near_a     = make_pattern(20, kH, 2);
  near_a->pos_    = Vec3(-12, 0, 0);
  near_a->fstart_ = 4;
  near_a->fend_   = 9;
  auto b          = make_pattern(20, 20, 3, {180});
  b->pos_         = Vec3(6, 0, 0);
  b->fstart_      = 10;
  auto other      = make_pattern(12, 8, 4); // 2つ下のレイヤー: 影響を受けない
  other->pos_     = Vec3(15, 10, 0);
  comp->insert_entity(sc, 0);
  comp->insert_entity(old_a, 1);
  comp->insert_entity(near_a, 1);
  comp->insert_entity(b, 1);
  comp->insert_entity(other, 2);
  std::vector<Ref<Image>> tiles{render(comp, 14)};

  comp->layers[1].entts = {b}; // Aが無い
  tiles.push_back(render(comp, 14));
  check_golden("scene_change_a", tiles, 2);
}
