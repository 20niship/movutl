// 基準画像は意図した仕様変更時のみ build/ で MOVUTL_UPDATE_GOLDEN=1 ./mutest -tc="色調補正: 基準画像" で更新
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <doctest/doctest.h>
#include <filesystem>
#include <fstream>
#include <movutl/app/app_impl.hpp>
#include <movutl/app/paint_commands.hpp>
#include <movutl/core/command.hpp>
#include <movutl/core/opencv_compat.hpp>
#include <movutl/gui/paint/editor_state.hpp>
#include <movutl/paint/paint_image.hpp>
#include <movutl/paint/tools/crop_tool.hpp>
#include <nlohmann/json.hpp>

using namespace mu;

namespace {
const Vec4b kRed{255, 0, 0, 255}, kBlue{0, 0, 255, 255}, kWhite{255, 255, 255, 255};
const std::filesystem::path kDir = std::filesystem::temp_directory_path() / "movutl_paint_image_test";

std::string tmp(const char* name) {
  std::filesystem::create_directories(kDir);
  return (kDir / name).string();
}
void clear_history() {
  while(undo_command()) {
  }
}
void box(PaintDocument& d, LayerId l, int x0, int y0, int x1, int y1, const Vec4b& c) {
  for(int y = y0; y < y1; y++)
    for(int x = x0; x < x1; x++) d.find(l)->img.at(x, y) = c;
  d.mark_changed();
}
PixelBuffer8 shot(const PaintDocument& d) {
  PixelBuffer8 b;
  d.composite(b);
  return b;
}
bool same(const PixelBuffer8& a, const PixelBuffer8& b) { return a.width() == b.width() && a.height() == b.height() && std::memcmp(a.data(), b.data(), a.size_in_bytes()) == 0; }
LayerId add_adjust(PaintDocument& d, const Adjustment& a, LayerId parent = kRootLayer) {
  const int index = (int)d.find(parent)->children.size();
  REQUIRE(d.insert_adjustment(parent, index, "補正", a));
  return d.find(parent)->children[index].id;
}
void set(PaintDocument& d, LayerId l, const std::function<void(LayerProps&)>& f) {
  LayerProps p = *d.find(l);
  f(p);
  REQUIRE(d.set_layer_props(l, p));
}
Adjustment invert() { return Adjustment::make(AdjustType::Invert); }
} // namespace

TEST_CASE("色調補正: 初期値は色を変えず、各補正は期待した向きに変える") {
  const Vec4b c{40, 120, 220, 200};
  for(const AdjustType t : {AdjustType::BrightnessContrast, AdjustType::Levels, AdjustType::Curves, AdjustType::HueSaturation, AdjustType::ColorBalance}) {
    const Adjustment a = Adjustment::make(t);
    for(int i = 0; i < 256; i += 5) {
      const Vec4b in{(unsigned char)i, (unsigned char)(255 - i), (unsigned char)((i * 7) % 256), 200};
      const Vec4b out = adjust_color(a, in);
      for(int k = 0; k < 4; k++) CHECK_MESSAGE(std::abs(out[k] - in[k]) <= 1, adjust_name(t), " ", i, " ", k);
    }
  }
  CHECK(adjust_color(invert(), c) == Vec4b{215, 135, 35, 200});

  auto a = Adjustment::make(AdjustType::BrightnessContrast);
  a.v[0] = 50;
  CHECK(adjust_color(a, c) == Vec4b{90, 170, 255, 200});

  a      = Adjustment::make(AdjustType::Levels);
  a.v[0] = 40;  // 入力シャドウ
  a.v[2] = 220; // 入力ハイライト
  CHECK(adjust_color(a, c)[0] == 0);
  CHECK(adjust_color(a, c)[2] == 255);
  a          = Adjustment::make(AdjustType::Levels);
  a.v[5 + 4] = 0; // レッドの出力ハイライトだけ
  CHECK(adjust_color(a, c) == Vec4b{0, 120, 220, 200});
  a      = Adjustment::make(AdjustType::Levels);
  a.v[2] = a.v[0] = 100; // 黒と白が同じでも壊れない
  CHECK(adjust_color(a, c)[2] == 255);

  a      = Adjustment::make(AdjustType::Curves);
  a.v[1] = 0.8f; // 全体を持ち上げる
  a.v[3] = 1.0f;
  CHECK(adjust_color(a, c)[1] > 150);
  CHECK(adjust_color(a, Vec4b{0, 255, 0, 255}) == Vec4b{0, 255, 0, 255}); // 端点は動かない

  a      = Adjustment::make(AdjustType::HueSaturation);
  a.v[0] = 120;
  CHECK(adjust_color(a, kRed) == Vec4b{0, 255, 0, 255});
  a.v[0] = -120;
  CHECK(adjust_color(a, kRed) == kBlue);
  a.v[0] = 0;
  a.v[1] = -100;
  CHECK(adjust_color(a, kRed) == Vec4b{128, 128, 128, 255});
  a.v[1] = 0;
  a.v[2] = 100;
  CHECK(adjust_color(a, kRed) == kWhite);

  a      = Adjustment::make(AdjustType::ColorBalance);
  a.v[3] = 100; // 中間調を赤へ
  a.v[9] = 0;
  CHECK(adjust_color(a, Vec4b{128, 128, 128, 255})[0] > 160);
  CHECK(adjust_color(a, Vec4b{128, 128, 128, 255})[1] == 128);

  a = Adjustment::make(AdjustType::Threshold);
  CHECK(adjust_color(a, Vec4b{127, 127, 127, 255}) == Vec4b{0, 0, 0, 255});
  CHECK(adjust_color(a, Vec4b{128, 128, 128, 255}) == kWhite);

  a      = Adjustment::make(AdjustType::GradientMap);
  a.v[0] = 255; // 暗部を赤、明部は白
  CHECK(adjust_color(a, Vec4b{0, 0, 0, 255}) == kRed);
  CHECK(adjust_color(a, kWhite) == kWhite);
  a.v[6] = 1;
  CHECK(adjust_color(a, kWhite) == kRed);
}

TEST_CASE("色調補正: 基準画像") {
  constexpr int W = 64, H = 32;
  std::vector<Adjustment> list(1); // 先頭は補正なし(明るさ0)
  const auto make = [&](AdjustType t, std::initializer_list<std::pair<int, float>> values) {
    Adjustment a = Adjustment::make(t);
    for(const auto& [i, v] : values) a.v[i] = v;
    list.push_back(a);
  };
  make(AdjustType::BrightnessContrast, {{0, 20}, {1, 40}});
  make(AdjustType::Levels, {{0, 30}, {1, 1.6f}, {2, 230}, {15 + 3, 40}});
  make(AdjustType::Curves, {{0, 0.35f}, {1, 0.1f}, {2, 0.65f}, {3, 0.9f}, {4 + 1, 0.6f}});
  make(AdjustType::HueSaturation, {{0, 60}, {1, 30}, {2, -20}});
  make(AdjustType::ColorBalance, {{0, 60}, {5, -50}, {6, -40}});
  make(AdjustType::Invert, {});
  make(AdjustType::Threshold, {{0, 110}});
  make(AdjustType::GradientMap, {{0, 20}, {2, 90}, {3, 255}, {4, 220}, {5, 120}});
  cv::Mat actual((int)list.size() * H, W, CV_8UC4);
  for(size_t i = 0; i < list.size(); i++) {
    PaintDocument d(W, H);
    const LayerId l = d.add_layer("l");
    for(int y = 0; y < H; y++)
      for(int x = 0; x < W; x++) d.find(l)->img.at(x, y) = Vec4b{(unsigned char)(x * 4), (unsigned char)(y * 8), (unsigned char)((x * 11 + y * 5) % 256), 255};
    add_adjust(d, list[i]);
    const PixelBuffer8 out = shot(d);
    for(int y = 0; y < H; y++) std::memcpy(actual.ptr((int)i * H + y), &out(0, y), W * 4);
  }
  const std::string path = "../tests/data/golden/paint_adjust.png"; // 画素はRGBA順のまま保存する
  if(std::getenv("MOVUTL_UPDATE_GOLDEN")) {
    REQUIRE(cv::imwrite(path, actual));
    return;
  }
  const cv::Mat expected = cv::imread(path, cv::IMREAD_UNCHANGED);
  REQUIRE(expected.size() == actual.size());
  REQUIRE(expected.type() == actual.type());
  double diff = cv::norm(actual, expected, cv::NORM_INF);
  CHECK(diff <= 1); // powを使う補正はアーキテクチャで丸めが変わりうる
}

TEST_CASE("色調補正レイヤー: 合成の範囲、クリッピング、マスク、不透明度、フォルダー") {
  PaintDocument d(100, 100);
  const LayerId bottom = d.add_layer("下");
  box(d, bottom, 0, 0, 50, 100, kRed);
  const LayerId adj = add_adjust(d, invert());
  const LayerId top = d.add_layer("上");
  box(d, top, 0, 0, 100, 10, kBlue);

  CHECK(d.pick(10, 50) == Vec4b{0, 255, 255, 255}); // 下は補正される
  CHECK(d.pick(10, 5) == kBlue);                    // 上は補正されない
  CHECK(d.pick(80, 50)[3] == 0);                    // 透明は透明のまま
  CHECK(shot(d)(10, 50) == d.pick(10, 50));

  // 表示用の下地(白)には補正をかけない
  PixelBuffer8 view;
  d.composite_dirty(view, kWhite);
  CHECK(view(80, 50) == kWhite);
  CHECK(view(10, 50) == Vec4b{0, 255, 255, 255});

  set(d, adj, [](LayerProps& p) { p.opacity = 0.5f; });
  CHECK(std::abs(d.pick(10, 50)[0] - 128) <= 1);
  set(d, adj, [](LayerProps& p) {
    p.opacity = 1;
    p.blend   = Blend_Mul; // 赤 x シアン = 黒
  });
  CHECK(d.pick(10, 50) == Vec4b{0, 0, 0, 255});
  set(d, adj, [](LayerProps& p) {
    p.blend   = Blend_Alpha;
    p.visible = false;
  });
  CHECK(d.pick(10, 50) == kRed);
  set(d, adj, [](LayerProps& p) { p.visible = true; });

  // マスク: 隠した所は補正しない
  for(int y = 50; y < 100; y++)
    for(int x = 0; x < 100; x++) d.find(adj)->mask->at(x, y)[3] = 255;
  d.mark_changed();
  CHECK(d.pick(10, 80) == kRed);
  CHECK(d.pick(10, 20) == Vec4b{0, 255, 255, 255});

  // クリッピング: すぐ下のレイヤーだけにかかる
  const LayerId middle = d.add_layer("中");
  box(d, middle, 20, 0, 40, 100, kBlue);
  REQUIRE(d.move_layer(middle, kRootLayer, 1)); // 下、中、補正、上
  set(d, adj, [](LayerProps& p) { p.clipping = true; });
  CHECK(d.pick(30, 20) == Vec4b{255, 255, 0, 255}); // 中だけ反転
  CHECK(d.pick(10, 20) == kRed);
  set(d, middle, [](LayerProps& p) { p.visible = false; }); // 下地が非表示なら補正も出ない
  CHECK(d.pick(30, 20) == kRed);
  set(d, middle, [](LayerProps& p) { p.visible = true; });

  // 補正を下地にしたクリッピングは普通に重ねる
  set(d, adj, [](LayerProps& p) { p.clipping = false; });
  set(d, top, [](LayerProps& p) { p.clipping = true; });
  CHECK(d.pick(80, 5) == kBlue);

  // フォルダーの中の補正はフォルダーの中だけ
  REQUIRE(d.insert_layer(kRootLayer, 0, "F", LayerKind::Folder));
  const LayerId folder = d.root.children[0].id;
  REQUIRE(d.move_layer(adj, folder, 0));
  CHECK(d.pick(30, 20) == kBlue);
}

TEST_CASE("色調補正レイヤー: 追加と変更のundo、保存と読込、下のレイヤーへの結合") {
  clear_history();
  auto& s = paint_editor();
  REQUIRE(s.new_document(80, 60));
  PaintDocument& d   = *s.doc();
  const LayerId base = s.active_layer();
  box(d, base, 0, 0, 80, 60, kRed);
  push_paint_edit(d.set_selection(Selection::rect(80, 60, 0, 0, 40, 60)));
  const PixelBuffer8 before = shot(d);

  REQUIRE(s.add_adjustment(AdjustType::Invert));
  const LayerId adj = s.active_layer();
  CHECK(d.find(adj)->kind == LayerKind::Adjustment);
  CHECK(s.editing_mask()); // 描画はマスクが対象
  CHECK(d.pick(10, 10) == Vec4b{0, 255, 255, 255});
  CHECK(d.pick(60, 10) == kRed); // 選択範囲の外はマスクで隠れる
  REQUIRE(undo_command());       // 追加は1回で戻る
  CHECK(d.find(adj) == nullptr);
  CHECK(same(shot(d), before));
  REQUIRE(redo_command());
  CHECK(d.pick(10, 10) == Vec4b{0, 255, 255, 255});
  CHECK(d.pick(60, 10) == kRed);

  REQUIRE(s.add_adjustment(AdjustType::Levels));
  const LayerId lv = s.active_layer();
  LayerProps p     = *d.find(lv);
  p.adjust.v[4]    = 100; // 出力ハイライト
  REQUIRE(s.set_layer_props(lv, p));
  const PixelBuffer8 adjusted = shot(d);
  REQUIRE(undo_command());
  CHECK(d.find(lv)->adjust == Adjustment::make(AdjustType::Levels));
  REQUIRE(redo_command());
  CHECK(same(shot(d), adjusted));

  const std::string path = tmp("adjust.mup");
  REQUIRE(d.save(path));
  auto r = PaintDocument::load(path);
  REQUIRE(r);
  REQUIRE(r->find(lv));
  CHECK(r->find(lv)->kind == LayerKind::Adjustment);
  CHECK(r->find(lv)->adjust == d.find(lv)->adjust);
  CHECK(r->find(adj)->mask.has_value());
  CHECK(same(shot(*r), adjusted));

  // クリッピングしていない補正は下の全レイヤーにかかるので、1枚へは結合しない
  s.set_active_layer(adj);
  CHECK_FALSE(d.can_merge_down(adj));
  CHECK_FALSE(s.merge_down());
  // クリッピングした補正は見た目を保ったまま下に焼き込む
  set(d, adj, [](LayerProps& q) { q.clipping = true; });
  CHECK(same(shot(d), adjusted));
  REQUIRE(s.merge_down());
  CHECK(d.find(adj) == nullptr);
  CHECK(same(shot(d), adjusted));
  REQUIRE(undo_command());
  CHECK(d.find(adj));
  const Adjustment saved = d.find(lv)->adjust;
  clear_history();

  // 知らない種類の補正は読まない(黙って落とさない)
  Adjustment out;
  CHECK_FALSE(adjust_from_json(nlohmann::json{{"type", "future"}}, out));
  CHECK_FALSE(adjust_from_json(nlohmann::json{{"type", "levels"}, {"v", "x"}}, out));
  CHECK(adjust_from_json(adjust_to_json(saved), out));
  CHECK(out == saved);
}

TEST_CASE("画像: 開く、配置、書き出し") {
  clear_history();
  PixelBuffer8 img(40, 30);
  for(int y = 0; y < 30; y++)
    for(int x = 0; x < 40; x++) img(x, y) = x < 20 ? kRed : Vec4b{0, 0, 255, 128};
  const std::string png = tmp("src.png"), jpg = tmp("src.jpg");
  REQUIRE(write_image(png, img));
  REQUIRE(write_image(jpg, img, 100));
  CHECK_FALSE(std::filesystem::exists(png + ".tmp"));
  CHECK(same(load_image(png, 100), img)); // PNGは画素と透明度を保つ
  const PixelBuffer8 j = load_image(jpg, 100);
  REQUIRE(j.width() == 40);
  CHECK(j(5, 5)[0] > 245);
  CHECK(std::abs(j(30, 5)[0] - 127) < 6); // 透明は白地
  CHECK(j(30, 5)[3] == 255);
  CHECK(load_image(png, 20).empty()); // 大きすぎる
  CHECK(load_image(tmp("none.png"), 100).empty());
  std::ofstream(tmp("broken.png")) << "not an image";
  CHECK(load_image(tmp("broken.png"), 100).empty());

  auto& s = paint_editor();
  REQUIRE(s.new_document(100, 100));
  CHECK(s.pristine());
  CHECK_FALSE(s.open_image(tmp("broken.png")));
  REQUIRE(s.open_image(png));
  CHECK(s.doc()->width() == 40);
  CHECK(s.image_source == png);
  CHECK_FALSE(s.modified());
  CHECK_FALSE(s.pristine());
  CHECK(s.path().empty()); // 保存は.mupへ。元の画像は書き換えない
  CHECK_FALSE(s.save_as(png));
  CHECK(same(load_image(png, 100), img));

  // 配置: 大きい画像は収まるように縮めて中央に置く
  PixelBuffer8 big(160, 40);
  big.fill(kBlue);
  REQUIRE(write_image(tmp("big.png"), big));
  REQUIRE(s.place_image(tmp("big.png")));
  const LayerId placed = s.active_layer();
  CHECK(s.doc()->find(placed)->name == "big");
  CHECK(s.doc()->find(placed)->img.content_bounds() == PaintRect{0, 10, 40, 10});
  CHECK(s.modified());
  const PixelBuffer8 composed = shot(*s.doc());
  REQUIRE(undo_command());
  CHECK(s.doc()->find(placed) == nullptr);
  CHECK(same(shot(*s.doc()), img));
  REQUIRE(redo_command());
  CHECK(same(shot(*s.doc()), composed));

  // 書き出しは下描きを含めない
  LayerProps p = *s.doc()->find(placed);
  p.draft      = true;
  REQUIRE(s.set_layer_props(placed, p));
  REQUIRE(s.export_image(tmp("out.png")));
  CHECK(same(load_image(tmp("out.png"), 100), img));
  CHECK_FALSE(s.export_image(tmp("out.xyz")));
  CHECK_FALSE(s.export_image(tmp("nodir/out.png")));
  clear_history();
  std::filesystem::remove_all(kDir);
}

TEST_CASE("切り抜き・キャンバスサイズ・画像解像度とundo(タイムラインとマスクを保つ)") {
  clear_history();
  auto& s = paint_editor();
  REQUIRE(s.new_document(200, 100));
  PaintDocument& d   = *s.doc();
  const LayerId base = s.active_layer();
  box(d, base, 10, 10, 110, 60, kRed);
  REQUIRE(s.add_mask());
  d.find(base)->mask->at(50, 30)[3] = 255;
  REQUIRE(s.add_animation_folder());
  REQUIRE(s.add_cel());
  const LayerId cel = s.active_layer();
  box(d, cel, 150, 70, 160, 80, kBlue);
  REQUIRE(s.add_adjustment(AdjustType::Invert));
  // アニメーションフォルダーのセルを選んでいても、補正はフォルダーの上に置く
  CHECK(d.animation_folder_of(s.active_layer()) == 0);
  d.mark_changed();
  const PaintTimeline timeline = *d.timeline();
  const PixelBuffer8 before    = shot(d);

  const auto check_undo = [&](int w, int h) {
    CHECK(d.width() == w);
    CHECK(d.height() == h);
    const PixelBuffer8 after = shot(d);
    CHECK(after.width() == w);
    CHECK(*d.timeline() == timeline);
    REQUIRE(undo_command());
    CHECK(d.width() == 200);
    CHECK(d.height() == 100);
    CHECK(same(shot(d), before));
    REQUIRE(redo_command());
    CHECK(same(shot(d), after));
    REQUIRE(undo_command());
  };

  // キャンバスサイズ: 中身をずらすだけ
  REQUIRE(s.resize_canvas(300, 150, 50, 25));
  CHECK(d.find(base)->img.get(60, 35) == kRed);
  CHECK(d.find(base)->img.get(59, 35)[3] == 0);
  CHECK(d.find(base)->mask->get(100, 55)[3] == 255);
  CHECK(d.find(base)->mask->width() == 300);
  CHECK(d.find(cel)->img.get(200, 95) == kBlue);
  check_undo(300, 150);

  // 画像解像度: 拡大縮小
  REQUIRE(s.resize_image(100, 50));
  CHECK(d.find(base)->img.get(30, 20) == kRed);
  CHECK(d.find(base)->img.get(80, 20)[3] == 0);
  CHECK(d.find(base)->mask->get(25, 15)[3] > 0);
  CHECK(d.find(cel)->img.get(77, 37) == kBlue);
  check_undo(100, 50);
  REQUIRE(s.resize_image(400, 200, PaintDocument::Resample::Nearest));
  CHECK(d.find(base)->img.get(100, 60) == Vec4b{255, 0, 0, 255});
  check_undo(400, 200);
  CHECK_FALSE(s.resize_image(200, 100));     // 変化なし
  CHECK_FALSE(s.resize_canvas(0, 10, 0, 0)); // 不正
  CHECK_FALSE(s.resize_image(PaintEditorState::kMaxCanvasSize + 1, 10));

  // 選択範囲で切り抜き(選択は解除され、undoで戻る)
  CHECK_FALSE(s.crop_to_selection());
  push_paint_edit(d.set_selection(Selection::rect(200, 100, 100, 50, 180, 90)));
  REQUIRE(s.crop_to_selection());
  CHECK(d.selection() == nullptr);
  CHECK(d.find(cel)->img.get(50, 20) == kBlue);
  REQUIRE(undo_command());
  CHECK(d.selection() != nullptr);
  CHECK(same(shot(d), before));
  push_paint_edit(d.deselect());

  // 切り抜きツール: ドラッグで枠を作り、角と内側で直して確定する
  REQUIRE(s.tools.select_by_key("shift+c"));
  auto& crop  = *static_cast<CropTool*>(s.tools.find("crop"));
  s.view.zoom = 1;
  CHECK(crop.box(d) == PaintRect{0, 0, 200, 100});
  CHECK_FALSE(s.commit_crop());
  const auto drag = [&](float x0, float y0, float x1, float y1) {
    s.pointer({{x0, y0, 1}, PenPhase::Down});
    s.pointer({{x1, y1, 1}, PenPhase::Move});
    s.pointer({{x1, y1, 1}, PenPhase::Up});
  };
  drag(20, 20, 120, 70);
  CHECK(crop.box(d) == PaintRect{20, 20, 100, 50});
  drag(120, 70, 130, 90); // 右下の角
  CHECK(crop.box(d) == PaintRect{20, 20, 110, 70});
  drag(50, 50, 40, 40); // 内側は移動
  CHECK(crop.box(d) == PaintRect{10, 10, 110, 70});
  drag(10, 45, -10, 45); // 左の辺はキャンバスの外へ広げられる
  CHECK(crop.box(d) == PaintRect{-10, 10, 130, 70});
  CHECK(s.cancel_crop());
  CHECK(crop.box(d) == PaintRect{0, 0, 200, 100});
  crop.ratio = 1;
  drag(10, 10, 60, 30);
  CHECK(crop.box(d) == PaintRect{10, 10, 50, 50});
  crop.ratio = 0;
  REQUIRE(s.commit_crop());
  CHECK(d.width() == 50);
  CHECK(d.find(base)->img.get(0, 0) == kRed);
  REQUIRE(undo_command());
  CHECK(same(shot(d), before));
  CHECK_FALSE(s.commit_crop()); // 確定した枠は残らない
  s.tools.select("pen");
  clear_history();
  s.new_document(10, 10);
}

TEST_CASE("色調補正レイヤー: 4096x4096の合成時間(計測のみ)") {
  PaintDocument d(4096, 4096);
  const LayerId l = d.add_layer("l");
  for(int ty = 0; ty < 64; ty++)
    for(int tx = 0; tx < 64; tx++) {
      PixelBuffer8& t = d.find(l)->img.writable_tile(tx, ty);
      for(int i = 0; i < 64 * 64; i++) t.data()[i] = Vec4b{(unsigned char)(i + tx), (unsigned char)(i / 64 + ty), (unsigned char)(i * 7), 255};
    }
  d.mark_changed();
  PixelBuffer8 out;
  const auto measure = [&](const char* name) {
    d.composite(out); // 1回目は作業領域の確保を含む
    const auto t0 = std::chrono::steady_clock::now();
    for(int i = 0; i < 5; i++) d.composite(out);
    MESSAGE(std::string(name) << ": " << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 5 << " ms");
  };
  measure("補正なし");
  for(int i = 0; i < kAdjustTypes; i++) {
    Adjustment a = Adjustment::make((AdjustType)i);
    if(a.type != AdjustType::Invert) a.v[0] += 1;
    const LayerId id = add_adjust(d, a);
    measure(adjust_name(a.type));
    REQUIRE(d.remove_layer(id));
  }
  for(int i = 0; i < 4; i++) add_adjust(d, Adjustment::make((AdjustType)i));
  measure("4枚重ね(明るさ,レベル,カーブ,色相)");
  CHECK(out.width() == 4096);
}
