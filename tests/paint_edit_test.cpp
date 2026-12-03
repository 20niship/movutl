// レイヤーツリー・選択範囲・塗りつぶし・変形(U5)
#include "virtual_pen.hpp"
#include <cstring>
#include <doctest/doctest.h>
#include <filesystem>
#include <fstream>
#include <movutl/app/app_impl.hpp>
#include <movutl/gui/paint/editor_state.hpp>
#include <nlohmann/json.hpp>

using namespace mu;
using mu::test::VirtualPen;

namespace {
const Vec4b kRed{255, 0, 0, 255}, kBlue{0, 0, 255, 255}, kBlack{0, 0, 0, 255}, kWhite{255, 255, 255, 255};

void clear_history() {
  while(undo_command()) {
  }
}
void box(PaintDocument& d, LayerId l, int x0, int y0, int x1, int y1, const Vec4b& c) {
  for(int y = y0; y < y1; y++)
    for(int x = x0; x < x1; x++) d.find(l)->img.at(x, y) = c;
  d.mark_changed();
}
Vec4b px(const PaintDocument& d, LayerId l, int x, int y) { return d.find(l)->img.get(x, y); }
void set(PaintDocument& d, LayerId l, const std::function<void(LayerProps&)>& f) {
  LayerProps p = *d.find(l);
  f(p);
  push_paint_edit(d.set_layer_props(l, p));
}
std::shared_ptr<PixelBuffer8> shot(const PaintDocument& d, bool draft = true) {
  auto b = std::make_shared<PixelBuffer8>();
  d.composite(*b, Vec4b(), draft);
  return b;
}
bool same(const PixelBuffer8& a, const PixelBuffer8& b) { return a.size_in_bytes() == b.size_in_bytes() && std::memcmp(a.data(), b.data(), a.size_in_bytes()) == 0; }
// pick()(ナビゲーター/スポイト)は全面合成と一致する
bool pick_matches(const PaintDocument& d) {
  const auto b = shot(d);
  for(int y = 0; y < d.height(); y += 3)
    for(int x = 0; x < d.width(); x += 3)
      if(!(d.pick(x, y) == (*b)(x, y))) return false;
  return true;
}
int selected_pixels(const PaintDocument& d) {
  const Selection* s = d.selection();
  return s ? (int)std::count(s->m.begin(), s->m.end(), 255) : 0;
}
std::string tmp_file(const char* name) { return (std::filesystem::temp_directory_path() / name).string(); }
BrushSettings hard(float size, const Vec4b& c = kBlack) {
  BrushSettings s;
  s.size          = size;
  s.hardness      = 1.0f;
  s.color         = c;
  s.pressure_size = false;
  return s;
}
// (x0,y0)-(x1,y1)の黒い枠線。gapは上辺の切れ目の幅
void frame(PaintDocument& d, LayerId l, int x0, int y0, int x1, int y1, int gap = 0) {
  box(d, l, x0, y0, x1, y0 + 2, kBlack);
  box(d, l, x0, y1 - 2, x1, y1, kBlack);
  box(d, l, x0, y0, x0 + 2, y1, kBlack);
  box(d, l, x1 - 2, y0, x1, y1, kBlack);
  if(gap) box(d, l, (x0 + x1) / 2, y0, (x0 + x1) / 2 + gap, y0 + 2, Vec4b());
}
void drag(PaintEditorState& s, float x0, float y0, float x1, float y1) {
  s.pointer({{x0, y0, 1}, PenPhase::Down});
  s.pointer({{x1, y1, 1}, PenPhase::Move});
  s.pointer({{x1, y1, 1}, PenPhase::Up});
}
} // namespace

TEST_CASE("レイヤーツリー: フォルダーの合成・移動・削除とundo") {
  clear_history();
  PaintDocument d(100, 100);
  const LayerId bottom = d.add_layer("下"), folder = d.add_layer("F", LayerKind::Folder);
  const LayerId a = d.add_layer("a", LayerKind::Raster, folder), b = d.add_layer("b", LayerKind::Raster, folder);
  CHECK(d.add_layer("x", LayerKind::Raster, bottom) == 0); // ラスターの中には作れない
  box(d, bottom, 0, 0, 100, 100, kWhite);
  box(d, a, 10, 10, 50, 50, kRed);
  box(d, b, 30, 30, 70, 70, kBlue);

  const auto rows = d.rows();
  REQUIRE(rows.size() == 4);
  CHECK((rows[0].id == folder && rows[1].id == b && rows[1].depth == 1 && rows[2].id == a && rows[3].id == bottom));
  CHECK(d.top_raster() == b);
  CHECK(d.locate(a)->parent == folder);

  // フォルダーの中身は一枚にまとめてから不透明度を掛ける(重なりが透けない)
  set(d, folder, [](LayerProps& p) { p.opacity = 0.5f; });
  auto out = shot(d);
  CHECK((*out)(40, 40)[2] == 255);
  CHECK((*out)(40, 40)[0] == doctest::Approx(128).epsilon(0.02));
  CHECK((*out)(40, 40)[1] == doctest::Approx(128).epsilon(0.02));
  CHECK(pick_matches(d));
  set(d, folder, [](LayerProps& p) { p.blend = Blend_Mul; });
  CHECK(pick_matches(d));
  set(d, folder, [](LayerProps& p) { p.visible = false; });
  CHECK((*shot(d))(40, 40) == kWhite);
  clear_history();

  const auto before = shot(d);
  CHECK(d.move_layer(folder, folder, 0) == nullptr); // 自分の中へは移せない
  push_paint_edit(d.move_layer(a, kRootLayer, 0));
  CHECK(d.locate(a)->parent == kRootLayer);
  push_paint_edit(d.move_layer(bottom, folder, 1));
  CHECK(d.locate(bottom)->parent == folder);
  push_paint_edit(d.remove_layer(folder));
  CHECK(d.find(b) == nullptr);
  CHECK(d.remove_layer(a) == nullptr); // 一番外側の最後の1枚
  clear_history();
  CHECK(d.locate(a)->parent == folder);
  CHECK(same(*shot(d), *before));

  // 入れ子の上限
  LayerId parent = kRootLayer;
  for(int i = 0; i < kMaxLayerDepth; i++) parent = d.add_layer("n", LayerKind::Folder, parent);
  CHECK(parent != 0);
  CHECK(d.add_layer("too deep", LayerKind::Raster, parent) == 0);
  CHECK(d.move_layer(a, parent, 0) == nullptr);
  CHECK(pick_matches(d));
}

TEST_CASE("クリッピング・下描き・用紙・マスクの合成") {
  clear_history();
  PaintDocument d(80, 80);
  const LayerId paper = d.add_layer("用紙", LayerKind::Paper);
  const LayerId base = d.add_layer("下塗り"), shade = d.add_layer("影");
  box(d, base, 10, 10, 40, 40, kRed);
  box(d, shade, 30, 30, 60, 60, kBlue);
  set(d, shade, [](LayerProps& p) { p.clipping = true; });
  auto out = shot(d);
  CHECK((*out)(35, 35) == kBlue);  // 下地の上だけ
  CHECK((*out)(50, 50) == kWhite); // はみ出した所は出ない
  CHECK((*out)(15, 15) == kRed);
  CHECK(pick_matches(d));

  set(d, base, [](LayerProps& p) { p.opacity = 0.5f; }); // 下地の不透明度はまとまり全体に掛かる
  CHECK((*shot(d))(35, 35)[2] == 255);
  CHECK((*shot(d))(35, 35)[0] == doctest::Approx(128).epsilon(0.02));
  set(d, base, [](LayerProps& p) { p.visible = false; }); // 下地を隠すとクリッピングしたレイヤーも消える
  CHECK((*shot(d))(35, 35) == kWhite);
  clear_history();

  set(d, paper, [](LayerProps& p) { p.color = Vec4b{200, 200, 200, 255}; });
  CHECK((*shot(d))(70, 70)[0] == 200);

  set(d, base, [](LayerProps& p) { p.draft = true; });
  CHECK((*shot(d))(15, 15) == kRed);
  CHECK((*shot(d, false))(15, 15)[1] == 200); // 書き出しには含めない
  clear_history();

  // マスク: 選択範囲の外を隠して作る
  push_paint_edit(d.set_selection(Selection::rect(80, 80, 0, 0, 20, 80)));
  push_paint_edit(d.add_mask(base));
  CHECK((*shot(d))(15, 15) == kRed);
  CHECK((*shot(d))(25, 15) == kWhite);
  CHECK(pick_matches(d));
  set(d, base, [](LayerProps& p) { p.mask_enabled = false; });
  CHECK((*shot(d))(25, 15) == kRed);
  CHECK(undo_command());
  push_paint_edit(d.deselect());

  // マスクへの描画: ブラシで見せる、消しゴムで隠す
  REQUIRE(d.begin_stroke(base, hard(8), true));
  d.add_sample({30, 15});
  push_paint_edit(d.end_stroke());
  CHECK((*shot(d))(30, 15) == kRed);
  CHECK((*shot(d))(30, 25) == kWhite);
  CHECK(px(d, base, 30, 15) == kRed); // 画素は変えない
  auto erase   = hard(8);
  erase.engine = "erase";
  REQUIRE(d.begin_stroke(base, erase, true));
  d.add_sample({15, 15});
  push_paint_edit(d.end_stroke());
  CHECK((*shot(d))(15, 15) == kWhite);

  const auto masked = shot(d);
  push_paint_edit(d.apply_mask(base));
  CHECK_FALSE(d.find(base)->mask);
  CHECK(px(d, base, 15, 15)[3] == 0);
  CHECK(same(*shot(d), *masked));
  CHECK(undo_command());
  CHECK(px(d, base, 15, 15) == kRed);
  CHECK(same(*shot(d), *masked));
  push_paint_edit(d.remove_mask(base));
  CHECK((*shot(d))(25, 15) == kRed);
  CHECK(undo_command());
  CHECK(same(*shot(d), *masked));
  CHECK_FALSE(d.begin_stroke(paper, hard(8)));       // 用紙には描けない
  CHECK_FALSE(d.begin_stroke(shade, hard(8), true)); // マスクが無い
}

TEST_CASE("透明ピクセルのロック: ストロークと塗りつぶしは不透明度を変えない") {
  clear_history();
  for(const char* engine : {"paint", "erase", "airbrush", "watercolor", "tone", "particle"}) {
    CAPTURE(std::string(engine));
    PaintDocument d(100, 100);
    const LayerId l = d.add_layer("a");
    box(d, l, 20, 20, 50, 60, Vec4b{255, 0, 0, 128});
    set(d, l, [](LayerProps& p) { p.lock_alpha = true; });
    auto s    = hard(30, kBlue);
    s.engine  = engine;
    s.opacity = 0.8f;
    VirtualPen{}.draw(d, l, s, VirtualPen::line(10, 40, 90, 40, 30), 0.2f);
    bool alpha_kept = true, painted = false;
    for(int y = 0; y < 100; y++)
      for(int x = 0; x < 100; x++) {
        const bool in = x >= 20 && x < 50 && y >= 20 && y < 60;
        alpha_kept &= px(d, l, x, y)[3] == (in ? 128 : 0);
        painted |= px(d, l, x, y)[2] > 100;
      }
    CHECK(alpha_kept);
    if(std::string(engine) != "erase") CHECK(painted);
    CHECK(d.find(l)->img.tile_count() == 1); // 描けなかったタイルは残らない
  }
  PaintDocument d(100, 100);
  const LayerId l = d.add_layer("a");
  box(d, l, 20, 20, 50, 60, kRed);
  set(d, l, [](LayerProps& p) { p.lock_alpha = true; });
  FillOptions o;
  push_paint_edit(d.fill(l, 30, 30, kBlue, o));
  CHECK(px(d, l, 30, 30) == kBlue);
  CHECK(px(d, l, 10, 10)[3] == 0);
  CHECK(d.fill(l, 10, 10, kBlue, o) == nullptr); // 透明な所は塗れない
  CHECK(d.clear(l) == nullptr);                  // 消せない
}

TEST_CASE("複製と下のレイヤーに結合") {
  clear_history();
  PaintDocument d(100, 100);
  const LayerId lo = d.add_layer("下"), up = d.add_layer("上");
  box(d, lo, 10, 10, 60, 60, kRed);
  box(d, up, 30, 30, 90, 90, Vec4b{0, 255, 0, 255});
  set(d, up, [](LayerProps& p) { p.blend = Blend_Mul, p.opacity = 0.5f; });
  const auto before = shot(d);

  push_paint_edit(d.duplicate_layer(up));
  REQUIRE(d.root.children.size() == 3);
  const LayerId copy = d.root.children[2].id;
  CHECK((copy != up && copy != lo));
  CHECK(d.find(copy)->name == "上 のコピー");
  CHECK(px(d, copy, 40, 40)[1] == 255);
  CHECK(undo_command());

  CHECK(d.merge_down(lo) == nullptr); // 下が無い
  push_paint_edit(d.merge_down(up));
  REQUIRE(d.root.children.size() == 1);
  CHECK(d.root.children[0].id == lo);
  CHECK(same(*shot(d), *before));
  CHECK(undo_command());
  CHECK(d.root.children.size() == 2);
  CHECK(px(d, lo, 40, 40) == kRed);
  CHECK(redo_command());
  CHECK(same(*shot(d), *before));
  CHECK(undo_command());

  // クリッピングしたレイヤーの結合は下地の形を保つ
  set(d, up, [](LayerProps& p) { p.blend = Blend_Alpha, p.opacity = 1.0f, p.clipping = true; });
  const auto clipped = shot(d);
  push_paint_edit(d.merge_down(up));
  CHECK(px(d, lo, 80, 80)[3] == 0);
  CHECK(same(*shot(d), *clipped));
  CHECK(undo_command());

  // 下だけがクリッピングなら結合しない(結合後に上の分まで切り抜かれる)
  set(d, up, [](LayerProps& p) { p.clipping = false; });
  set(d, lo, [](LayerProps& p) { p.clipping = true; });
  CHECK(d.merge_down(up) == nullptr);
  set(d, lo, [](LayerProps& p) { p.clipping = false; });

  // フォルダーを下へ結合
  push_paint_edit(d.insert_layer(kRootLayer, 2, "F", LayerKind::Folder));
  const LayerId f = d.root.children[2].id;
  push_paint_edit(d.move_layer(up, f, 0));
  const auto foldered = shot(d);
  push_paint_edit(d.merge_down(f));
  CHECK(d.root.children.size() == 1);
  CHECK(same(*shot(d), *foldered));
}

TEST_CASE("下のレイヤーに結合: セル同士とアニメーションフォルダーを含むフォルダーは結合しない") {
  PaintDocument d(20, 20);
  const LayerId base = d.add_layer("下");
  const LayerId f = d.add_layer("F", LayerKind::Folder), a = d.add_layer("A", LayerKind::AnimationFolder, f);
  d.add_layer("1", LayerKind::Raster, a);
  const LayerId c2 = d.add_layer("2", LayerKind::Raster, a);
  CHECK_FALSE(d.can_merge_down(c2));
  CHECK(d.merge_down(c2) == nullptr);
  CHECK(d.merge_down(f) == nullptr);
  CHECK(d.find(base)->kind == LayerKind::Raster);
  CHECK(d.root.children.size() == 2);
}

TEST_CASE("Selection: 長方形・投げなわ・組み合わせ・輪郭") {
  auto r = Selection::rect(10, 10, 2, 3, 5, 7);
  CHECK(r.bounds() == PaintRect{2, 3, 3, 4});
  CHECK(r.outline().size() == 4);
  const auto tri = Selection::polygon(10, 10, {Vec2(0, 0), Vec2(10, 0), Vec2(0, 10)});
  CHECK(tri.at(1, 1) == 1.0f);
  CHECK(tri.at(8, 8) == 0.0f);
  CHECK(Selection::polygon(10, 10, {Vec2(2, 3), Vec2(5, 3), Vec2(5, 7), Vec2(2, 7)}) == r);
  CHECK(Selection::polygon(10, 10, {Vec2(-1e9f, -5), Vec2(1e9f, -5), Vec2(1e9f, 50)}).bounds().w <= 10);
  auto s = r;
  s.combine(Selection::rect(10, 10, 4, 3, 8, 7), SelectOp::Add);
  CHECK(s.bounds() == PaintRect{2, 3, 6, 4});
  s.combine(r, SelectOp::Subtract);
  CHECK(s.bounds() == PaintRect{5, 3, 3, 4});
  s.combine(Selection::rect(10, 10, 6, 0, 10, 10), SelectOp::Intersect);
  CHECK(s.bounds() == PaintRect{6, 3, 2, 4});
  s.invert();
  CHECK(s.at(6, 4) == 0.0f);
  CHECK(s.at(0, 0) == 1.0f);
  CHECK(Selection(10, 10).bounds().empty());
  CHECK(Selection(10, 10).outline().empty());
}

TEST_CASE("PaintDocument: 選択範囲のundoは文書を未保存にせず、描画は選択範囲に従う") {
  clear_history();
  PaintDocument d(50, 40);
  const LayerId l = d.add_layer("a");
  const auto rev  = d.revision();
  CHECK(d.deselect() == nullptr);
  CHECK(d.invert_selection() == nullptr);
  CHECK(d.select(Selection::rect(50, 40, 0, 0, 5, 5), SelectOp::Subtract) == nullptr);
  CHECK(d.set_selection(Selection::rect(10, 10, 0, 0, 5, 5)) == nullptr); // 大きさ違い
  push_paint_edit(d.select_all());
  CHECK(selected_pixels(d) == 50 * 40);
  CHECK(d.select_all() == nullptr);
  const auto sel_rev = d.selection_revision();
  push_paint_edit(d.set_selection(Selection::rect(50, 40, 0, 0, 20, 40)));
  CHECK(d.selection_revision() != sel_rev);
  push_paint_edit(d.invert_selection());
  CHECK(selected_pixels(d) == 30 * 40);
  CHECK(d.revision() == rev);
  CHECK(undo_command());
  CHECK(selected_pixels(d) == 20 * 40);
  CHECK(redo_command());

  REQUIRE(d.begin_stroke(l, hard(10)));
  CHECK(d.deselect() == nullptr); // 描画中は変えない
  d.add_sample({0, 20});
  d.add_sample({49, 20});
  push_paint_edit(d.end_stroke());
  CHECK(px(d, l, 10, 20)[3] == 0);
  CHECK(px(d, l, 30, 20)[3] == 255);
  push_paint_edit(d.clear(l));
  CHECK(d.find(l)->img.tile_count() == 0);
  CHECK(undo_command());
  CHECK(px(d, l, 30, 20)[3] == 255);
  push_paint_edit(d.set_selection(Selection::rect(50, 40, 0, 0, 30, 40)));
  push_paint_edit(d.clear(l));
  CHECK(px(d, l, 25, 20)[3] == 0);
  CHECK(px(d, l, 35, 20)[3] == 255);
  CHECK(d.set_selection(Selection(50, 40)) != nullptr); // 空は解除
  CHECK(d.selection() == nullptr);
}

TEST_CASE("塗りつぶし: 参照レイヤー・隙間閉じ・領域拡張・選択範囲") {
  clear_history();
  PaintDocument d(100, 100);
  const LayerId line = d.add_layer("線画"), color = d.add_layer("下塗り");
  frame(d, line, 20, 20, 80, 80);
  FillOptions o;
  // 編集レイヤーだけを見ると線画は関係ないので全面
  auto all = d.fill(color, 50, 50, kRed, o);
  REQUIRE(all);
  CHECK(px(d, color, 5, 5) == kRed);
  all->undo();
  CHECK(d.find(color)->img.tile_count() == 0);

  set(d, line, [](LayerProps& p) { p.reference = true; });
  o.refer = LayerRef::Reference;
  push_paint_edit(d.fill(color, 50, 50, kRed, o));
  CHECK(px(d, color, 50, 50) == kRed);
  CHECK(px(d, color, 22, 50) == kRed);
  CHECK(px(d, color, 21, 50)[3] == 0);
  CHECK(px(d, color, 5, 5)[3] == 0);
  CHECK(px(d, line, 50, 50)[3] == 0); // 参照先は変えない
  CHECK(undo_command());
  CHECK(d.find(color)->img.tile_count() == 0);
  o.expand = 1; // 線の下へ1px広げる
  push_paint_edit(d.fill(color, 50, 50, kRed, o));
  CHECK(px(d, color, 21, 50) == kRed);
  CHECK(px(d, color, 20, 50)[3] == 0);
  CHECK(undo_command());
  o.expand = 0;

  // 下描きは「全レイヤー」の参照に含めない
  o.refer = LayerRef::All;
  CHECK(d.find_region(color, 50, 50, o).at(5, 5) == 0.0f);
  set(d, line, [](LayerProps& p) { p.draft = true; });
  CHECK(d.find_region(color, 50, 50, o).at(5, 5) == 1.0f);
  CHECK(undo_command());

  // 隙間閉じ
  frame(d, line, 20, 20, 80, 80, 4);
  o.refer = LayerRef::Reference;
  CHECK(d.find_region(color, 50, 50, o).at(5, 5) == 1.0f); // 漏れる
  o.close_gap       = 6;
  const auto closed = d.find_region(color, 50, 50, o);
  CHECK(closed.at(5, 5) == 0.0f);
  CHECK(closed.at(50, 50) == 1.0f);
  CHECK(closed.at(22, 22) == 1.0f);                          // 隅も塗れる
  CHECK(d.find_region(color, 23, 50, o).at(50, 50) == 1.0f); // 線の際を指しても塗れる
  o.contiguous = false;
  CHECK(d.find_region(color, 50, 50, o).at(5, 5) == 1.0f);
  o.contiguous = true;

  // 選択範囲の内側だけ。選択範囲の外を指すと何もしない
  push_paint_edit(d.set_selection(Selection::rect(100, 100, 0, 0, 50, 100)));
  CHECK(d.fill(color, 60, 50, kRed, o) == nullptr);
  push_paint_edit(d.fill(color, 40, 50, kRed, o));
  CHECK(px(d, color, 40, 50) == kRed);
  CHECK(px(d, color, 60, 50)[3] == 0);
  push_paint_edit(d.fill(color, 40, 50, kRed, o, true)); // 透明色
  CHECK(d.find(color)->img.tile_count() == 0);
  CHECK(d.fill(color, -1, 5, kRed, o) == nullptr);
}

TEST_CASE("変形: 移動・拡大・回転、確定/中止、undo") {
  clear_history();
  PaintDocument d(200, 200);
  const LayerId l = d.add_layer("a"), empty = d.add_layer("empty");
  box(d, l, 20, 20, 40, 30, kRed);
  const auto before = shot(d);
  const auto rev    = d.revision();
  CHECK_FALSE(d.begin_transform(empty));

  REQUIRE(d.begin_transform(l));
  CHECK(d.transform_source() == PaintRect{20, 20, 20, 10});
  CHECK(d.transform_corners()[2] == Vec2(40, 30));
  d.set_transform({.dx = 100, .dy = 50}, false);
  CHECK(px(d, l, 125, 75) == kRed); // 確定前も表示に反映
  CHECK(px(d, l, 25, 25)[3] == 0);
  CHECK(d.begin_stroke(l, hard(5)) == false);
  CHECK(d.insert_layer(kRootLayer, 0, "x") == nullptr);
  d.cancel_transform();
  CHECK(same(*shot(d), *before));
  CHECK(d.revision() == rev);
  CHECK(d.find(l)->img.tile_count() == 1);

  REQUIRE(d.begin_transform(l));
  d.set_transform({.dx = 100});
  d.set_transform({});
  CHECK(d.commit_transform() == nullptr); // 変化なし
  CHECK(d.revision() == rev);

  REQUIRE(d.begin_transform(l));
  d.set_transform({.dx = 100, .dy = 50}, false);
  push_paint_edit(d.commit_transform());
  CHECK(px(d, l, 120, 70) == kRed); // 整数の移動は劣化しない
  CHECK(px(d, l, 139, 79) == kRed);
  CHECK(px(d, l, 140, 80)[3] == 0);
  CHECK(d.find(l)->img.content_bounds() == PaintRect{120, 70, 20, 10});
  CHECK(undo_command());
  CHECK(same(*shot(d), *before));
  CHECK(redo_command());
  CHECK(px(d, l, 125, 75) == kRed);
  CHECK(undo_command());

  REQUIRE(d.begin_transform(l));
  d.set_transform({.sx = 2, .sy = 2});
  push_paint_edit(d.commit_transform());
  CHECK(px(d, l, 15, 18) == kRed);
  CHECK(px(d, l, 45, 33) == kRed);
  CHECK(px(d, l, 7, 25)[3] == 0);
  CHECK(undo_command());

  REQUIRE(d.begin_transform(l));
  d.set_transform({.angle = 3.14159265f / 2});
  push_paint_edit(d.commit_transform());
  CHECK(px(d, l, 30, 17) == kRed); // 縦長になる
  CHECK(px(d, l, 22, 25)[3] == 0);
  CHECK(undo_command());
  CHECK(same(*shot(d), *before));

  // 選択範囲があれば中の画素だけ動き、選択範囲も一緒に動く
  push_paint_edit(d.set_selection(Selection::rect(200, 200, 20, 20, 30, 30)));
  REQUIRE(d.begin_transform(l));
  d.set_transform({.dy = 100});
  push_paint_edit(d.commit_transform());
  CHECK(px(d, l, 25, 125) == kRed);
  CHECK(px(d, l, 25, 25)[3] == 0);
  CHECK(px(d, l, 35, 25) == kRed);
  CHECK(d.selection()->bounds() == PaintRect{20, 120, 10, 10});
  CHECK(undo_command());
  CHECK(d.selection()->bounds() == PaintRect{20, 20, 10, 10});
  CHECK(same(*shot(d), *before));
  push_paint_edit(d.set_selection(Selection::rect(200, 200, 100, 100, 110, 110)));
  CHECK_FALSE(d.begin_transform(l)); // 選択範囲に何も無い
  push_paint_edit(d.deselect());

  // 変形中に別の履歴を取り消すと、変形は中止される
  push_paint_edit(d.set_selection(Selection::rect(200, 200, 0, 0, 100, 100)));
  REQUIRE(d.begin_transform(l));
  d.set_transform({.dx = 5});
  CHECK(undo_command());
  CHECK_FALSE(d.transforming());
  CHECK(same(*shot(d), *before));

  // フォルダーは中身とマスクをまとめて動かす
  push_paint_edit(d.deselect());
  push_paint_edit(d.insert_layer(kRootLayer, 2, "F", LayerKind::Folder));
  const LayerId f = d.root.children[2].id;
  push_paint_edit(d.move_layer(l, f, 0));
  push_paint_edit(d.set_selection(Selection::rect(200, 200, 20, 20, 30, 30)));
  push_paint_edit(d.add_mask(l));
  push_paint_edit(d.deselect());
  REQUIRE(d.begin_transform(f));
  d.set_transform({.dx = 50});
  push_paint_edit(d.commit_transform());
  CHECK((*shot(d))(75, 25) == kRed);
  CHECK((*shot(d))(85, 25)[3] == 0);
  CHECK(undo_command());
  CHECK((*shot(d))(25, 25) == kRed);
  CHECK((*shot(d))(35, 25)[3] == 0);
}

TEST_CASE("composite_dirty: フォルダー・クリッピング・塗りつぶし・変形でも全面合成と一致する") {
  clear_history();
  PaintDocument d(300, 200);
  const LayerId f = d.add_layer("F", LayerKind::Folder);
  const LayerId a = d.add_layer("a", LayerKind::Raster, f), b = d.add_layer("b", LayerKind::Raster, f);
  box(d, a, 10, 10, 200, 150, kRed);
  set(d, b, [](LayerProps& p) { p.clipping = true; });
  set(d, f, [](LayerProps& p) { p.opacity = 0.7f; });
  PixelBuffer8 shown;
  d.composite_dirty(shown);
  const auto check = [&] {
    const auto rects = d.composite_dirty(shown);
    CHECK(same(shown, *shot(d)));
    return rects;
  };
  REQUIRE(d.begin_stroke(b, hard(10, kBlue)));
  d.add_sample({20, 20});
  CHECK(check().size() == 1);
  push_paint_edit(d.end_stroke());
  push_paint_edit(d.fill(b, 250, 180, kBlue));
  check();
  REQUIRE(d.begin_transform(a));
  d.set_transform({.dx = 70, .dy = 20, .angle = 0.4f});
  check();
  d.cancel_transform();
  check();
  push_paint_edit(d.add_mask(a));
  check();
  REQUIRE(d.begin_stroke(a, hard(30), true));
  d.add_sample({30, 30});
  d.cancel_stroke();
  check();
}

TEST_CASE("mup: 版2の往復で全ての属性が保たれ、版1も読める") {
  clear_history();
  PaintDocument d(130, 70);
  const LayerId paper = d.add_layer("用紙", LayerKind::Paper);
  const LayerId anim  = d.add_layer("A", LayerKind::AnimationFolder);
  const LayerId cel   = d.add_layer("1", LayerKind::Raster, anim);
  const LayerId f     = d.add_layer("F", LayerKind::Folder, anim);
  const LayerId top   = d.add_layer("top", LayerKind::Raster, f);
  box(d, cel, 5, 5, 100, 60, kRed);
  box(d, top, 50, 20, 120, 40, kBlue);
  set(d, top, [](LayerProps& p) { p.clipping = p.lock_alpha = p.draft = p.reference = true, p.opacity = 0.5f, p.blend = Blend_Mul; });
  set(d, paper, [](LayerProps& p) { p.color = Vec4b{1, 2, 3, 255}; });
  push_paint_edit(d.set_selection(Selection::rect(130, 70, 0, 0, 64, 70)));
  push_paint_edit(d.add_mask(cel));
  set(d, cel, [](LayerProps& p) { p.mask_enabled = false; });
  push_paint_edit(d.add_mask(f));
  push_paint_edit(d.insert_layer(kRootLayer, 0, "消すレイヤー"));
  const LayerId removed = d.root.children[0].id;
  push_paint_edit(d.remove_layer(removed));

  const auto path = tmp_file("paint_v2_test.mup");
  REQUIRE(d.save(path));
  auto r = PaintDocument::load(path);
  REQUIRE(r);
  CHECK(r->rows().size() == d.rows().size());
  for(const auto& row : d.rows()) {
    const PaintLayer *x = d.find(row.id), *y = r->find(row.id);
    REQUIRE(y);
    CHECK(static_cast<const LayerProps&>(*x) == static_cast<const LayerProps&>(*y));
    CHECK(x->kind == y->kind);
    CHECK(x->mask.has_value() == y->mask.has_value());
    CHECK(d.locate(row.id)->parent == r->locate(row.id)->parent);
  }
  CHECK(same(*shot(d), *shot(*r)));
  CHECK(r->selection() == nullptr);
  CHECK(r->add_layer("new") > removed); // 削除したidは開き直しても再利用しない

  // 途中で切れたファイルは読まない
  std::filesystem::resize_file(path, std::filesystem::file_size(path) - 100);
  CHECK(PaintDocument::load(path) == nullptr);

  // 版1(U4まで)の形式: 平らなlayersとタイル
  const auto write = [&](const nlohmann::json& head, int tiles) {
    std::ofstream o(path, std::ios::binary);
    const std::string h = head.dump();
    const uint32_t n    = (uint32_t)h.size();
    o.write("MUP1", 4);
    o.write((const char*)&n, 4);
    o.write(h.data(), n);
    for(int i = 0; i < tiles; i++) {
      const int32_t t[2] = {i, 0};
      PixelBuffer8 tile(64, 64);
      tile.fill(i ? kBlue : kRed);
      o.write((const char*)t, sizeof(t));
      o.write((const char*)tile.data(), tile.size_in_bytes());
    }
  };
  const nlohmann::json old = nlohmann::json::parse(R"({"version":1,"width":150,"height":90,"layers":[{"name":"下","visible":true,"opacity":1.0,"blend":0,"tiles":1},{"name":"上","visible":false,"opacity":0.25,"blend":3,"tiles":1}]})");
  write(old, 1);
  CHECK(PaintDocument::load(path) == nullptr); // タイルが足りない
  write(old, 2);
  auto v1 = PaintDocument::load(path);
  REQUIRE(v1);
  REQUIRE(v1->root.children.size() == 2);
  const auto &lo = v1->root.children[0], &up = v1->root.children[1];
  CHECK((lo.id != 0 && up.id != 0 && lo.id != up.id));
  CHECK(lo.kind == LayerKind::Raster);
  CHECK(lo.name == "下");
  CHECK_FALSE(up.visible);
  CHECK(up.opacity == 0.25f);
  CHECK(up.blend == Blend_Mul);
  CHECK(lo.img.get(10, 10) == kRed);
  CHECK(up.img.get(70, 10) == kBlue);
  CHECK(v1->add_layer("x") > up.id);

  // 新しい版・未知の種類・深すぎる入れ子は読まない
  write({{"version", 1000}, {"width", 10}, {"height", 10}, {"root", nlohmann::json::array()}}, 0);
  CHECK(PaintDocument::load(path) == nullptr);
  write({{"version", 2}, {"width", 10}, {"height", 10}, {"root", {{{"kind", "vector"}}}}}, 0);
  CHECK(PaintDocument::load(path) == nullptr);
  nlohmann::json nest = {{"kind", "folder"}};
  for(int i = 0; i < kMaxLayerDepth; i++) nest = {{"kind", "folder"}, {"children", {nest}}};
  write({{"version", 2}, {"width", 10}, {"height", 10}, {"root", {nest}}}, 0);
  CHECK(PaintDocument::load(path) == nullptr);
  std::filesystem::remove(path);
}

TEST_CASE("PaintEditorState: 選択・塗りつぶし・自動選択・レイヤー移動ツール") {
  clear_history();
  PaintEditorState s;
  REQUIRE(s.new_document(100, 100));
  const LayerId l = s.active_layer();
  REQUIRE(s.tools.select_by_key("m"));
  CHECK(s.tools.active().id == "select_rect");
  s.pointer({{10, 10, 1}, PenPhase::Down});
  s.pointer({{40, 30, 1}, PenPhase::Move});
  CHECK(s.tools.active().preview().size() == 4);
  s.pointer({{40, 30, 1}, PenPhase::Up});
  CHECK(s.tools.active().preview().empty());
  REQUIRE(s.doc()->selection());
  CHECK(s.doc()->selection()->bounds() == PaintRect{10, 10, 30, 20});
  CHECK_FALSE(s.modified());
  s.select_op = SelectOp::Add;
  drag(s, 50, 50, 60, 60);
  CHECK(selected_pixels(*s.doc()) == 700);
  s.select_op = SelectOp::Replace;
  drag(s, 70, 70, 70, 70); // クリックで解除
  CHECK(s.doc()->selection() == nullptr);
  CHECK(undo_command());
  CHECK(selected_pixels(*s.doc()) == 700);

  CHECK(s.tools.select_by_key("m"));
  CHECK(s.tools.active().id == "select_lasso");
  s.pointer({{0, 0, 1}, PenPhase::Down});
  s.pointer({{20, 0, 1}, PenPhase::Move});
  s.pointer({{0, 20, 1}, PenPhase::Move});
  s.pointer({{0, 20, 1}, PenPhase::Up});
  CHECK(s.doc()->selection()->at(2, 2) == 1.0f);
  CHECK(s.doc()->selection()->at(15, 15) == 0.0f);

  CHECK(s.deselect());
  s.tools.select_by_key("m");
  s.tools.select("select_rect");
  drag(s, 10, 10, 30, 30);
  s.set_color(kRed);
  REQUIRE(s.tools.select_by_key("g"));
  drag(s, 15, 15, 15, 15);
  CHECK(px(*s.doc(), l, 15, 15) == kRed);
  CHECK(px(*s.doc(), l, 35, 15)[3] == 0);
  CHECK(s.color_history.size() == 1);
  CHECK(s.deselect());
  REQUIRE(s.tools.select_by_key("w"));
  drag(s, 15, 15, 15, 15);
  CHECK(s.doc()->selection()->bounds() == PaintRect{10, 10, 20, 20});
  CHECK(s.deselect());

  REQUIRE(s.tools.select_by_key("k"));
  drag(s, 15, 15, 45, 25);
  CHECK_FALSE(s.doc()->transforming());
  CHECK(px(*s.doc(), l, 45, 25) == kRed);
  CHECK(px(*s.doc(), l, 15, 15)[3] == 0);
  CHECK(undo_command());
  CHECK(px(*s.doc(), l, 15, 15) == kRed);
  s.pointer({{15, 15, 1}, PenPhase::Down});
  s.pointer({{80, 80, 1}, PenPhase::Move});
  s.cancel();
  CHECK(px(*s.doc(), l, 15, 15) == kRed);
}

TEST_CASE("PaintEditorState: 変形ツールの操作と確定・中止・持ち替え・保存") {
  clear_history();
  PaintEditorState s;
  REQUIRE(s.new_document(200, 200));
  const LayerId l = s.active_layer();
  box(*s.doc(), l, 50, 50, 90, 70, kRed);
  s.tools.select("brush");

  REQUIRE(s.begin_transform());
  CHECK(s.tools.active().id == "transform");
  drag(s, 60, 60, 80, 60); // 枠の中: 移動
  CHECK(s.doc()->transforming());
  CHECK(s.doc()->transform().dx == 20);
  drag(s, 110, 70, 130, 80); // 右下の角: 中心(90,60)からの距離が2倍
  CHECK(s.doc()->transform().sx == doctest::Approx(2.0f));
  CHECK(s.doc()->transform().sy == doctest::Approx(2.0f));
  drag(s, 130, 60, 110, 60); // 右辺の中点: 横だけ
  CHECK(s.doc()->transform().sx == doctest::Approx(1.0f));
  CHECK(s.doc()->transform().sy == doctest::Approx(2.0f));
  drag(s, 180, 60, 90, 150); // 枠の外: 回転
  CHECK(s.doc()->transform().angle == doctest::Approx(3.14159265f / 2));
  CHECK(s.cancel_transform());
  CHECK(s.tools.active().id == "brush");
  CHECK(px(*s.doc(), l, 55, 55) == kRed);
  CHECK_FALSE(s.cancel_transform());
  CHECK_FALSE(can_undo());

  REQUIRE(s.begin_transform());
  drag(s, 60, 60, 60, 100);
  CHECK(s.commit_transform());
  CHECK(s.tools.active().id == "brush");
  CHECK(px(*s.doc(), l, 55, 95) == kRed);
  CHECK(undo_command());
  CHECK(px(*s.doc(), l, 55, 55) == kRed);

  REQUIRE(s.begin_transform()); // 持ち替えると確定する
  drag(s, 60, 60, 60, 100);
  s.tools.select("pen");
  s.tick(0.016f);
  CHECK_FALSE(s.doc()->transforming());
  CHECK(s.tools.active().id == "pen");
  CHECK(px(*s.doc(), l, 55, 95) == kRed);
  CHECK(undo_command());

  REQUIRE(s.begin_transform()); // 取り消しで中止され、元のツールに戻る
  drag(s, 60, 60, 60, 100);
  push_paint_edit(s.doc()->insert_layer(kRootLayer, 0, "refused"));
  CHECK_FALSE(can_undo());
  s.doc()->cancel_transform();
  s.tick(0.016f);
  CHECK(s.tools.active().id == "pen");

  const auto path = tmp_file("paint_transform_save.mup");
  REQUIRE(s.begin_transform()); // 保存は確定してから
  drag(s, 60, 60, 60, 100);
  REQUIRE(s.save_as(path));
  CHECK_FALSE(s.doc()->transforming());
  CHECK_FALSE(s.modified());
  CHECK(px(*PaintDocument::load(path), l, 55, 95) == kRed);
  REQUIRE(s.begin_transform()); // 変形中に別の文書を開いても壊れない
  REQUIRE(s.open(path));
  CHECK(s.tools.active().id == "pen");
  std::filesystem::remove(path);
}

TEST_CASE("paintコマンド: 選択範囲・変形・レイヤーとキー割り当て") {
  detail::register_default_commands();
  clear_history();
  auto& s = paint_editor();
  REQUIRE(s.new_document(64, 64));
  const LayerId first = s.active_layer();
  CHECK(run_command("paint_new_layer"));
  box(*s.doc(), s.active_layer(), 10, 10, 20, 20, kRed);
  CHECK(run_command("paint_select_all"));
  CHECK(selected_pixels(*s.doc()) == 64 * 64);
  CHECK(run_command("paint_invert_selection"));
  CHECK(s.doc()->selection() == nullptr);
  CHECK(undo_command());
  CHECK(run_command("paint_deselect"));
  CHECK(run_command("paint_transform"));
  CHECK(s.doc()->transforming());
  CHECK(run_command("paint_transform_cancel"));
  CHECK_FALSE(s.doc()->transforming());
  CHECK(run_command("paint_clear"));
  CHECK(s.doc()->find(s.active_layer())->img.tile_count() == 0);
  CHECK(undo_command());
  CHECK(run_command("paint_duplicate_layer"));
  CHECK(run_command("paint_merge_down"));
  CHECK(run_command("paint_merge_down"));
  CHECK(s.doc()->root.children.size() == 1);
  CHECK(s.active_layer() == first);
  CHECK(run_command("paint_new_folder"));
  CHECK(s.doc()->find(s.active_layer())->kind == LayerKind::Folder);
  CHECK(s.remove_layer());
  CHECK(s.active_layer() == first);

  std::map<std::string, std::string> keys;
  for(const auto& i : get_command_infos()) {
    if(i.shortcut.empty()) continue;
    if(i.id.rfind("paint_", 0) == 0) keys[i.shortcut] = i.context;
  }
  for(const char* k : {"m", "w", "g", "k", "ctrl+a", "ctrl+d", "ctrl+shift+i", "ctrl+t", "ctrl+shift+n", "ctrl+e"}) CHECK_MESSAGE(keys[k] == "paint", k);
  for(const char* k : {"delete", "enter", "esc"}) CHECK_MESSAGE(keys[k] == "canvas", k);
  // 動画編集側でも効くコマンドと重ならない
  for(const auto& i : get_command_infos()) {
    if(i.id.rfind("paint_", 0) == 0 || (!i.context.empty() && i.context != "video")) continue;
    for(const char* k : {"m", "w", "g", "k", "ctrl+a", "ctrl+d", "ctrl+shift+i", "ctrl+t", "ctrl+shift+n", "ctrl+e", "delete", "enter", "esc"}) CHECK_MESSAGE(i.shortcut != k, i.id);
  }
  s.new_document(8, 8);
  clear_history();
}
