// サブツール詳細の描画機能(筆圧カーブ、流量、アンチエイリアス、合成モード、入り抜き、画像)とサブツールの保存。ユーザーのファイルは触らない
#include "virtual_pen.hpp"
#include <doctest/doctest.h>
#include <filesystem>
#include <fstream>
#include <imgui.h>
#include <movutl/gui/paint/subtool_detail_panel.hpp>
#include <movutl/gui/widgets.hpp>
#include <movutl/paint/brush_library.hpp>
#include <movutl/paint/paint_document.hpp>
#include <movutl/paint/stroke_registry.hpp>
#include <movutl/plugin/plugin.hpp>
#include <set>

using namespace mu;
using mu::test::VirtualPen;

namespace {
BrushSettings hard(float size) {
  BrushSettings s;
  s.size          = size;
  s.hardness      = 1.0f;
  s.pressure_size = false;
  s.color         = Vec4b{0, 0, 0, 255};
  return s;
}
// y=32の水平線を引いた画像を返す
TiledImage drawn(const BrushSettings& s, float pressure = 1.0f) {
  PaintDocument d(128, 64);
  const LayerId l = d.add_layer("a");
  REQUIRE(d.begin_stroke(l, s));
  for(int x = 10; x <= 110; x += 5) d.add_sample({(float)x, 32.0f, pressure});
  d.end_stroke();
  return d.find(l)->img;
}
int column(const TiledImage& t, int x) { // 縦に塗られた画素数
  int n = 0;
  for(int y = 0; y < t.height(); y++) n += t.get(x, y)[3] > 0;
  return n;
}
bool same(const TiledImage& a, const TiledImage& b) {
  for(int y = 0; y < a.height(); y++)
    for(int x = 0; x < a.width(); x++)
      for(int c = 0; c < 4; c++)
        if(a.get(x, y)[c] != b.get(x, y)[c]) return false;
  return true;
}
std::string tmp(const char* name) { return (std::filesystem::temp_directory_path() / name).string(); }
} // namespace

TEST_CASE("brush: 筆圧カーブはサイズと不透明度に別々に効き、直線は筆圧そのまま") {
  for(float t : {0.0f, 0.1f, 0.3f, 0.77f, 1.0f}) CHECK(eval_brush_curve(kLinearCurve, t) == t);
  const BrushCurve low{1.0f, 0.0f, 1.0f, 0.0f};
  CHECK(eval_brush_curve(low, 0.5f) < 0.25f);
  CHECK(eval_brush_curve(low, 1.0f) == 1.0f);
  CHECK(eval_brush_curve({0.0f, 2.0f, 0.0f, 2.0f}, 0.5f) == 1.0f); // はみ出しは丸める

  auto s           = hard(20);
  s.pressure_size  = true;
  const int linear = column(drawn(s, 0.5f), 60);
  s.size_curve     = low;
  CHECK(column(drawn(s, 0.5f), 60) < linear);

  auto o             = hard(10);
  o.pressure_opacity = true;
  o.spacing          = 2.0f; // 重ならない
  const int a        = drawn(o, 0.5f).get(10, 32)[3];
  CHECK(a == doctest::Approx(128).epsilon(0.02));
  o.opacity_curve = low;
  CHECK(drawn(o, 0.5f).get(10, 32)[3] < a / 2);
}

TEST_CASE("brush: 流量はスタンプごとの濃さに掛かる") {
  auto s    = hard(10);
  s.spacing = 2.0f;
  s.flow    = 0.25f;
  CHECK(drawn(s).get(10, 32)[3] == 64);
  s.opacity = 0.5f;
  CHECK(drawn(s).get(10, 32)[3] == 32);
}

TEST_CASE("brush: アンチエイリアス。なしは2値、段階が強いほど中間の画素が増える") {
  const auto count = [](int level, float hardness) {
    auto s      = hard(11);
    s.antialias = level;
    s.hardness  = hardness;
    PaintDocument d(64, 64);
    const LayerId l = d.add_layer("a");
    VirtualPen{}.draw(d, l, s, {{32.3f, 32.6f, 1}});
    int half = 0, any = 0;
    for(int y = 0; y < 64; y++)
      for(int x = 0; x < 64; x++) {
        const int a = d.find(l)->img.get(x, y)[3];
        any += a > 0;
        half += a > 0 && a < 255;
      }
    return std::pair(half, any);
  };
  CHECK(count(0, 1.0f).first == 0);
  CHECK(count(0, 0.2f).first == 0); // 柔らかい先端も2値
  CHECK(count(0, 1.0f).second > 80);
  CHECK(count(1, 1.0f).first > 0);
  CHECK(count(2, 1.0f).first > count(1, 1.0f).first);
  CHECK(count(3, 1.0f).first > count(2, 1.0f).first);
  auto thin      = hard(1);
  thin.antialias = 0;
  CHECK(column(drawn(thin), 60) >= 1); // 1pxの線が途切れない
}

TEST_CASE("brush: 合成モードはストローク全体を下の画素に掛ける(重なりで濃くならない)。undoで戻る") {
  PaintDocument d(128, 64);
  const LayerId l = d.add_layer("a");
  auto base       = hard(30);
  base.color      = Vec4b{200, 100, 50, 255};
  VirtualPen{}.draw(d, l, base, VirtualPen::line(10, 32, 60, 32, 10));
  auto s    = hard(10);
  s.color   = Vec4b{128, 128, 128, 255};
  s.blend   = Blend_Mul;
  s.spacing = 0.05f;
  VirtualPen{}.draw(d, l, s, VirtualPen::line(10, 32, 110, 32, 10));
  const Vec4b on = d.find(l)->img.get(40, 32);
  CHECK(on[0] == 100); // 200*128/255を1回だけ
  CHECK(on[1] == 50);
  CHECK(on[3] == 255);
  CHECK(d.find(l)->img.get(100, 32)[0] == 128); // 透明な所は描画色のまま
  CHECK(d.find(l)->img.get(40, 20)[0] == 200);  // 線の外は変わらない
  undo_command();
  CHECK(d.find(l)->img.get(40, 32)[0] == 200);
  CHECK(d.find(l)->img.get(100, 32)[3] == 0);
  redo_command();
  CHECK(d.find(l)->img.get(40, 32)[0] == 100);

  // 透明ピクセルのロック中も同じ色で、透明な所は変わらない
  PaintDocument k(128, 64);
  const LayerId kl = k.add_layer("a");
  VirtualPen{}.draw(k, kl, base, VirtualPen::line(10, 32, 60, 32, 10));
  k.find(kl)->lock_alpha = true;
  VirtualPen{}.draw(k, kl, s, VirtualPen::line(10, 32, 110, 32, 10));
  CHECK(k.find(kl)->img.get(40, 32)[0] == 100);
  CHECK(k.find(kl)->img.get(100, 32)[3] == 0);

  // 消しゴムには効かない
  auto e   = hard(10);
  e.engine = "erase";
  auto e2  = e;
  e2.blend = Blend_Mul;
  PaintDocument a(128, 64), b(128, 64);
  const LayerId al = a.add_layer("a"), bl = b.add_layer("a");
  VirtualPen{}.draw(a, al, base, VirtualPen::line(10, 32, 60, 32, 10));
  VirtualPen{}.draw(b, bl, base, VirtualPen::line(10, 32, 60, 32, 10));
  VirtualPen{}.draw(a, al, e, VirtualPen::line(10, 32, 60, 32, 10));
  VirtualPen{}.draw(b, bl, e2, VirtualPen::line(10, 32, 60, 32, 10));
  CHECK(same(a.find(al)->img, b.find(bl)->img));
  while(undo_command()) {
  }
}

TEST_CASE("brush: 入り抜きは描き始めと終わりを細くする。抜きの分は終わるまで遅れて描く") {
  const auto plain = drawn(hard(20));
  auto s           = hard(20);
  s.taper_in       = 30;
  const auto in    = drawn(s);
  CHECK(column(in, 14) < column(plain, 14));
  CHECK(column(in, 60) == column(plain, 60));
  CHECK(column(in, 108) == column(plain, 108));

  s.taper_in     = 0;
  s.taper_out    = 30;
  const auto out = drawn(s);
  CHECK(column(out, 60) == column(plain, 60));
  CHECK(column(out, 106) < column(plain, 106));
  CHECK(column(out, 108) >= 1); // 終点の近くまで描く

  PaintDocument d(128, 64);
  const LayerId l = d.add_layer("a");
  REQUIRE(d.begin_stroke(l, s));
  for(int x = 10; x <= 110; x += 5) d.add_sample({(float)x, 32.0f, 1.0f});
  CHECK(column(d.find(l)->img, 70) > 0);
  CHECK(column(d.find(l)->img, 100) == 0); // まだ抜きの範囲
  d.end_stroke();
  CHECK(column(d.find(l)->img, 100) > 0);

  // 点を打っただけでも消えない。中止すれば何も残らない
  s.taper_in = 30;
  REQUIRE(d.begin_stroke(l, s));
  d.add_sample({64, 8, 1});
  CHECK(d.end_stroke() != nullptr);
  REQUIRE(d.begin_stroke(l, s));
  d.add_sample({20, 55, 1});
  d.add_sample({40, 55, 1});
  d.cancel_stroke();
  CHECK(column(d.find(l)->img, 30) == column(out, 30));
}

TEST_CASE("brush: 先端と紙質はassets/brushes/のファイル名で選ぶ。パスは受け付けない") {
  const auto files = list_brush_assets();
  REQUIRE_MESSAGE(std::find(files.begin(), files.end(), "tip_star.png") != files.end(), "assets submoduleを更新したか");
  CHECK(brush_asset("tip_star.png"));
  CHECK(brush_asset("tip_star.png") == brush_asset("tip_star.png"));
  for(const char* bad : {"", "../brushes/tip_star.png", "/etc/hostname", "a\\b.png", "C:x.png", "no_such.png"}) CHECK_FALSE(brush_asset(bad));

  const auto circle = drawn(hard(20));
  auto s            = hard(20);
  s.tip_file        = "tip_star.png";
  CHECK_FALSE(same(circle, drawn(s)));
  s.tip_file     = "";
  s.texture_file = "paper_grain.png";
  CHECK_FALSE(same(circle, drawn(s)));
  s.texture_file = "../secret.png";
  CHECK(same(circle, drawn(s)));
}

TEST_CASE("BrushLibrary: 名前変更、書き出しと読み込みで同じ線になる") {
  auto lib = BrushLibrary::standard();
  CHECK_FALSE(lib.rename("pen", "Gペン", ""));
  REQUIRE(lib.duplicate("pen", "Gペン"));
  CHECK_FALSE(lib.rename("pen", "Gペン のコピー", "Gペン"));
  REQUIRE(lib.rename("pen", "Gペン のコピー", "自作"));
  CHECK(lib.selected("pen")->name == "自作");

  BrushPreset& p     = *lib.selected("pen");
  BrushSettings& s   = p.current;
  s.size             = 24;
  s.opacity          = 0.7f;
  s.flow             = 0.6f;
  s.antialias        = 3;
  s.blend            = Blend_Screen;
  s.taper_in         = 12;
  s.taper_out        = 18;
  s.size_curve       = {0.8f, 0.1f, 0.9f, 0.4f};
  s.opacity_curve    = {0.1f, 0.6f, 0.4f, 0.9f};
  s.pressure_size    = true;
  s.pressure_opacity = true;
  s.tip_file         = "tip_chalk.png";
  s.texture_file     = "canvas_weave.png";
  s.size_jitter      = 0.3f;
  s.scatter          = 0.2f;
  s.seed             = 4000000000u;
  s.params.set<int32_t>("arm", 7);
  p.set_shown("flow", true);
  p.set_shown("size", false);
  const auto path = tmp("mu_subtool_test.json");
  REQUIRE(lib.export_preset("pen", "自作", path));
  CHECK_FALSE(lib.export_preset("pen", "無い", path));

  auto other = BrushLibrary::standard();
  CHECK(other.import_preset(path, "pencil", "鉛筆") == "自作");
  CHECK(other.import_preset(path, "pencil") == "自作 2");
  const BrushPreset& r = *other.of_tool("pencil")[1];
  CHECK(r.group == "鉛筆");
  CHECK(r.shows("flow"));
  CHECK_FALSE(r.shows("size"));
  CHECK(r.shows("opacity"));
  CHECK(r.current.seed == 4000000000u);
  CHECK(r.current.size_curve == s.size_curve);
  CHECK(r.current.blend == Blend_Screen);
  CHECK(cutil::get_or<int32_t>(r.current.params, "arm", 0) == 7);
  CHECK(same(drawn(s, 0.6f), drawn(r.current, 0.6f)));

  // ライブラリ全体の保存と読込
  other.color_set = {Vec4b{1, 2, 3, 255}};
  const auto all  = tmp("mu_subtool_lib_test.json");
  REQUIRE(other.save(all));
  BrushLibrary loaded;
  REQUIRE(loaded.load(all));
  CHECK(loaded.dump() == other.dump());
  REQUIRE(loaded.color_set.size() == 1);
  CHECK(loaded.color_set[0][2] == 3);
  std::filesystem::remove(path);
  std::filesystem::remove(all);
  while(undo_command()) {
  }
}

TEST_CASE("BrushLibrary: 壊れたファイルは読まず、範囲外の値は丸める") {
  const auto path   = tmp("mu_subtool_bad_test.json");
  auto lib          = BrushLibrary::standard();
  const auto before = lib.dump();
  for(const char* bad : {"", "{", "[]", "null", "{}", R"({"movutl_subtool":2,"preset":{}})", R"({"movutl_subtool":1,"preset":{"name":"","tool":"pen","initial":{},"current":{}}})", R"({"movutl_subtool":1,"preset":{"name":"a","tool":"pen","initial":{},"current":{"size":"big"}}})",
                         R"({"movutl_subtool":1,"preset":{"name":"a","tool":"pen","initial":{},"current":{"size":1e999}}})", R"({"movutl_subtool":1,"preset":{"name":"a","tool":"pen","initial":{},"current":5}})"}) {
    std::ofstream(path, std::ios::trunc) << bad;
    CHECK_MESSAGE(lib.import_preset(path, "pen").empty(), bad);
  }
  CHECK(lib.import_preset(path + ".none", "pen").empty());
  CHECK(lib.dump() == before);

  std::ofstream(path, std::ios::trunc) << R"({"movutl_subtool":1,"preset":{"name":"a","tool":"x","initial":{},"current":{
    "size":-5,"opacity":9,"spacing":-1,"particle_count":1e30,"stabilization":-1e30,"seed":-3,"antialias":99,"blend":-7,"flow":2,
    "taper_in":-1,"taper_out":1e20,"size_curve":[-3,9,5,-9],"opacity_curve":[1],"tip_file":"../../x.png","pattern_scale":0}}})";
  REQUIRE(lib.import_preset(path, "pen") == "a");
  BrushSettings s = lib.selected("pen")->current;
  CHECK(s.size == doctest::Approx(0.1f));
  CHECK(s.opacity == 1.0f);
  CHECK(s.spacing == 0.0f);
  CHECK(s.particle_count == 100);
  CHECK(s.stabilization == 0);
  CHECK(s.seed == 0);
  CHECK(s.antialias == 3);
  CHECK(s.blend == Blend_Alpha);
  CHECK(s.flow == 1.0f);
  CHECK(s.taper_in == 0.0f);
  CHECK(s.taper_out == 10000.0f);
  CHECK(s.size_curve == BrushCurve{0.0f, 2.0f, 1.0f, -1.0f});
  CHECK(s.opacity_curve == kLinearCurve);
  s.size = 8;
  PaintDocument d(32, 32);
  const LayerId l = d.add_layer("a");
  VirtualPen{}.draw(d, l, s, {{16, 16, 1}}); // 描いても壊れない
  std::filesystem::remove(path);
  while(undo_command()) {
  }
}

TEST_CASE("BrushLibrary: 旧版のmovutl_brushes.jsonが読め、追加した設定は既定値になる") {
  const auto path            = tmp("mu_old_brushes_test.json");
  const std::string settings = R"({"airbrush_rate":2.0,"angle":0.0,"angle_follow":false,"edge_darkening":0.5,"engine":"paint","hardness":1.0,"opacity":1.0,"params":"{}",
    "particle_count":8,"particle_size":0.2,"pattern_scale":1.0,"pressure_opacity":false,"pressure_size":true,"scatter":0.0,"seed":1,"size":33.0,"size_jitter":0.0,
    "spacing":0.1,"stabilization":40,"texture_depth":1.0,"texture_scale":1.0,"tip_name":"","tone_angle":0.785,"tone_pitch":6.0,"water_mix":0.5})";
  std::ofstream(path) << R"({"version":1,"selected":{"pen":"旧"},"presets":[{"name":"旧","group":"ペン","tool":"pen","pattern_file":"","initial":)" + settings + R"(,"current":)" + settings + "}]}";
  BrushLibrary lib;
  REQUIRE(lib.load(path));
  const BrushPreset& p = *lib.selected("pen");
  CHECK(p.current.size == 33);
  CHECK(p.current.stabilization == 40);
  CHECK(p.current.size_curve == kLinearCurve);
  CHECK(p.current.flow == 1.0f);
  CHECK(p.current.antialias == 2);
  CHECK(p.current.blend == Blend_Alpha);
  CHECK(p.current.taper_in == 0);
  CHECK(p.current.taper_out == 0);
  CHECK_FALSE(p.shown);
  CHECK(p.shows("size"));
  CHECK_FALSE(p.shows("flow"));
  CHECK(lib.color_set.size() == default_color_set().size());
  std::filesystem::remove(path);
}

TEST_CASE("brush_items: idは重複せず、描画方式ごとの項目だけが当てはまる") {
  std::set<std::string> ids;
  for(const auto& i : brush_items()) CHECK_MESSAGE(ids.insert(i.id).second, i.id);
  BrushSettings s;
  const auto applies = [&](const char* id) {
    for(const auto& i : brush_items())
      if(std::string_view(i.id) == id) return brush_item_applies(i, s);
    return false;
  };
  CHECK(applies("taper_in"));
  CHECK_FALSE(applies("water_mix"));
  CHECK_FALSE(applies("params"));
  s.engine = "watercolor";
  CHECK(applies("water_mix"));
}

TEST_CASE("ブラシプラグイン: 配置の違うビルドのテーブルは登録しない") {
  StrokePluginTable t;
  std::snprintf(t.name, sizeof(t.name), "abi_test");
  t.create = [](TiledImage*, const BrushSettings&) -> Stroke* { return nullptr; };
  t.abi    = kStrokeAbi - 8;
  CHECK_FALSE(detail::abi_register_stroke_plugin(&t));
  CHECK_FALSE(StrokeRegistry::Get().find("abi_test"));
}

TEST_CASE("wd_bezier_handle_editor: ハンドルをドラッグして曲線を変えられる") {
  ImGuiContext* prev = ImGui::GetCurrentContext();
  ImGuiContext* ctx  = ImGui::CreateContext();
  ImGui::SetCurrentContext(ctx);
  ImGuiIO& io    = ImGui::GetIO();
  io.IniFilename = nullptr;
  io.DisplaySize = ImVec2(400, 400);
  unsigned char* pixels;
  int w, h;
  io.Fonts->GetTexDataAsRGBA32(&pixels, &w, &h);
  BrushCurve curve = kLinearCurve;
  ImVec2 origin;
  const auto frame = [&] {
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(400, 400));
    ImGui::Begin("curve", nullptr, ImGuiWindowFlags_NoDecoration);
    origin = ImGui::GetCursorScreenPos();
    wd_bezier_handle_editor(curve, 200.0f);
    ImGui::Dummy(ImVec2(1, 1));
    ImGui::End();
    ImGui::EndFrame();
  };
  frame();
  frame();
  io.AddMousePosEvent(origin.x + 200.0f / 3, origin.y + 200.0f * 2 / 3); // 1つ目のハンドル
  frame();
  frame();
  io.AddMouseButtonEvent(0, true);
  frame();
  io.AddMousePosEvent(origin.x + 160, origin.y + 180);
  frame();
  frame();
  io.AddMouseButtonEvent(0, false);
  frame();
  CHECK(curve[0] == doctest::Approx(0.8f).epsilon(0.02));
  CHECK(curve[1] == doctest::Approx(0.1f).epsilon(0.05));
  CHECK(curve[2] == kLinearCurve[2]);
  ImGui::DestroyContext(ctx);
  ImGui::SetCurrentContext(prev);
}
