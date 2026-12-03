// アニメ(タイムライン、セル指定、オニオンスキン、PaintEntt)
#include "virtual_pen.hpp"
#include <cstdlib>
#include <doctest/doctest.h>
#include <filesystem>
#include <fstream>
#include <movutl/app/app.hpp>
#include <movutl/app/app_impl.hpp>
#include <movutl/asset/composition.hpp>
#include <movutl/asset/paint.hpp>
#include <movutl/asset/project.hpp>
#include <movutl/core/opencv_compat.hpp>
#include <movutl/gui/paint/editor_state.hpp>
#include <movutl/paint/paint_cache.hpp>
#include <movutl/plugin/plugin.hpp>
#include <movutl/render2d/renderer.hpp>
#include <sstream>

using namespace mu;
using mu::test::VirtualPen;
namespace fs = std::filesystem;

namespace {
const Vec4b kRed{255, 0, 0, 255}, kBlue{0, 0, 255, 255}, kBlack{0, 0, 0, 255};
const Vec4b kYellow{255, 220, 40, 255};

void clear_history() {
  while(undo_command()) {
  }
}
void box(PaintDocument& d, LayerId l, int x0, int y0, int x1, int y1, const Vec4b& c) {
  for(int y = y0; y < y1; y++)
    for(int x = x0; x < x1; x++) d.find(l)->img.at(x, y) = c;
  d.mark_changed();
}
Vec4b at_frame(const PaintDocument& d, int frame, int x, int y) {
  PixelBuffer8 b;
  d.composite_frame(b, frame);
  return b(x, y);
}
BrushSettings pen_brush(float size, const Vec4b& c = kBlack) {
  BrushSettings s;
  s.size          = size;
  s.hardness      = 1.0f;
  s.color         = c;
  s.pressure_size = false;
  return s;
}
fs::path fresh_dir(const char* name) {
  const fs::path p = fs::temp_directory_path() / name;
  fs::remove_all(p);
  fs::create_directories(p);
  return p;
}
std::string read_all(const fs::path& p) {
  std::ifstream f(p, std::ios::binary);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}
// アクティブコンポのframeを描いた時の1画素
Vec4b rendered(int frame, int x, int y) {
  auto* comp  = Composition::GetActiveComp();
  comp->frame = frame;
  auto img    = comp->render_current_frame_main_thread();
  return img->rgba(x, y);
}
Ref<Entity> first_paint() {
  for(auto& e : Project::Get()->entities)
    if(e->getType() == EntityType_Paint) return e;
  return nullptr;
}
PaintEntt* as_paint(const Ref<Entity>& e) { return static_cast<PaintEntt*>(e.get()); }
LayerId folder_of(const PaintDocument& d) { return d.root.children.at(0).id; }
} // namespace

TEST_CASE("PaintTimeline: セル指定と同じセルの使い回し、オニオンスキンの対象") {
  PaintTimeline t;
  t.set_exposure(1, 8, 30);
  t.set_exposure(1, 2, 10);
  t.set_exposure(1, 5, 20);
  t.set_exposure(1, 11, 10);  // 同じセルを複数の位置に指定する
  CHECK(t.cel_at(1, 0) == 0); // 最初の指定より前は何も表示しない
  CHECK(t.cel_at(1, 2) == 10);
  CHECK(t.cel_at(1, 4) == 10);
  CHECK(t.cel_at(1, 5) == 20);
  CHECK(t.cel_at(1, 100) == 10);
  CHECK(t.cel_at(2, 3) == 0);

  OnionSkin o;
  o.before = 2;
  o.after  = 2;
  auto c   = onion_cels(*t.track(1), 8, o); // 現在30。前は20,10、後は10(前と重複するので1回だけ)
  REQUIRE(c.size() == 2);
  CHECK(c.back().cel == 20); // 近いものほど後(上)に重ねる
  CHECK(c.back().opacity > c.front().opacity);
  CHECK(onion_cels(*t.track(1), 0, o).front().opacity > 0);

  t.set_exposure(1, 5, 0);
  CHECK(t.cel_at(1, 5) == 10);
  for(int f : {2, 8, 11}) t.set_exposure(1, f, 0);
  CHECK(t.tracks.empty());
}

TEST_CASE("PaintTimeline: 動画のフレームとの変換") {
  PaintTimeline t;
  t.fps         = 24;
  t.frame_count = 24;
  for(int i = 0; i < 24; i++) {
    CHECK(paint_frame_from_comp(i, 24, 0, t) == i);
    CHECK(comp_elapsed_from_paint(i, 24, 0, t) == i);
    // 30fpsや60fpsでも、変換して戻すと同じフレーム
    for(double fps : {30.0, 60.0, 29.97}) CHECK(paint_frame_from_comp(comp_elapsed_from_paint(i, fps, 0, t), fps, 0, t) == i);
  }
  CHECK(paint_frame_from_comp(5, 30, 0, t) == 4);
  CHECK(paint_frame_from_comp(30, 30, 0, t) == 23); // 末尾で止まる
  CHECK(paint_frame_from_comp(-3, 30, 0, t) == 0);
  CHECK(paint_frame_from_comp(2, 24, 10, t) == 12); // 開始フレーム
}

TEST_CASE("PaintDocument: アニメーションフォルダーは現在のセルだけを表示し、タイムラインの変更はundoできる") {
  clear_history();
  PaintDocument d(100, 80);
  const LayerId a  = d.add_layer("A", LayerKind::AnimationFolder);
  const LayerId c1 = d.add_layer("1", LayerKind::Raster, a), c2 = d.add_layer("2", LayerKind::Raster, a);
  box(d, c1, 10, 10, 20, 20, kRed);
  box(d, c2, 70, 10, 80, 20, kBlue);
  CHECK(d.pick(15, 15) == kRed); // タイムラインが無ければ全部表示
  CHECK(d.pick(75, 15) == kBlue);

  d.mark_saved();
  push_paint_edit(d.set_timeline(24, 8));
  REQUIRE(d.timeline());
  CHECK(d.modified());
  CHECK(d.pick(15, 15)[3] == 0);
  push_paint_edit(d.expose_cel(a, 1, c1));
  push_paint_edit(d.expose_cel(a, 3, c2));
  push_paint_edit(d.expose_cel(a, 5, c1));
  CHECK(d.expose_cel(a, 8, c1) == nullptr); // 範囲外
  CHECK(d.expose_cel(a, 0, a) == nullptr);  // 直下でない
  const bool red[]  = {false, true, true, false, false, true, true, true};
  const bool blue[] = {false, false, false, true, true, false, false, false};
  for(int f = 0; f < 8; f++) {
    CAPTURE(f);
    CHECK((at_frame(d, f, 15, 15)[3] != 0) == red[f]);
    CHECK((at_frame(d, f, 75, 15)[3] != 0) == blue[f]);
  }
  CHECK(d.frame() == 0); // composite_frameは表示中のフレームを変えない

  // フレームの移動は未保存にもundo対象にもしないが、表示は更新する
  d.mark_saved();
  const auto content = d.content_revision();
  const auto display = d.revision();
  d.set_frame(3);
  CHECK(d.content_revision() == content);
  CHECK(d.revision() != display);
  CHECK_FALSE(d.modified());
  CHECK(d.pick(75, 15) == kBlue);
  const auto same = d.revision();
  d.set_frame(4); // 同じ指定が続く
  CHECK(d.revision() == same);
  CHECK(d.hidden_by_timeline(c1));
  CHECK_FALSE(d.hidden_by_timeline(c2));
  CHECK(d.animation_folder_of(c1) == a);

  // オニオンスキンは表示用の合成にだけ出る
  PixelBuffer8 view;
  d.composite_dirty(view);
  CHECK(view(15, 15)[3] == 0);
  OnionSkin o;
  o.enabled = true;
  d.set_onion(o);
  d.composite_dirty(view);
  CHECK(view(15, 15)[3] > 0);
  CHECK(view(15, 15)[3] < 255);
  CHECK(view(15, 15)[2] > view(15, 15)[0]); // 赤いセルが「前の色」(青)で出る
  CHECK(view(75, 15) == kBlue);
  CHECK(d.pick(15, 15)[3] == 0);
  CHECK(at_frame(d, 4, 15, 15)[3] == 0);
  CHECK_FALSE(d.modified());
  d.set_onion(OnionSkin{});
  d.composite_dirty(view);
  CHECK(view(15, 15)[3] == 0);

  // 移動と削除
  CHECK(d.move_exposure(a, 4, 6) == nullptr); // 指定の開始位置ではない
  CHECK(d.erase_exposure(a, 4) == nullptr);
  push_paint_edit(d.move_exposure(a, 3, 2));
  CHECK(d.timeline()->cel_at(a, 2) == c2);
  CHECK(d.timeline()->cel_at(a, 1) == c1);
  push_paint_edit(d.erase_exposure(a, 2));
  CHECK(d.timeline()->cel_at(a, 3) == c1);
  REQUIRE(undo_command());
  CHECK(d.timeline()->cel_at(a, 3) == c2);
  while(can_undo()) undo_command();
  CHECK_FALSE(d.timeline());
  while(can_redo()) redo_command();
  REQUIRE(d.timeline());
  CHECK(d.timeline()->cel_at(a, 3) == c1);

  // 新しいセルはレイヤーと指定をまとめて1回で戻せる
  push_paint_edit(d.add_cel(a, 7, "3"));
  const LayerId c3 = d.timeline()->cel_at(a, 7);
  REQUIRE(d.find(c3));
  CHECK(d.find(a)->children.size() == 3);
  REQUIRE(undo_command());
  CHECK_FALSE(d.find(c3));
  CHECK(d.timeline()->cel_at(a, 7) == c1);

  // フォルダーを複製するとセル指定も複製される
  push_paint_edit(d.duplicate_layer(a));
  const LayerId copy = d.root.children.back().id;
  REQUIRE(copy != a);
  const LayerId copied = d.timeline()->cel_at(copy, 1);
  CHECK(d.locate(copied)->parent == copy);
  CHECK(d.timeline()->cel_at(a, 1) == c1);
  REQUIRE(undo_command());
  CHECK(d.timeline()->track(copy) == nullptr);
  clear_history();
}

TEST_CASE("mup: タイムラインが保存され、タイムラインの無い文書は版2のまま") {
  const fs::path dir     = fresh_dir("movutl_anim_mup");
  const std::string file = (dir / "a.mup").string();
  PaintDocument d(64, 64);
  const LayerId a = d.add_layer("A", LayerKind::AnimationFolder);
  const LayerId c = d.add_layer("1", LayerKind::Raster, a);
  REQUIRE(d.save(file));
  CHECK(read_all(file).find("\"version\":2") != std::string::npos);
  d.set_timeline(12, 36);
  d.expose_cel(a, 0, c);
  d.expose_cel(a, 30, c);
  REQUIRE(d.save(file));
  CHECK(read_all(file).find("\"version\":3") != std::string::npos);
  auto r = PaintDocument::load(file);
  REQUIRE(r);
  REQUIRE(r->timeline());
  CHECK(*r->timeline() == *d.timeline());
  fs::remove_all(dir);
}

TEST_CASE("PaintEditorState: アニメ操作とセル指定の無いフレームでの描画") {
  clear_history();
  PaintEditorState s;
  REQUIRE(s.new_document(100, 100));
  CHECK_FALSE(s.toggle_play()); // タイムラインが無い
  REQUIRE(s.add_animation_folder());
  REQUIRE(s.doc()->timeline());
  const LayerId a = s.animation_folder();
  CHECK(s.doc()->find(a)->name == "A");
  CHECK(s.active_layer() == a);
  REQUIRE(s.add_cel());
  const LayerId c1 = s.active_layer();
  CHECK(s.doc()->find(c1)->name == "1");
  REQUIRE(s.set_frame(4));
  REQUIRE(s.add_cel());
  const LayerId c2 = s.active_layer();
  CHECK(s.doc()->find(c2)->name == "2");
  // フレームを移動すると、表示中のセルが編集レイヤーになる
  s.set_frame(1);
  CHECK(s.active_layer() == c1);
  s.step_frame(+3);
  CHECK(s.active_layer() == c2);

  const auto stroke = [&](float y) {
    if(!s.pointer({{20, y, 1}, PenPhase::Down})) return false;
    s.pointer({{60, y, 1}, PenPhase::Move});
    s.pointer({{60, y, 1}, PenPhase::Up});
    return true;
  };
  REQUIRE(stroke(50));
  CHECK(s.doc()->find(c2)->img.tile_count() > 0);
  CHECK(s.doc()->find(c1)->img.tile_count() == 0);

  // 表示されていないセルを選んでいると描けない
  s.set_active_layer(c1);
  CHECK_FALSE(stroke(20));
  CHECK_FALSE(s.fill());
  CHECK_FALSE(s.begin_transform());
  CHECK(s.doc()->find(c1)->img.tile_count() == 0);
  REQUIRE(s.tools.select("eyedropper"));
  CHECK(stroke(20)); // 画素を変えないツールは使える
  REQUIRE(s.tools.select("pen"));

  // セル指定の無いフレーム
  s.set_frame(0);
  REQUIRE(s.erase_exposure(a));
  CHECK(s.doc()->timeline()->cel_at(a, 0) == 0);
  CHECK_FALSE(stroke(20));
  REQUIRE(s.expose_cel(a, c2)); // 同じセルを別のフレームにも指定する
  CHECK(s.active_layer() == c2);
  CHECK(stroke(80));
  REQUIRE(s.move_exposure(a, 4, 6));
  CHECK(s.doc()->timeline()->cel_at(a, 6) == c2);

  // 描画中はフレームを変えられない
  REQUIRE(s.pointer({{20, 20, 1}, PenPhase::Down}));
  CHECK_FALSE(s.set_frame(3));
  CHECK_FALSE(s.toggle_play());
  s.cancel();

  // 再生はfpsで進んで繰り返し、描き始めると止まる
  s.set_frame(22);
  REQUIRE(s.toggle_play());
  s.tick(1.5f / 24);
  CHECK(s.doc()->frame() == 23);
  s.tick(1.0f / 24);
  CHECK(s.doc()->frame() == 0);
  stroke(30);
  CHECK_FALSE(s.playing());
  clear_history();
}

TEST_CASE("PaintEntt: コンポへの合成、キャッシュの無効化、プロジェクトの保存と読み込み、文書の共有") {
  clear_history();
  detail::activate_all_plugins();
  const fs::path dir     = fresh_dir("movutl_anim_project");
  const std::string json = (dir / "proj.json").string();
  Project::New(64, 48, 24);
  REQUIRE(add_new_track("paint", EntityType_Paint, 0, 23));
  Ref<Entity> e = first_paint();
  REQUIRE(e);
  PaintEntt* p = as_paint(e);
  auto doc     = p->document();
  REQUIRE(doc);
  CHECK(doc->width() == 64);
  CHECK(doc->timeline()->fps == 24);
  CHECK(doc->timeline()->frame_count == 24);
  CHECK_FALSE(has_unsaved_project_paint()); // 白紙

  const LayerId a = folder_of(*doc);
  for(int f = 0; f < 24; f++) {
    if(f) doc->add_cel(a, f, std::to_string(f + 1));
    box(*doc, doc->timeline()->cel_at(a, f), f * 2, 10, f * 2 + 2, 20, kRed);
  }
  invalidate_changed_paint();
  for(int f = 0; f < 24; f++) {
    CAPTURE(f);
    CHECK(rendered(f, f * 2, 15) == kRed);
    CHECK(rendered(f, (f * 2 + 10) % 48, 15) == kBlack);
  }
  // 編集するとキャッシュ済みのフレームが描き直される
  box(*doc, doc->timeline()->cel_at(a, 0), 0, 30, 4, 34, kBlue);
  CHECK(rendered(0, 1, 31) == kBlack);
  invalidate_changed_paint();
  CHECK(rendered(0, 1, 31) == kBlue);

  // 描画中にキャッシュされた線も、中止すれば消える(revisionは開始前に戻るので未保存の状態も変わらない)
  const bool unsaved = p->unsaved();
  REQUIRE(doc->begin_stroke(doc->timeline()->cel_at(a, 0), pen_brush(6, kYellow)));
  doc->add_sample({40, 40, 1});
  Composition::GetActiveComp()->invalidate_cache_all(); // 描画中に別の理由でフレームが描き直される
  CHECK(rendered(0, 40, 40) == kYellow);
  doc->cancel_stroke();
  invalidate_changed_paint();
  CHECK(rendered(0, 40, 40) == kBlack);
  CHECK(p->unsaved() == unsaved);

  // 位置の変換が効く
  p->pos_ = Vec3(0, 20, 0);
  p->store_xform_to_anim(0);
  Composition::GetActiveComp()->invalidate_cache_all();
  CHECK(rendered(0, 0, 35) == kRed);
  p->pos_ = Vec3(0, 0, 0);
  p->store_xform_to_anim(0);

  // 複製は同じ文書を使う
  auto clone = duplicate_asset(e);
  REQUIRE(clone);
  CHECK(as_paint(clone)->document() == doc);

  // 保存するとプロジェクトの隣に.mupが作られ、相対パスで参照する
  CHECK(has_unsaved_project_paint());
  REQUIRE(Project::Save(json.c_str()));
  CHECK_FALSE(has_unsaved_project_paint());
  CHECK(fs::exists(dir / "proj_paint1.mup"));
  CHECK(p->path_ == paint_normalize_path((dir / "proj_paint1.mup").string()));
  CHECK(read_all(json).find("\"proj_paint1.mup\"") != std::string::npos);
  CHECK(read_all(json).find(dir.string()) == std::string::npos);

  // フォルダーごと移動しても開ける
  const fs::path moved = fs::temp_directory_path() / "movutl_anim_project_moved";
  fs::remove_all(moved);
  fs::rename(dir, moved);
  doc.reset();
  clone = nullptr;
  e     = nullptr;
  Project::New(8, 8, 1);
  REQUIRE(Project::Load((moved / "proj.json").string().c_str()));
  e = first_paint();
  REQUIRE(e);
  p   = as_paint(e);
  doc = p->document();
  REQUIRE(doc);
  REQUIRE(doc->timeline());
  CHECK(rendered(5, 10, 15) == kRed);
  CHECK(rendered(23, 46, 15) == kRed);

  // ペイント画面は同じ文書を共有し、フレーム位置を合わせる
  PaintEditorState s;
  auto* comp  = Composition::GetActiveComp();
  comp->frame = 10;
  REQUIRE(s.attach(e));
  CHECK(s.doc() == doc.get());
  CHECK(s.shared());
  CHECK(s.doc()->frame() == 10);
  s.set_frame(3);
  CHECK(comp->frame == 3);
  comp->frame = 7;
  s.tick(0.0f);
  CHECK(s.doc()->frame() == 7);
  PaintEditorState other;
  REQUIRE(other.open(p->path_));
  CHECK(other.doc() == doc.get());

  // 文書を保存できなければプロジェクトも保存しない
  box(*doc, doc->timeline()->cel_at(a, 0), 0, 40, 4, 44, kBlue);
  const std::string before = read_all(moved / "proj.json");
  fs::create_directory(moved / "proj_paint1.mup.tmp"); // 一時ファイルを作れなくする
  p->start_frame_ = 1;
  CHECK_FALSE(Project::Save((moved / "proj.json").string().c_str()));
  CHECK(read_all(moved / "proj.json") == before);
  CHECK(doc->modified());
  CHECK_FALSE(open_project((moved / "proj.json").string().c_str())); // 未保存のペイントを捨てない
  CHECK(first_paint() == e);
  fs::remove(moved / "proj_paint1.mup.tmp");
  REQUIRE(Project::Save((moved / "proj.json").string().c_str()));
  CHECK_FALSE(doc->modified());

  // 別名で保存すると、クリップは元のファイルのまま
  REQUIRE(s.save_as((moved / "copy.mup").string()));
  box(*doc, doc->timeline()->cel_at(a, 0), 20, 40, 24, 44, kBlue);
  auto original = p->document();
  REQUIRE(original);
  CHECK(original != doc);
  CHECK(original->find(original->timeline()->cel_at(a, 0))->img.get(21, 41)[3] == 0);

  // 共有していない文書は開き直すとファイルの内容になる
  PaintEditorState solo;
  REQUIRE(solo.new_document(16, 16));
  const std::string single = (moved / "solo.mup").string();
  REQUIRE(solo.save_as(single));
  const LayerId layer = solo.active_layer();
  box(*solo.doc(), layer, 0, 0, 4, 4, kRed);
  REQUIRE(solo.open(single));
  CHECK(solo.doc()->find(layer)->img.get(1, 1)[3] == 0);

  Project::New(8, 8, 1);
  fs::remove_all(moved);
  clear_history();
}

// MOVUTL_TEST_OUTを指定すると書き出し結果を残す
TEST_CASE("PaintEntt: 24コマの手描きアニメをPNG連番と動画に書き出せる") {
  clear_history();
  detail::init_external_plugins();
  const char* keep   = std::getenv("MOVUTL_TEST_OUT");
  const fs::path dir = keep ? fs::path(keep) : fresh_dir("movutl_anim_export");
  fs::create_directories(dir);
  Project::New(320, 180, 24);
  REQUIRE(add_new_track("paint", EntityType_Paint, 0, 23));
  auto doc        = as_paint(first_paint())->document();
  const LayerId a = folder_of(*doc);
  const VirtualPen pen;
  const auto ball_x = [](int f) { return 30.0f + f * 11.0f; };
  const auto ball_y = [](int f) { return 140.0f - std::abs(std::sin(f * 3.14159265f / 8)) * 100.0f; };
  for(int f = 0; f < 24; f++) {
    if(f) doc->add_cel(a, f, std::to_string(f + 1));
    pen.draw(*doc, doc->timeline()->cel_at(a, f), pen_brush(6, kYellow), VirtualPen::spiral(ball_x(f), ball_y(f), 0, 16, 5, 200));
  }

  auto* comp = Composition::GetActiveComp();
  CPURenderer renderer;
  std::vector<Ref<Image>> frames(24);
  for(int f = 0; f < 24; f++) {
    REQUIRE(renderer.render_frame(comp, f, frames[f]));
    CHECK(frames[f]->rgba((int)ball_x(f), (int)ball_y(f)) == kYellow);
    CHECK(frames[f]->rgba((int)ball_x((f + 12) % 24), 5) == kBlack);
  }

  int written = 0;
  for(auto& plg : detail::AppMain::Get()->output_plugins) {
    const std::string name = plg.name;
    const bool png         = name == "PNG Image/Sequence";
    std::string ext;
    for(const char* x : plg.extensions)
      if(x && std::string(x) == (png ? "png" : "mp4")) ext = x;
    if(ext.empty()) continue;
    REQUIRE(plg.fn_init(&plg.props, &plg.defaults));
    void* h = plg.fn_open((dir / ("anim." + ext)).string().c_str(), 320, 180, 24.0f, 0, 0, plg.defaults);
    REQUIRE(h);
    for(int f = 0; f < 24; f++) CHECK(plg.fn_write_frame(h, frames[f].get(), f));
    CHECK(plg.fn_close(h));
    written++;
  }
  CHECK(written == 2);
  const cv::Mat png = cv::imread((dir / "anim_000012.png").string());
  REQUIRE_FALSE(png.empty());
  CHECK(png.at<cv::Vec3b>((int)ball_y(12), (int)ball_x(12)) == cv::Vec3b(40, 220, 255));
  cv::VideoCapture video((dir / "anim.mp4").string());
  REQUIRE(video.isOpened());
  cv::Mat frame;
  int n = 0;
  while(video.read(frame)) {
    const auto px = frame.at<cv::Vec3b>((int)ball_y(n), (int)ball_x(n));
    CHECK(px[2] > 180); // 圧縮されるので大まかに黄色
    CHECK(px[0] < 120);
    n++;
  }
  CHECK(n == 24);
  CHECK(Project::Save((dir / "anim.json").string().c_str())); // GUIでの確認にも使う

  Project::New(8, 8, 1);
  if(!keep) fs::remove_all(dir);
  clear_history();
}
