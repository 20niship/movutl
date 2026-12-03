// ライトテーブル、2Dカメラ、タイムラインの音声、書き出し、XDTS
#include <cmath>
#include <cstdlib>
#include <doctest/doctest.h>
#include <filesystem>
#include <fstream>
#include <movutl/app/app.hpp>
#include <movutl/app/app_impl.hpp>
#include <movutl/asset/project.hpp>
#include <movutl/asset/shape.hpp>
#include <movutl/asset/text.hpp>
#include <movutl/audio/audio_mixer.hpp>
#include <movutl/core/opencv_compat.hpp>
#include <movutl/gui/paint/anim_export.hpp>
#include <movutl/gui/paint/cel_timeline_panel.hpp>
#include <movutl/gui/paint/editor_state.hpp>
#include <movutl/paint/paint_document.hpp>
#include <movutl/paint/xdts.hpp>
#include <movutl/plugin/plugin.hpp>
#include <sstream>

using namespace mu;
namespace fs = std::filesystem;

namespace {
const Vec4b kRed{255, 0, 0, 255}, kGreen{0, 255, 0, 255}, kWhite{255, 255, 255, 255};

void box(PaintDocument& d, LayerId l, int x0, int y0, int x1, int y1, const Vec4b& c) {
  for(int y = y0; y < y1; y++)
    for(int x = x0; x < x1; x++) d.find(l)->img.at(x, y) = c;
  d.mark_changed();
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
// 440Hzの1秒のモノラルWAV
void write_wav(const fs::path& p) {
  const int rate = 8000, n = rate;
  std::ofstream f(p, std::ios::binary);
  const auto u32 = [&](uint32_t v) { f.write((const char*)&v, 4); };
  const auto u16 = [&](uint16_t v) { f.write((const char*)&v, 2); };
  f << "RIFF";
  u32(36 + n * 2);
  f << "WAVEfmt ";
  u32(16), u16(1), u16(1), u32(rate), u32(rate * 2), u16(2), u16(16);
  f << "data";
  u32(n * 2);
  for(int i = 0; i < n; i++) u16((uint16_t)(int16_t)(12000 * std::sin(i * 440 * 6.2831853 / rate)));
}
} // namespace

TEST_CASE("ライトテーブル: 表示にだけ下に敷き、書き出しとpick()と保存に含めない") {
  PaintDocument d(128, 96);
  const LayerId paper = d.add_layer("用紙", LayerKind::Paper);
  const LayerId a     = d.add_layer("A", LayerKind::AnimationFolder);
  const LayerId c1 = d.add_layer("1", LayerKind::Raster, a), c2 = d.add_layer("2", LayerKind::Raster, a);
  box(d, c1, 10, 10, 30, 30, Vec4b(0, 0, 0, 255));
  box(d, c2, 20, 20, 40, 40, kRed);
  d.set_timeline(24, 4);
  d.expose_cel(a, 0, c2);
  d.mark_saved();
  PixelBuffer8 view;
  d.composite_dirty(view);
  CHECK(view(15, 15) == d.find(paper)->color);

  LightItem item;
  item.cel     = c1;
  item.opacity = 1.0f;
  item.tint    = true;
  item.color   = Vec4b(0, 0, 255, 255);
  PixelBuffer8 ref(4, 4);
  ref.fill(kGreen);
  LightItem image;
  image.image           = place_light_image(ref, 128, 96); // 中央(62..66, 46..50)
  image.opacity         = 1.0f;
  const uint64_t before = d.revision(), content = d.content_revision();
  d.set_light_table({item, image});
  CHECK(d.revision() != before);
  CHECK(d.content_revision() == content);
  CHECK_FALSE(d.modified());
  d.composite_dirty(view);
  CHECK(view(15, 15) == Vec4b(0, 0, 255, 255)); // 黒い線が指定色で用紙の上に出る
  CHECK(view(25, 25) == kRed);                  // 現在のセルの下
  CHECK(view(63, 47) == kGreen);
  CHECK(d.pick(15, 15) == kWhite);
  PixelBuffer8 out;
  d.composite_frame(out, 0, Vec4b(), false);
  CHECK(out(15, 15) == kWhite);
  d.show_light_table(false); // 再生中
  d.composite_dirty(view);
  CHECK(view(15, 15) == kWhite);
}

TEST_CASE("2Dカメラ: キーを補間して書き出しに反映し、undoできて.mupに保存される") {
  const fs::path dir = fresh_dir("movutl_camera");
  auto d             = std::make_shared<PaintDocument>(100, 80);
  const LayerId a    = d->add_layer("A", LayerKind::AnimationFolder);
  const LayerId c    = d->add_layer("1", LayerKind::Raster, a);
  box(*d, c, 40, 30, 60, 50, kRed); // 中央の20x20
  d->set_timeline(24, 11);
  d->expose_cel(a, 0, c);
  const std::string v3 = (dir / "v3.mup").string();
  REQUIRE(d->save(v3));
  CHECK(read_all(v3).find("\"version\":3") != std::string::npos);

  PaintTimeline next = *d->timeline();
  next.camera.emplace();
  next.camera->set_key(10, {20, 0, 0.5f, 0}); // 右へ20、枠を半分(2倍に映る)
  auto edit = d->edit_timeline("カメラ", next);
  REQUIRE(edit);
  CHECK(d->timeline()->camera->pose(5) == CameraPose{10, 0, 0.75f, 0});

  PixelBuffer8 out;
  render_paint_frame(*d, out, 0);
  CHECK(out(40, 30) == kRed);
  CHECK(out(39, 30)[3] == 0);
  render_paint_frame(*d, out, 10); // 箱の中心はキャンバスで(-20,0)だけ枠の中心から離れ、2倍になる
  CHECK(out(10, 40) == kRed);
  CHECK(out(28, 58) == kRed);
  CHECK(out(35, 40)[3] == 0);
  PixelBuffer8 canvas;
  d->composite_frame(canvas, 10);
  CHECK(canvas(40, 30) == kRed); // 編集中のキャンバスはカメラを通さない

  // 回転: 時計回りの枠を通すと絵は反時計回りに映る
  CameraPose turned{0, 0, 1, 90};
  PixelBuffer8 src(100, 80), rot;
  src(70, 40) = kRed;
  apply_camera(src, rot, turned);
  CHECK(rot(50, 19) == kRed);

  edit->undo();
  CHECK_FALSE(d->timeline()->camera);
  edit->redo();
  REQUIRE(d->timeline()->camera);

  next = *d->timeline();
  next.camera->clip.set_ease_type(0, EaseInOutSine);
  d->edit_timeline("補間", next);
  const std::string v4 = (dir / "v4.mup").string();
  REQUIRE(d->save(v4));
  CHECK(read_all(v4).find("\"version\":4") != std::string::npos);
  auto loaded = PaintDocument::load(v4);
  REQUIRE(loaded);
  CHECK(*loaded->timeline() == *d->timeline());
  auto old = PaintDocument::load(v3);
  REQUIRE(old);
  CHECK_FALSE(old->timeline()->camera);
  fs::remove_all(dir);
}

TEST_CASE("タイムラインの音声: .mupに相対パスで保存し、書き出し用にミックスできる") {
  detail::init_external_plugins();
  const fs::path dir = fresh_dir("movutl_audio_track");
  fs::create_directories(dir / "sound");
  write_wav(dir / "sound" / "a.wav");
  auto d = std::make_shared<PaintDocument>(32, 32);
  d->set_timeline(8, 16);
  PaintTimeline next = *d->timeline();
  next.audio         = {{(dir / "sound" / "a.wav").string(), 4, 0.5f}};
  auto edit          = d->edit_timeline("音声", next);
  REQUIRE(edit);
  const std::string mup = (dir / "a.mup").string();
  REQUIRE(d->save(mup));
  CHECK(read_all(mup).find("sound/a.wav") != std::string::npos);
  CHECK(read_all(mup).find(dir.string()) == std::string::npos);
  auto loaded = PaintDocument::load(mup);
  REQUIRE(loaded);
  CHECK(*loaded->timeline() == *d->timeline());

  const ExportSource s = make_paint_export_source(d, true);
  REQUIRE(s.audio);
  const auto peak = [&](int frame) {
    std::vector<int16_t> pcm;
    s.audio(frame, pcm);
    REQUIRE(!pcm.empty());
    int m = 0;
    for(int16_t v : pcm) m = std::max(m, std::abs((int)v));
    return m;
  };
  CHECK(peak(0) == 0);   // 開始フレームより前
  CHECK(peak(5) > 3000); // 音量50%
  CHECK(peak(5) < 9000);
  CHECK(peak(13) == 0); // 1秒(8コマ)で終わる
  const PaintAudio& view = paint_audio(*d->timeline());
  REQUIRE(view.clips.size() == 1);
  CHECK(view.clips[0]->fend_ == 11);
  CHECK(!view.clips[0]->waveform().levels.empty());
  fs::remove_all(dir);
}

TEST_CASE("書き出し: 連番画像はカメラを通したRGBAで、透明の使えない形式は白地") {
  auto d          = std::make_shared<PaintDocument>(64, 48);
  const LayerId a = d->add_layer("A", LayerKind::AnimationFolder);
  const LayerId c = d->add_layer("1", LayerKind::Raster, a);
  box(*d, c, 0, 0, 10, 10, kRed);
  CHECK_FALSE(make_paint_export_source(d, true).video); // タイムラインが無い
  d->set_timeline(24, 3);
  d->expose_cel(a, 1, c);
  const ExportSource s = make_paint_export_source(d, true);
  CHECK(s.fend == 2);
  CHECK(s.framerate == 24);
  CHECK_FALSE(s.audio);
  Ref<Image> img;
  REQUIRE(s.video(1, img));
  CHECK(img->rgba(5, 5) == kRed);
  CHECK(img->rgba(20, 20)[3] == 0);
  const ExportSource opaque = make_paint_export_source(d, false);
  REQUIRE(opaque.video(0, img));
  CHECK(img->rgba(5, 5) == kWhite);
}

TEST_CASE("XDTS: 書き出して読み戻すと同じセル指定になり、1回のundoで戻る") {
  const fs::path dir     = fresh_dir("movutl_xdts");
  const std::string file = (dir / "cut1.xdts").string();
  PaintDocument d(16, 16);
  const LayerId a = d.add_layer("A", LayerKind::AnimationFolder), b = d.add_layer("B", LayerKind::AnimationFolder);
  const LayerId a1 = d.add_layer("1", LayerKind::Raster, a), a2 = d.add_layer("2", LayerKind::Raster, a), b1 = d.add_layer("1", LayerKind::Raster, b);
  CHECK_FALSE(export_xdts(d, file)); // タイムラインが無い
  d.set_timeline(24, 12);
  d.expose_cel(a, 0, a1);
  d.expose_cel(a, 4, a2);
  REQUIRE(d.expose_cel(a, 8, kEmptyCel));
  d.expose_cel(b, 3, b1);
  CHECK(d.timeline()->cel_at(a, 9) == kEmptyCel);
  REQUIRE(export_xdts(d, file));
  const std::string text = read_all(file);
  CHECK(text.rfind("exchangeDigitalTimeSheet Save Data\n", 0) == 0);
  CHECK(text.find("SYMBOL_NULL_CELL") != std::string::npos);

  // 同じ文書へは変化なし
  std::string error;
  CHECK_FALSE(import_xdts(d, file, &error));
  CHECK_FALSE(error.empty());

  // 空の文書へはフォルダーとセルを作る
  PaintDocument e(16, 16);
  e.add_layer("下絵");
  auto edit = import_xdts(e, file, &error);
  REQUIRE(edit);
  REQUIRE(e.timeline());
  CHECK(e.timeline()->frame_count == 12);
  const auto names = [&](const PaintDocument& doc, const char* folder, int frame) -> std::string {
    for(const auto& L : doc.root.children) {
      if(L.name != folder) continue;
      const LayerId cel = doc.timeline()->cel_at(L.id, frame);
      if(cel == kEmptyCel) return "x";
      return cel ? doc.find(cel)->name : "-";
    }
    return "?";
  };
  for(int f = 0; f < 12; f++) {
    CHECK(names(e, "A", f) == names(d, "A", f));
    CHECK(names(e, "B", f) == names(d, "B", f));
  }
  CHECK(e.root.children.at(1).name == "A"); // 列の順は下から
  edit->undo();
  CHECK_FALSE(e.timeline());
  CHECK(e.root.children.size() == 1);
  edit->redo();
  CHECK(e.root.children.size() == 3);
  CHECK(names(e, "A", 4) == "2");

  // 空セルは.mupでも保たれる
  const std::string mup = (dir / "a.mup").string();
  REQUIRE(d.save(mup));
  CHECK(*PaintDocument::load(mup)->timeline() == *d.timeline());

  // 壊れたファイルは何も変えない
  std::ofstream(dir / "bad.xdts") << "exchangeDigitalTimeSheet Save Data\n{\"timeTables\":[{\"duration\":\"x\"}]}";
  const uint64_t revision = e.content_revision();
  CHECK_FALSE(import_xdts(e, (dir / "bad.xdts").string(), &error));
  CHECK_FALSE(import_xdts(e, (dir / "none.xdts").string(), &error));
  CHECK(e.content_revision() == revision);
  fs::remove_all(dir);
}

// MOVUTL_TEST_OUTを指定すると、GUI確認用の.mupと色確認用のプロジェクトを作る
TEST_CASE("GUI確認用の素材を作る") {
  const char* out = std::getenv("MOVUTL_TEST_OUT");
  if(!out) return;
  detail::init_external_plugins();
  const fs::path dir = out;
  fs::create_directories(dir);
  write_wav(dir / "tone.wav");
  auto d = std::make_shared<PaintDocument>(640, 360);
  d->add_layer("用紙", LayerKind::Paper);
  const LayerId a     = d->add_layer("A", LayerKind::AnimationFolder);
  const LayerId guide = d->add_layer("下絵");
  box(*d, guide, 0, 0, 0, 0, kRed);
  d->set_timeline(24, 24);
  const Vec4b colors[3] = {Vec4b(230, 40, 40, 255), Vec4b(250, 160, 20, 255), Vec4b(30, 90, 230, 255)};
  for(int i = 0; i < 3; i++) {
    const LayerId c = d->add_layer(std::to_string(i + 1), LayerKind::Raster, a);
    box(*d, c, 120 + i * 150, 130, 220 + i * 150, 230, colors[i]);
    d->expose_cel(a, i * 6, c);
  }
  d->expose_cel(a, 18, kEmptyCel);
  PaintTimeline next = *d->timeline();
  next.camera.emplace();
  next.camera->set_key(0, {0, 0, 0.8f, 0});
  next.camera->set_key(12, {80, 20, 0.6f, 10});
  next.audio = {{(dir / "tone.wav").string(), 2, 1.0f}};
  d->edit_timeline("sample", next);
  REQUIRE(d->save((dir / "sample.mup").string()));

  Project::New(640, 360, 24);
  const std::string png = (dir / "orange_blue.png").string();
  cv::Mat m(120, 240, CV_8UC3, cv::Scalar(20, 120, 230)); // 左が橙、右が青
  m(cv::Rect(120, 0, 120, 120)).setTo(cv::Scalar(230, 90, 30));
  REQUIRE(cv::imwrite(png, m));
  auto* comp    = Composition::GetActiveComp();
  auto image    = add_new_image_track("image", png.c_str(), 0, 23);
  image->pos_   = Vec3(-150, -90, 0);
  auto shape    = add_new_shape_track("rect", 0, 23, ShapeType_Rect);
  shape->size_  = Vec2(120, 120);
  shape->pos_   = Vec3(100, -90, 0);
  shape->color_ = Vec4b(230, 40, 40, 255);
  auto text     = add_new_text_track("黄色の文字", 0, 23);
  text->text    = "黄色 YELLOW";
  text->color_  = Vec4b(255, 220, 40, 255);
  text->pos_    = Vec3(0, 90, 0);
  comp->invalidate_cache_all();
  REQUIRE(export_current_frame_png((dir / "color_export.png").string().c_str()));
  REQUIRE(Project::Save((dir / "color.json").string().c_str()));
  Project::New(8, 8, 1);
}

TEST_CASE("2Dカメラとライトテーブル: 切り抜き・キャンバスサイズ・画像解像度で絵との位置を保ち、undoで戻る") {
  PaintDocument d(100, 80);
  const LayerId a = d.add_layer("A", LayerKind::AnimationFolder);
  const LayerId c = d.add_layer("1", LayerKind::Raster, a);
  box(d, c, 60, 40, 70, 50, kRed); // 枠の中心(右へ15、下へ5)にある箱
  d.set_timeline(24, 4);
  d.expose_cel(a, 0, c);
  PaintTimeline next = *d.timeline();
  next.camera.emplace();
  next.camera->set_key(0, {15, 5, 0.2f, 0}); // 20x16の枠で箱を映す
  d.edit_timeline("カメラ", next);
  PixelBuffer8 ref(100, 80);
  ref(65, 45) = kGreen;
  LightItem image;
  image.image = std::make_shared<PixelBuffer8>(ref);
  d.set_light_table({image});

  PixelBuffer8 before;
  render_paint_frame(d, before, 0);
  const auto check = [&](int w, int h, float x, float y) {
    CHECK(d.width() == w);
    const CameraPose p = d.timeline()->camera->pose(0);
    CHECK(p.x == doctest::Approx(x));
    CHECK(p.y == doctest::Approx(y));
  };
  // 切り抜き(左上を20,10削る)
  auto crop = d.resize_canvas(60, 50, -20, -10, "切り抜き");
  REQUIRE(crop);
  check(60, 50, 15 + 50 - 20 - 30, 5 + 40 - 10 - 25); // 枠の中心はキャンバスで(65,45)→(45,35)
  CHECK((*d.light_table()[0].image)(45, 35) == kGreen);
  PixelBuffer8 after;
  render_paint_frame(d, after, 0);
  CHECK(before(50, 40) == kRed);
  CHECK(after(30, 25) == kRed); // 書き出しでも枠の中央に箱が映ったまま
  crop->undo();
  check(100, 80, 15, 5);
  CHECK((*d.light_table()[0].image)(65, 45) == kGreen);
  crop->redo();
  check(60, 50, 15, 10);
  crop->undo();

  // 画像解像度(2倍)
  auto scale = d.resize_image(200, 160, PaintDocument::Resample::Nearest);
  REQUIRE(scale);
  check(200, 160, 30, 10); // (65,45)→(130,90)
  CHECK(d.light_table()[0].image->width() == 200);
  scale->undo();
  check(100, 80, 15, 5);

  // 動かしていないカメラは新しいキャンバス全体を映す
  next = *d.timeline();
  next.camera.emplace();
  d.edit_timeline("カメラ", next);
  auto grow = d.resize_canvas(120, 80, 0, 0);
  REQUIRE(grow);
  check(120, 80, 0, 0);
}
