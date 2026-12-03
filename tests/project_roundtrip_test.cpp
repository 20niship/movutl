#include <doctest/doctest.h>
#include <filesystem>
#include <fstream>
#include <movutl/app/app.hpp>
#include <movutl/app/app_impl.hpp>
#include <movutl/asset/audio.hpp>
#include <movutl/asset/camera.hpp>
#include <movutl/asset/compo_audio_ref.hpp>
#include <movutl/asset/compo_ref.hpp>
#include <movutl/asset/composition.hpp>
#include <movutl/asset/custom_object.hpp>
#include <movutl/asset/framebuffer.hpp>
#include <movutl/asset/group.hpp>
#include <movutl/asset/image.hpp>
#include <movutl/asset/movie.hpp>
#include <movutl/asset/project.hpp>
#include <movutl/asset/scene_change.hpp>
#include <movutl/asset/shape.hpp>
#include <movutl/asset/text.hpp>
#include <movutl/core/anim.hpp>
#include <movutl/plugin/aviutl_script/aviutl_script_parser.hpp>
#include <movutl/plugin/filter.hpp>
#include <movutl/render2d/renderer.hpp>
#include <sstream>

using namespace mu;

namespace {

void setup_project() {
  if(detail::AppMain::Get()->filters.empty()) detail::register_default_filters();
  static bool once = (detail::activate_all_plugins(), true);
  (void)once;
  Project::New(64, 48, 30);
}

// 現在のプロジェクトを保存し、空にしてから読み込み直す
void roundtrip() {
  const auto path = (std::filesystem::temp_directory_path() / "movutl_roundtrip_test.mup").string();
  Project::Save(path.c_str());
  Project::New(8, 8, 1);
  Project::Load(path.c_str());
  std::filesystem::remove(path);
}

// make_refで直接作るEntityは自分で登録する
template <typename T> Ref<T> registered(Ref<T> e) {
  Project::AddEntity(e);
  return e;
}

template <typename T> T* find(Composition* comp, const char* name) {
  for(auto& e : comp->get_all_entities())
    if(std::string(e->name.c_str()) == name) return dynamic_cast<T*>(e.get());
  return nullptr;
}

void put(const Ref<Entity>& e, int layer, int fstart = 0, int fend = 60) {
  e->fstart_ = fstart;
  e->fend_   = fend;
  auto* comp = Project::GetActiveCompo();
  comp->insert_entity(e, layer);
}

FilterPluginTable* filter(const char* name) {
  for(auto& f : detail::AppMain::Get()->filters)
    if(std::string(f.name.c_str()) == name) return &f;
  return nullptr;
}

void add_filter(const Ref<Entity>& e, const char* name) {
  auto* plg = filter(name);
  REQUIRE(plg != nullptr);
  FilterParam fp;
  fp.plg_ = plg;
  fp.props.add_props(plg->defaults);
  e->filters_.push_back(fp);
}

template <typename T> PAniClip<T>& clip(AnimProps& props, const char* name) {
  const int i = props.index_of(name);
  REQUIRE(i >= 0);
  return std::get<PAniClip<T>>(props[i]);
}

} // namespace

TEST_CASE("roundtrip: プロジェクト/コンポジション/レイヤーの設定") {
  setup_project();
  auto pj         = Project::Get();
  pj->output_path = "出力/動画 \"final\".mp4";
  auto* sub       = Project::AddComposition("サブコンポ(とても長い名前 abcdefghijklmnopqrstuvwxyz)", 320, 200, 24);
  sub->framerate  = 59.94f;
  sub->bg_color   = (int32_t)0x80123456;
  sub->fstart     = 3;
  sub->fend       = 987;
  sub->frame.store(42);
  sub->audio_sample_rate = 44100;
  sub->audio_channels    = 1;
  sub->layers.resize(13);
  sub->layers[12].name  = "最後のレイヤー";
  sub->layers[1].active = false;
  sub->layers[0].name   = "名前, {括弧} [配列] \\ \"引用\"";
  Project::SetActiveCompo(1);
  const uint32_t main_guid = pj->compos_[0]->guid, sub_guid = sub->guid;

  roundtrip();

  CHECK(pj->output_path == "出力/動画 \"final\".mp4");
  CHECK(pj->main_comp_idx == 1);
  REQUIRE(pj->compos_.size() == 2);
  CHECK(pj->compos_[0]->guid == main_guid);
  CHECK(std::string(pj->compos_[0]->name.c_str()) == "Main");
  auto& c = *pj->compos_[1];
  CHECK(c.guid == sub_guid);
  CHECK(std::string(c.name.c_str()) == "サブコンポ(とても長い名前 abcdefghijklmnopqrstuvwxyz)");
  CHECK(c.framerate == 59.94f);
  CHECK(c.bg_color == (int32_t)0x80123456);
  CHECK(c.fstart == 3);
  CHECK(c.fend == 987);
  CHECK(c.frame.load() == 42);
  CHECK(c.audio_sample_rate == 44100);
  CHECK(c.audio_channels == 1);
  REQUIRE(c.layers.size() == 13);
  CHECK(std::string(c.layers[0].name.c_str()) == "名前, {括弧} [配列] \\ \"引用\"");
  CHECK_FALSE(c.layers[1].active);
  CHECK(c.layers[2].active);
  CHECK(std::string(c.layers[12].name.c_str()) == "最後のレイヤー");
  CHECK(Project::AddComposition("new")->guid > sub_guid); // 読込後の新規コンポはguidが衝突しない
}

TEST_CASE("roundtrip: Entity共通属性と変換") {
  setup_project();
  auto g           = GroupEntt::Create("共通属性");
  g->blend_        = Blend_HardLight;
  g->group_guid_   = 7;
  g->active_       = false;
  g->solo_         = true;
  g->clipping_up_  = true;
  g->camera_ctrl_  = true;
  g->custom_color_ = (int32_t)0xFF8040C0;
  g->pos_          = Vec3(1.5f, -2.25f, 3.125f);
  g->anchor_       = Vec3(-4.5f, 5.5f, 0.1f);
  g->scale_        = 123.456f;
  g->rotation_     = -765.4f;
  g->rot_x_        = 11.f;
  g->rot_y_        = -22.f;
  g->aspect_       = -0.35f;
  g->alpha_        = 0.33f;
  put(g, 3, 17, 91);

  roundtrip();

  auto* comp = Project::GetActiveCompo();
  auto* r    = find<GroupEntt>(comp, "共通属性");
  REQUIRE(r != nullptr);
  CHECK(comp->layers[3].entts.size() == 1);
  CHECK(r->fstart_ == 17);
  CHECK(r->fend_ == 91);
  CHECK(r->blend_ == Blend_HardLight);
  CHECK(r->group_guid_ == 7);
  CHECK_FALSE(r->active_);
  CHECK(r->solo_);
  CHECK(r->clipping_up_);
  CHECK(r->camera_ctrl_);
  CHECK(r->custom_color_ == (int32_t)0xFF8040C0);
  CHECK(r->scale_ == 123.456f);
  CHECK(r->rotation_ == -765.4f);
  CHECK(r->rot_x_ == 11.f);
  CHECK(r->rot_y_ == -22.f);
  CHECK(r->aspect_ == -0.35f);
  CHECK(r->alpha_ == 0.33f);
}

TEST_CASE("roundtrip: 全Entity型の固有プロパティ") {
  setup_project();
  auto* sub = Project::AddComposition("sub", 32, 32, 30);

  auto mov          = Movie::Create("movie", "");
  mov->start_frame_ = 12;
  mov->speed        = 250.f;
  mov->loop_        = true;
  mov->with_alpha_  = true;
  mov->path_        = "存在しない/素材 \"a\".mp4"; // 素材が見つからなくてもパスは失われない
  put(mov, 0, 5, 77);

  auto au         = AudioEntt::Create("audio");
  au->offset_sec_ = 1.25f;
  au->speed       = 80.f;
  au->volume_     = 150.f;
  au->loop_       = true;
  au->path_       = "missing/音.wav";
  put(au, 1, 2, 33);

  auto img  = Image::Create("image", "");
  img->path = "missing/画像.png";
  put(img, 2);

  auto fb             = FramebufferEntt::Create("fb");
  fb->clear_original_ = true;
  put(fb, 3);

  auto grp            = GroupEntt::Create("group");
  grp->target_layers_ = 4;
  put(grp, 4);

  auto cam            = Camera3D::Create("camera");
  cam->target_        = Vec3(9, 8, 7);
  cam->fov_           = 70.f;
  cam->target_layers_ = 2;
  cam->pos_           = Vec3(1, 2, -300);
  put(cam, 5);

  auto sc     = SceneChangeEntt::Create("sc");
  sc->type_   = SceneChangeType_Circle;
  sc->invert_ = true;
  sc->blur_   = 0.25f;
  put(sc, 6);

  auto shp           = ShapeEntt::Create("shape", ShapeType_Custom);
  shp->size_         = Vec2(33.5f, 44.25f);
  shp->color_        = Vec4b(1, 2, 3, 4);
  shp->custom_path   = "0,0;10,0;5,8";
  shp->border_color_ = Vec4b(250, 251, 252, 253);
  shp->border_width_ = 6;
  put(shp, 7);

  auto txt         = registered(cutil::make_ref<TextEntt>()); // Createはフォント探索でassetsに依存する
  txt->name        = "text";
  txt->text        = "1行目\n2行目\t\"引用\" \\ {a,b} [c]: \x01 末尾\\";
  txt->font        = "C:\\fonts\\なし.ttf";
  txt->speed       = 50.f;
  txt->separate    = true;
  txt->font_size_  = 72;
  txt->bold_       = true;
  txt->italic_     = true;
  txt->spacing_x_  = -3;
  txt->spacing_y_  = 9;
  txt->monospace_  = true;
  txt->align_      = TextAlign_RightBottom;
  txt->deco_       = TextDeco_Outline;
  txt->color_      = Vec4b(10, 20, 30, 40);
  txt->deco_color_ = Vec4b(50, 60, 70, 80);
  put(txt, 8);

  auto ref              = registered(cutil::make_ref<CompoRefEntt>());
  ref->name             = "ref";
  ref->start_frame      = 4;
  ref->speed            = 2.5f;
  ref->target_comp_guid = sub->guid;
  put(ref, 9);

  auto aref              = registered(cutil::make_ref<CompoAudioEntt>());
  aref->name             = "aref";
  aref->start_frame      = 6;
  aref->speed            = 0.5f;
  aref->volume_          = 42.f;
  aref->target_comp_guid = sub->guid;
  put(aref, 10);

  auto def  = std::make_unique<detail::AviUtlScriptDef>();
  def->name = "roundtrip_object";
  def->tracks.resize(1);
  def->tracks[0].name = "太さ";
  def->checks.resize(1);
  def->checks[0].name = "塗り";
  CustomObjectRegistry::Get()->register_object(std::move(def));
  auto cus = CustomObjectEntt::Create("custom", "roundtrip_object");
  REQUIRE(cus != nullptr);
  cus->params_.set<float>("太さ", 7.5f);
  cus->params_.set<bool>("塗り", true);
  put(cus, 11);

  const uint32_t sub_guid = sub->guid;
  roundtrip();
  auto* c = Project::GetActiveCompo();

  auto* m = find<Movie>(c, "movie");
  REQUIRE(m);
  CHECK(m->start_frame_ == 12);
  CHECK(m->speed == 250.f);
  CHECK(m->loop_);
  CHECK(m->with_alpha_);
  CHECK(m->path_ == "存在しない/素材 \"a\".mp4");
  CHECK(m->fstart_ == 5);
  CHECK(m->fend_ == 77);

  auto* a = find<AudioEntt>(c, "audio");
  REQUIRE(a);
  CHECK(a->offset_sec_ == 1.25f);
  CHECK(a->speed == 80.f);
  CHECK(a->volume_ == 150.f);
  CHECK(a->loop_);
  CHECK(a->path_ == "missing/音.wav");
  CHECK(a->fend_ == 33);

  auto* i = find<Image>(c, "image");
  REQUIRE(i);
  CHECK(i->path == "missing/画像.png");

  auto* f = find<FramebufferEntt>(c, "fb");
  REQUIRE(f);
  CHECK(f->clear_original_);

  auto* g = find<GroupEntt>(c, "group");
  REQUIRE(g);
  CHECK(g->target_layers_ == 4);

  auto* cm = find<Camera3D>(c, "camera");
  REQUIRE(cm);
  CHECK(cm->fov_ == 70.f);
  CHECK(cm->target_layers_ == 2);

  auto* s = find<SceneChangeEntt>(c, "sc");
  REQUIRE(s);
  CHECK(s->type_ == SceneChangeType_Circle);
  CHECK(s->invert_);
  CHECK(s->blur_ == 0.25f);

  auto* sh = find<ShapeEntt>(c, "shape");
  REQUIRE(sh);
  CHECK(sh->shape_type_ == ShapeType_Custom);
  CHECK(sh->color_ == Vec4b(1, 2, 3, 4));
  CHECK(sh->custom_path == "0,0;10,0;5,8");
  CHECK(sh->border_color_ == Vec4b(250, 251, 252, 253));
  CHECK(sh->border_width_ == 6);

  auto* t = find<TextEntt>(c, "text");
  REQUIRE(t);
  CHECK(t->text == "1行目\n2行目\t\"引用\" \\ {a,b} [c]: \x01 末尾\\");
  CHECK(t->font == "C:\\fonts\\なし.ttf");
  CHECK(t->speed == 50.f);
  CHECK(t->separate);
  CHECK(t->font_size_ == 72);
  CHECK(t->bold_);
  CHECK(t->italic_);
  CHECK(t->spacing_x_ == -3);
  CHECK(t->spacing_y_ == 9);
  CHECK(t->monospace_);
  CHECK(t->align_ == TextAlign_RightBottom);
  CHECK(t->deco_ == TextDeco_Outline);
  CHECK(t->color_ == Vec4b(10, 20, 30, 40));
  CHECK(t->deco_color_ == Vec4b(50, 60, 70, 80));

  auto* r = find<CompoRefEntt>(c, "ref");
  REQUIRE(r);
  CHECK(r->start_frame == 4);
  CHECK(r->speed == 2.5f);
  CHECK(r->target_comp_guid == sub_guid);

  auto* ar = find<CompoAudioEntt>(c, "aref");
  REQUIRE(ar);
  CHECK(ar->start_frame == 6);
  CHECK(ar->speed == 0.5f);
  CHECK(ar->volume_ == 42.f);
  CHECK(ar->target_comp_guid == sub_guid);

  auto* cu = find<CustomObjectEntt>(c, "custom");
  REQUIRE(cu);
  CHECK(cu->script_name_ == "roundtrip_object");
  CHECK(cu->def() != nullptr);
  CHECK(cutil::get_or<float>(cu->params_, "太さ", 0.f) == 7.5f);
  CHECK(cutil::get_or<bool>(cu->params_, "塗り", false));
}

TEST_CASE("roundtrip: キーフレーム(各値型、イージング、ベジエ)") {
  setup_project();
  auto shp = ShapeEntt::Create("anim_shape");
  put(shp, 0, 10, 110);
  shp->ensure_anim_props();
  auto& pos = clip<Vec3>(shp->anim_props_, "pos_");
  pos.add_keyframe(0, Vec3(0, 0, 0), Custom);
  pos.set_ease_bezier(0, {0.1f, 0.2f, 0.7f, 0.9f});
  pos.add_keyframe(50, Vec3(10, 20, 30), EaseInOutBounce);
  pos.add_keyframe(100, Vec3(-5, 0, 1));
  clip<float>(shp->anim_props_, "alpha_").add_keyframe(40, 0.25f, EaseOutElastic);
  clip<Vec2>(shp->anim_props_, "size_").add_keyframe(30, Vec2(5, 6));
  clip<Vec4b>(shp->anim_props_, "color_").add_keyframe(20, Vec4b(9, 8, 7, 6));
  clip<int>(shp->anim_props_, "border_width_").add_keyframe(60, 11);

  auto mov = Movie::Create("anim_movie", "");
  put(mov, 1);
  mov->ensure_anim_props();
  clip<bool>(mov->anim_props_, "loop_").add_keyframe(25, true);

  // 読込前の各frameの評価値(中間点そのものと中間値)
  const std::vector<uint32_t> frames = {0, 7, 25, 40, 50, 77, 100};
  std::vector<float> expected_alpha;
  for(uint32_t f : frames) {
    expected_alpha.push_back(clip<float>(shp->anim_props_, "alpha_").get(f));
  }

  roundtrip();
  auto* c  = Project::GetActiveCompo();
  auto* rs = find<ShapeEntt>(c, "anim_shape");
  REQUIRE(rs);
  auto& rpos = clip<Vec3>(rs->anim_props_, "pos_");
  CHECK(rpos.frames() == std::vector<uint32_t>{0, 50, 100});
  CHECK(rpos.get_ease_type(0) == Custom);
  CHECK(rpos.get_ease_type(50) == EaseInOutBounce);
  CHECK(rpos.get_ease_bezier(0) == std::array<float, 4>{0.1f, 0.2f, 0.7f, 0.9f});
  CHECK(clip<float>(rs->anim_props_, "alpha_").get_ease_type(40) == EaseOutElastic);
  for(size_t k = 0; k < frames.size(); k++) {
    CHECK(clip<float>(rs->anim_props_, "alpha_").get(frames[k]) == expected_alpha[k]);
  }
  CHECK(clip<Vec4b>(rs->anim_props_, "color_").get(20) == Vec4b(9, 8, 7, 6));
  CHECK(clip<int>(rs->anim_props_, "border_width_").get(60) == 11);
  auto* rm = find<Movie>(c, "anim_movie");
  REQUIRE(rm);
  CHECK_FALSE(clip<bool>(rm->anim_props_, "loop_").get(24));
  CHECK(clip<bool>(rm->anim_props_, "loop_").get(25));
}

TEST_CASE("roundtrip: 映像フィルタ(順序/有効/パラメータ/中間点)") {
  setup_project();
  auto img = Image::Create("filtered", "");
  put(img, 0);
  add_filter(img, "ぼかし");
  add_filter(img, "色調補正");
  add_filter(img, "ぼかし");
  img->filters_[1].enabled = false;
  auto& hue                = std::get<PAniClip<float>>(img->filters_[1].props[0]);
  hue.add_keyframe(0, 10.f, EaseInQuad);
  hue.add_keyframe(30, 90.f);

  roundtrip();
  auto* r = find<Image>(Project::GetActiveCompo(), "filtered");
  REQUIRE(r);
  REQUIRE(r->filters_.size() == 3);
  CHECK(r->filters_[0].plg_ == filter("ぼかし"));
  CHECK(r->filters_[1].plg_ == filter("色調補正"));
  CHECK(r->filters_[2].plg_ == filter("ぼかし"));
  CHECK(r->filters_[0].enabled);
  CHECK_FALSE(r->filters_[1].enabled);
  auto& rhue = std::get<PAniClip<float>>(r->filters_[1].props[0]);
  CHECK(rhue.frames() == std::vector<uint32_t>{0, 30});
  CHECK(rhue.get_ease_type(0) == EaseInQuad);
  CHECK(rhue.get(30) == 90.f);
}

// ---------------------------------------------------------------- 不具合の回帰テスト

TEST_CASE("roundtrip[regression]: コンポジションの解像度が既定値に戻る(mu::Vec2がJSONから復元されない)") {
  setup_project();
  roundtrip();
  CHECK((int)Project::GetActiveCompo()->size[0] == 64);
  CHECK((int)Project::GetActiveCompo()->size[1] == 48);
}

TEST_CASE("roundtrip[regression]: 位置/基点/図形サイズ/カメラ目標が失われる(mu::Vec2/Vec3がJSONから復元されない)") {
  setup_project();
  auto cam     = Camera3D::Create("cam");
  cam->pos_    = Vec3(1, 2, -300);
  cam->anchor_ = Vec3(-4.5f, 5.5f, 0);
  cam->target_ = Vec3(9, 8, 7);
  put(cam, 0);
  auto shp   = ShapeEntt::Create("shape");
  shp->size_ = Vec2(33.5f, 44.25f);
  put(shp, 1);
  roundtrip();
  auto* c = find<Camera3D>(Project::GetActiveCompo(), "cam");
  auto* s = find<ShapeEntt>(Project::GetActiveCompo(), "shape");
  REQUIRE(c);
  REQUIRE(s);
  CHECK(c->pos_ == Vec3(1, 2, -300));
  CHECK(c->anchor_ == Vec3(-4.5f, 5.5f, 0));
  CHECK(c->target_ == Vec3(9, 8, 7));
  CHECK(s->size_ == Vec2(33.5f, 44.25f));
}

TEST_CASE("roundtrip[regression]: Vec2/Vec3の中間点の値が失われる") {
  setup_project();
  auto shp = ShapeEntt::Create("anim_vec");
  put(shp, 0);
  shp->ensure_anim_props();
  clip<Vec3>(shp->anim_props_, "pos_").add_keyframe(50, Vec3(10, 20, 30));
  clip<Vec2>(shp->anim_props_, "size_").add_keyframe(30, Vec2(5, 6));
  roundtrip();
  auto* r = find<ShapeEntt>(Project::GetActiveCompo(), "anim_vec");
  REQUIRE(r);
  CHECK(clip<Vec3>(r->anim_props_, "pos_").get(50) == Vec3(10, 20, 30));
  CHECK(clip<Vec2>(r->anim_props_, "size_").get(30) == Vec2(5, 6));
}

TEST_CASE("roundtrip[regression]: UIから追加した図形が保存で消える") {
  setup_project();
  add_new_shape_track("ui_shape", 0, 30, ShapeType_Rect);
  roundtrip();
  CHECK(find<ShapeEntt>(Project::GetActiveCompo(), "ui_shape") != nullptr);
}

TEST_CASE("roundtrip[regression]: UIから追加したテキストが保存で消える") {
  setup_project();
  add_new_text_track("ui_text", 0, 30);
  roundtrip();
  auto all = Project::GetActiveCompo()->get_all_entities();
  CHECK(all.size() == 1);
}

TEST_CASE("roundtrip[regression]: UIから追加したシーン(コンポ参照)が保存で消える") {
  setup_project();
  REQUIRE(add_new_track("scene", EntityType_Scene, 0, 30));
  roundtrip();
  CHECK(find<CompoRefEntt>(Project::GetActiveCompo(), "scene") != nullptr);
}

TEST_CASE("roundtrip[regression]: UIから追加したシーン音声が保存で消える") {
  setup_project();
  REQUIRE(add_new_track("scene_audio", EntityType_SceneAudio, 0, 30));
  roundtrip();
  CHECK(find<CompoAudioEntt>(Project::GetActiveCompo(), "scene_audio") != nullptr);
}

TEST_CASE("roundtrip[regression]: 画像2個が読込後に同じ1個を指す(Image::Createがguidを振らない)") {
  setup_project();
  put(Image::Create("first", ""), 0);
  put(Image::Create("second", ""), 1);
  roundtrip();
  CHECK(find<Image>(Project::GetActiveCompo(), "first") != nullptr);
  CHECK(find<Image>(Project::GetActiveCompo(), "second") != nullptr);
}

TEST_CASE("roundtrip[regression]: guidが0/重複の旧ファイルでも画像がそれぞれ復元され、guidが振り直される") {
  for(uint64_t old_guid : {0, 5}) {
    setup_project();
    const char* names[] = {"first", "second", "third"};
    for(int i = 0; i < 3; i++) {
      auto img = Image::Create(names[i], "");
      put(img, i);
      img->guid_ = old_guid;
    }
    roundtrip();
    auto* c = Project::GetActiveCompo();
    for(int i = 0; i < 3; i++) {
      REQUIRE(c->layers[i].entts.size() == 1);
      CHECK(std::string(c->layers[i].entts[0]->name.c_str()) == names[i]);
    }
    roundtrip(); // 振り直したguidで保存し直せる
    c = Project::GetActiveCompo();
    CHECK(find<Image>(c, "third") != nullptr);
    CHECK(c->layers[0].entts[0]->guid_ != c->layers[1].entts[0]->guid_);
    CHECK(c->layers[0].entts[0]->guid_ != 0);
  }
}

TEST_CASE("roundtrip[regression]: 音声フィルタが読込後に別の映像フィルタになる(plugin guidをint32で保存)") {
  setup_project();
  auto au = AudioEntt::Create("au");
  put(au, 0);
  add_filter(au, "左右パン");
  auto* expected = au->filters_[0].plg_;
  roundtrip();
  auto* r = find<AudioEntt>(Project::GetActiveCompo(), "au");
  REQUIRE(r);
  REQUIRE(r->filters_.size() == 1);
  CHECK(r->filters_[0].plg_ == expected);
}

TEST_CASE("roundtrip[regression]: 32bitに切り詰めたフィルタguidの旧ファイルはEntity種別で判別する") {
  setup_project();
  auto au = AudioEntt::Create("au");
  put(au, 0);
  add_filter(au, "左右パン");
  auto img = Image::Create("img", "");
  put(img, 1);
  add_filter(img, "ぼかし");
  auto *pan = au->filters_[0].plg_, *blur = img->filters_[0].plg_;
  const auto path = (std::filesystem::temp_directory_path() / "movutl_roundtrip_old.mup").string();
  REQUIRE(Project::Save(path.c_str()));
  std::stringstream ss;
  ss << std::ifstream(path).rdbuf();
  std::string text = ss.str();
  for(size_t p; (p = text.find("plugin_guid64")) != std::string::npos;) text.replace(p, 13, "unused");
  std::ofstream(path) << text;
  REQUIRE(Project::Load(path.c_str()));
  std::filesystem::remove(path);
  CHECK(find<AudioEntt>(Project::GetActiveCompo(), "au")->filters_.at(0).plg_ == pan);
  CHECK(find<Image>(Project::GetActiveCompo(), "img")->filters_.at(0).plg_ == blur);
}

TEST_CASE("roundtrip[regression]: 存在しないファイルを読み込むと編集中のプロジェクトが消える") {
  setup_project();
  put(GroupEntt::Create("keep"), 0);
  CHECK_FALSE(Project::Load("movutl_no_such_project_file.mup"));
  CHECK(find<GroupEntt>(Project::GetActiveCompo(), "keep") != nullptr);

  const auto path = (std::filesystem::temp_directory_path() / "movutl_roundtrip_broken.mup").string();
  REQUIRE(Project::Save(path.c_str()));
  std::stringstream ss;
  ss << std::ifstream(path).rdbuf();
  const std::string good     = ss.str();
  Project::Get()->path       = "keep.mup";
  const std::string no_compo = R"({"entity_count":{"type_id":"int32_t","version":1,"value":1}})";
  for(const std::string& broken : {std::string(), std::string("not json"), good.substr(0, good.size() / 2), good.substr(0, good.rfind('}', good.size() - 2) + 1), no_compo}) {
    std::ofstream(path) << broken;
    CHECK_FALSE(Project::Load(path.c_str()));
    CHECK(Project::Get()->path == "keep.mup");
    CHECK(Project::Get()->entities.size() == 1);
    CHECK(find<GroupEntt>(Project::GetActiveCompo(), "keep") != nullptr);
  }
  std::filesystem::remove(path);
}

TEST_CASE("roundtrip[regression]: 保存に失敗したらfalseを返し、元のファイルと保存先を変えない") {
  namespace fs = std::filesystem;
  setup_project();
  const auto dir = fs::temp_directory_path() / "movutl_save_fail";
  fs::remove_all(dir);
  fs::create_directories(dir);
  const auto path = (dir / "a.mup").string();
  REQUIRE(Project::Save(path.c_str()));
  const auto size = fs::file_size(path);
  fs::create_directories(path + ".tmp"); // 一時ファイルを開けなくする
  put(GroupEntt::Create("added"), 0);
  CHECK_FALSE(Project::Save(path.c_str()));
  CHECK(fs::file_size(path) == size);
  CHECK_FALSE(Project::Save((dir / "no_such_dir" / "b.mup").string().c_str()));
  CHECK(Project::Get()->path == path);
  fs::remove_all(dir);
}

TEST_CASE("roundtrip[regression]: insert_entityは範囲外のレイヤーを追加して置く") {
  setup_project();
  auto* comp   = Project::GetActiveCompo();
  const int at = (int)comp->layers.size();
  comp->insert_entity(GroupEntt::Create("g"), at);
  REQUIRE((int)comp->layers.size() == at + 1);
  CHECK(comp->layers[at].entts.size() == 1);
}

TEST_CASE("roundtrip[regression]: コンポ参照を含むレンダリング結果が読込前後で変わる(図形サイズ=mu::Vec2が失われる)") {
  setup_project();
  Project::New();
  auto* sub      = Project::AddComposition("sub");
  auto inner     = ShapeEntt::Create("inner");
  inner->color_  = Vec4b(0, 0, 255, 200);
  inner->scale_  = 150;
  inner->fstart_ = 0;
  inner->fend_   = 60;
  sub->insert_entity(inner, 0);

  auto base    = ShapeEntt::Create("base", ShapeType_Circle);
  base->color_ = Vec4b(40, 90, 10, 255);
  put(base, 0);
  auto grp       = GroupEntt::Create("g");
  grp->rotation_ = 15;
  grp->scale_    = 80;
  put(grp, 1);
  auto ref              = registered(cutil::make_ref<CompoRefEntt>());
  ref->target_comp_guid = sub->guid;
  ref->rotation_        = 30;
  ref->alpha_           = 0.75f;
  ref->blend_           = Blend_Add;
  put(ref, 2);

  auto render = [] {
    CPURenderer renderer;
    Ref<Image> out;
    REQUIRE(renderer.render_frame(Project::GetActiveCompo(), 3, out));
    return std::vector<Vec4b>(out->data(), out->data() + out->size());
  };
  auto read_file = [](const std::string& p) {
    std::ifstream ifs(p);
    return std::string(std::istreambuf_iterator<char>(ifs), {});
  };
  const auto dir = std::filesystem::temp_directory_path();
  const auto p1 = (dir / "movutl_roundtrip_a.mup").string(), p2 = (dir / "movutl_roundtrip_b.mup").string();
  const auto before = render();
  REQUIRE(Project::Save(p1.c_str()));
  REQUIRE(Project::Load(p1.c_str()));
  CHECK(render() == before);
  Project::Save(p2.c_str());
  CHECK(read_file(p1) == read_file(p2));
  std::filesystem::remove(p1);
  std::filesystem::remove(p2);
}
