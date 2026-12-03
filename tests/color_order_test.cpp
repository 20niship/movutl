// 画素の並びの確認: コンポ画像(Image)はRGBA順。画面(GL_RGBA)と書き出し(ファイル)が同じ色になること
#include <doctest/doctest.h>
#include <filesystem>
#include <movutl/app/app_impl.hpp>
#include <movutl/asset/composition.hpp>
#include <movutl/asset/image.hpp>
#include <movutl/asset/movie.hpp>
#include <movutl/asset/project.hpp>
#include <movutl/asset/shape.hpp>
#include <movutl/asset/text.hpp>
#include <movutl/core/opencv_compat.hpp>
#include <movutl/plugin/plugin.hpp>
#include <movutl/render2d/renderer.hpp>

using namespace mu;
namespace fs = std::filesystem;

namespace {

const Vec4b kColor(230, 120, 20, 255);  // RGBA(橙)。RとBが入れ替わると青になる
const cv::Vec3b kFileBgr(20, 120, 230); // 同じ色をOpenCV(BGR)で読んだ値

Ref<Image> render_one(const Ref<Entity>& e, int frame = 0) {
  auto comp      = cutil::make_ref<Composition>("color", 64, 64, 30);
  comp->bg_color = 0;
  e->fstart_     = 0;
  e->fend_       = 30;
  comp->insert_entity(e, 0);
  CPURenderer renderer;
  Ref<Image> out;
  REQUIRE(renderer.render_frame(comp.get(), frame, out));
  return out;
}

OutputPluginTable* output_plugin(const char* name) {
  for(auto& p : detail::AppMain::Get()->output_plugins)
    if(std::string(p.name) == name) return &p;
  return nullptr;
}

void export_frames(const char* plugin, const fs::path& to, const Image& img, int n) {
  auto* plg = output_plugin(plugin);
  REQUIRE(plg);
  REQUIRE(plg->fn_init(&plg->props, &plg->defaults));
  void* h = plg->fn_open(to.string().c_str(), img.width, img.height, 30.0f, 0, 0, plg->defaults);
  REQUIRE(h);
  for(int f = 0; f < n; f++) CHECK(plg->fn_write_frame(h, &img, f));
  CHECK(plg->fn_close(h));
}

bool near_color(const cv::Vec3b& a, const cv::Vec3b& b) { return std::abs(a[0] - b[0]) < 30 && std::abs(a[1] - b[1]) < 30 && std::abs(a[2] - b[2]) < 30; }

} // namespace

TEST_CASE("色順: 画像・図形・テキストがコンポでRGBA順になり、書き出しも同じ色になる") {
  detail::init_external_plugins();
  Project::New(64, 64, 30);
  const fs::path dir = fs::temp_directory_path() / "movutl_color_order";
  fs::remove_all(dir);
  fs::create_directories(dir);
  const std::string src = (dir / "src.png").string();
  REQUIRE(cv::imwrite(src, cv::Mat(64, 64, CV_8UC3, cv::Scalar(20, 120, 230))));

  // 画像ファイル
  const auto img = render_one(Image::Create("img", src.c_str()));
  CHECK(img->rgba(32, 32) == kColor);

  // 図形(インスペクタで指定する色はRGBA)
  auto shape    = ShapeEntt::Create("rect", ShapeType_Rect);
  shape->size_  = Vec2(40, 40);
  shape->color_ = kColor;
  CHECK(render_one(shape)->rgba(32, 32) == kColor);

  // テキスト(不透明な画素の色)
  auto text    = TextEntt::Create("■");
  text->color_ = kColor;
  {
    const auto out = render_one(text);
    int found      = 0;
    for(size_t i = 0; i < out->size(); i++)
      if((*out)[i][3] == 255) found += (*out)[i] == kColor;
    CHECK(found > 0);
  }

  // PNG書き出し
  export_frames("PNG Image/Sequence", dir / "out.png", *img, 1);
  const cv::Mat png = cv::imread((dir / "out_000000.png").string());
  REQUIRE_FALSE(png.empty());
  CHECK(png.at<cv::Vec3b>(32, 32) == kFileBgr);

  // 動画書き出しと読み込み
  const std::string mp4 = (dir / "out.mp4").string();
  export_frames("Video (FFmpeg)", mp4, *img, 60);
  cv::VideoCapture cap(mp4);
  cv::Mat frame;
  REQUIRE(cap.read(frame));
  INFO("video bgr=" << (int)frame.at<cv::Vec3b>(32, 32)[0] << "," << (int)frame.at<cv::Vec3b>(32, 32)[1] << "," << (int)frame.at<cv::Vec3b>(32, 32)[2]);
  CHECK(near_color(frame.at<cv::Vec3b>(32, 32), kFileBgr));
  Project::New(8, 8, 1);
  fs::remove_all(dir);
}

TEST_CASE("色順: 動画の読み込みもRGBA順") {
  detail::init_external_plugins();
  Project::New(64, 64, 30);
  const fs::path dir = fs::temp_directory_path() / "movutl_color_movie";
  fs::remove_all(dir);
  fs::create_directories(dir);
  Image img(64, 64);
  img.fill_rgba(kColor);
  const std::string mp4 = (dir / "out.mp4").string();
  export_frames("Video (FFmpeg)", mp4, img, 60);
  const Vec4b p = render_one(Movie::Create("mov", mp4.c_str()), 8)->rgba(32, 32);
  INFO("movie rgba=" << (int)p[0] << "," << (int)p[1] << "," << (int)p[2]);
  CHECK(near_color(cv::Vec3b(p[2], p[1], p[0]), kFileBgr));
  Project::New(8, 8, 1);
  fs::remove_all(dir);
}
