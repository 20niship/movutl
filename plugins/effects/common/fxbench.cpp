// エフェクトプラグインを読み込み、テスト画像(1280x720)に適用して処理時間と出力画像を記録する。
// 使い方(build/で): ./fxbench <plugin.mso> <出力ディレクトリ> [設定.json]
// 設定.json: {"フィルタ名": {"frame": 15, "params": {"amount": 50, "color": [255,0,0,255]}}}
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>

#include <movutl/app/app_impl.hpp>
#include <movutl/asset/composition.hpp>
#include <movutl/asset/image.hpp>
#include <movutl/plugin/plugin.hpp>

using json = nlohmann::json;

// 自作のテスト画像。kind: 0=不透明の風景風, 1=透明背景に図形と文字(切り抜き系の確認用)
static cv::Mat test_card(int kind) {
  cv::Mat m(720, 1280, CV_8UC4, cv::Scalar(0, 0, 0, 0));
  if(kind == 0) {
    for(int y = 0; y < m.rows; y++) {
      const float t = y / 719.0f;
      const cv::Vec4b sky(uint8_t(40 + 190 * t), uint8_t(90 + 130 * t), uint8_t(200 - 20 * t), 255), ground(uint8_t(60 - 30 * t), uint8_t(130 - 70 * t), uint8_t(70 - 40 * t), 255);
      for(int x = 0; x < m.cols; x++) m.at<cv::Vec4b>(y, x) = y < 470 + 30 * std::sin(x * 0.008f) ? sky : ground;
    }
    cv::circle(m, {980, 170}, 80, cv::Scalar(255, 225, 120, 255), -1, cv::LINE_AA);
  }
  cv::circle(m, {330, 360}, 170, cv::Scalar(235, 60, 90, 255), -1, cv::LINE_AA);
  cv::rectangle(m, cv::Rect(560, 250, 250, 250), cv::Scalar(40, 200, 120, 255), -1);
  cv::fillPoly(m, std::vector<std::vector<cv::Point>>{{{880, 500}, {1040, 220}, {1200, 500}}}, cv::Scalar(250, 200, 40, 255), cv::LINE_AA);
  cv::putText(m, "movutl FX 123", {250, 640}, cv::FONT_HERSHEY_DUPLEX, 3.4, cv::Scalar(255, 255, 255, 255), 7, cv::LINE_AA);
  return m;
}

int main(int argc, char** argv) {
  if(argc < 3) {
    printf("usage: fxbench plugin.mso outdir [config.json]\n");
    return 1;
  }
  namespace fs = std::filesystem;
  fs::create_directories(argv[2]);
  json cfg = json::object();
  if(argc > 3) std::ifstream(argv[3]) >> cfg;

  auto app = mu::detail::AppMain::Get();
  if(!mu::register_plugin(argv[1])) return 1;

  mu::Composition comp("fxbench", 1280, 720, 30);
  json out   = json::array();
  int failed = 0, index = 0;
  for(auto& f : app->filters) {
    const std::string name = f.name.c_str();
    const json c           = cfg.value(name, json::object());
    cutil::Prop p          = f.defaults;
    const json params      = c.value("params", json::object()); // items()は参照を持つので一時オブジェクトにしない
    for(auto& [k, v] : params.items()) {
      const cutil::PropInfo* type = nullptr;
      for(const auto& field : f.props.fields)
        if(k == field.name) type = field.type;
      if(v.is_array())
        p.set<mu::Vec4b>(k.c_str(), mu::Vec4b(v[0], v[1], v[2], v[3]));
      else if(type == cutil::prop_info_of<bool>())
        p.set<bool>(k.c_str(), v.get<float>() > 0.5f);
      else if(type == cutil::prop_info_of<int32_t>())
        p.set<int32_t>(k.c_str(), v.get<int>());
      else
        p.set<float>(k.c_str(), v.get<float>());
    }
    const int card    = c.value("card", 0);
    const int frame   = c.value("frame", 15);
    const cv::Mat src = test_card(card);

    mu::Image img(1280, 720);
    mu::FilterInData in;
    in.compo = &comp;
    in.entt  = nullptr;
    in.frame = frame;
    in.img   = &img;
    std::vector<double> ms;
    bool ok = true;
    for(int i = 0; i < 8 && ok; i++) {
      img.set_cv_img(&src);
      const auto t0 = std::chrono::steady_clock::now();
      ok            = f.fn_proc(&f, &in, p);
      const auto t1 = std::chrono::steady_clock::now();
      if(i > 0) ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
    }
    const int id = index++;
    if(!ok || img.width == 0) {
      printf("FAIL %s\n", name.c_str());
      failed++;
      continue;
    }
    std::sort(ms.begin(), ms.end());

    cv::Mat res;
    img.to_cv_img(&res);
    double changed = 100.0;
    if(res.size() == src.size()) {
      cv::Mat d;
      cv::absdiff(res, src, d);
      cv::Mat gray;
      cv::transform(d, gray, cv::Matx14f(1, 1, 1, 1));
      changed = 100.0 * cv::countNonZero(gray) / (double)gray.total();
    }
    // 透明部は市松模様にして [入力|出力] を並べた画像にする
    auto flat = [](const cv::Mat& a) {
      cv::Mat bg(a.size(), CV_8UC3);
      for(int y = 0; y < a.rows; y++)
        for(int x = 0; x < a.cols; x++) {
          const auto px          = a.at<cv::Vec4b>(y, x);
          const int k            = ((x / 24 + y / 24) & 1) ? 90 : 60;
          const float al         = px[3] / 255.0f;
          bg.at<cv::Vec3b>(y, x) = cv::Vec3b(uint8_t(px[2] * al + k * (1 - al)), uint8_t(px[1] * al + k * (1 - al)), uint8_t(px[0] * al + k * (1 - al)));
        }
      return bg;
    };
    cv::Mat a, b, pair;
    cv::resize(flat(src), a, {320, 180}, 0, 0, cv::INTER_AREA);
    cv::Mat fres   = flat(res);
    const double s = std::min(320.0 / fres.cols, 180.0 / fres.rows);
    cv::resize(fres, b, {}, s, s, cv::INTER_AREA);
    cv::Mat canvas(180, 320, CV_8UC3, cv::Scalar(30, 30, 30));
    b.copyTo(canvas(cv::Rect((320 - b.cols) / 2, (180 - b.rows) / 2, b.cols, b.rows)));
    cv::hconcat(std::vector<cv::Mat>{a, cv::Mat(180, 4, CV_8UC3, cv::Scalar(255, 255, 255)), canvas}, pair);
    const std::string file = fs::path(argv[1]).stem().string() + "_" + std::to_string(id) + ".jpg";
    cv::imwrite((fs::path(argv[2]) / file).string(), pair, {cv::IMWRITE_JPEG_QUALITY, 82});

    out.push_back({{"name", name}, {"guid", f.guid}, {"category", f.category}, {"info", std::string(f.info.c_str())}, {"ms", ms[ms.size() / 2]}, {"changed", changed}, {"image", file}, {"out_w", img.width}, {"out_h", img.height}, {"params", (int)f.props.fields.size()}});
    printf("OK   %-40s %7.2f ms  changed %5.1f%%  %s\n", name.c_str(), ms[ms.size() / 2], changed, file.c_str());
  }
  std::ofstream((fs::path(argv[2]) / (fs::path(argv[1]).stem().string() + ".json")).string()) << out.dump(1);
  printf("%zu filters, %d failed\n", out.size(), failed);
  return failed ? 1 : 0;
}
