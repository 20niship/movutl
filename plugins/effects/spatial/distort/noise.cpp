// ノイズや波で画素をずらす変形
#include "distort.hpp"

namespace distort {
namespace {

// 画素ごとのずれ量(dx,dy)を粗い格子で計算して補間する(ノイズ計算を軽くする)
template <class Fn> bool offset_field(mu::FilterInData* f, int cell, Fn fn, fx::Edge edge) {
  const int w = f->img->width, h = f->img->height;
  cell         = std::max(1, cell);
  const int gw = w / cell + 2, gh = h / cell + 2;
  cv::Mat field(gh, gw, CV_32FC2);
#pragma omp parallel for
  for(int j = 0; j < gh; j++)
    for(int i = 0; i < gw; i++) field.at<cv::Vec2f>(j, i) = fn((float)(i * cell), (float)(j * cell));
  return fx::warp_image(
    f,
    [&](float x, float y, float& sx, float& sy) {
      const float gx = x / cell, gy = y / cell;
      const int i = std::min((int)gx, gw - 2), j = std::min((int)gy, gh - 2);
      const float a = gx - i, b = gy - j;
      const cv::Vec2f o = (field.at<cv::Vec2f>(j, i) * (1 - a) + field.at<cv::Vec2f>(j, i + 1) * a) * (1 - b) + (field.at<cv::Vec2f>(j + 1, i) * (1 - a) + field.at<cv::Vec2f>(j + 1, i + 1) * a) * b;
      sx = x + o[0], sy = y + o[1];
      return true;
    },
    edge);
}

bool displacement(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int type = fx::get_choice(p, "map_type", 1);
  const float kx = fx::get(p, "scale_x", 40), ky = fx::get(p, "scale_y", 40);
  const float size = std::max(2.0f, fx::get(p, "size", 80)), t = fx::time_sec(f) * fx::get(p, "speed", 1);
  const float w = (float)f->img->width, h = (float)f->img->height;
  const cv::Mat src = fx::view(f->img).clone();
  return offset_field(
    f, type == 0 ? 2 : 4,
    [&](float x, float y) {
      float v = 0.5f;
      if(type == 0) { // 自身の明るさ
        const cv::Vec4f c = fx::sample(src, x, y, fx::Edge::Clamp);
        v                 = (0.299f * c[0] + 0.587f * c[1] + 0.114f * c[2]) / 255;
      } else if(type == 1) // ノイズ
        return cv::Vec2f((fx::fbm(x / size, y / size + t, 3, 1) - 0.5f) * 2 * kx, (fx::fbm(x / size + t, y / size, 3, 2) - 0.5f) * 2 * ky);
      else if(type == 2) // 縞
        v = 0.5f + 0.5f * std::sin((x + y * 0.3f) / size * 2 * PI + t * 2);
      else // 円
        v = 0.5f + 0.5f * std::sin(std::hypot(x - w / 2, y - h / 2) / size * 2 * PI - t * 2);
      return cv::Vec2f((v - 0.5f) * 2 * kx, (v - 0.5f) * 2 * ky);
    },
    fx::Edge::Clamp);
}

bool turbulent(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float amount = fx::get(p, "amount", 40), size = std::max(2.0f, fx::get(p, "size", 90));
  const int oct  = std::clamp((int)fx::get(p, "complexity", 3), 1, 8);
  const float ev = fx::get(p, "evolution", 0) / 90 + fx::time_sec(f) * fx::get(p, "speed", 1);
  return offset_field(
    f, 3,
    [=](float x, float y) {
      const float u = x / size, v = y / size;
      return cv::Vec2f((fx::fbm(u + ev * 0.7f, v - ev * 0.4f, oct, 3) - 0.5f) * 4 * amount, (fx::fbm(u - ev * 0.5f, v + ev * 0.6f, oct, 9) - 0.5f) * 4 * amount);
    },
    fx::Edge::Transparent);
}

bool raster(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float amp = fx::get(p, "width", 30), period = std::max(2.0f, fx::get(p, "height", 100)), t = fx::time_sec(f) * fx::get(p, "speed", 1);
  const int form = fx::get_choice(p, "waveform", 0);
  const float a = rad(fx::get(p, "angle", 0)), c = std::cos(a), s = std::sin(a);
  return fx::warp_image(
    f,
    [=](float x, float y, float& sx, float& sy) {
      float ph = (x * s + y * c) / period + t;
      ph -= std::floor(ph);
      const float v = form == 0 ? std::sin(ph * 2 * PI) : form == 1 ? std::abs(ph - 0.5f) * 4 - 1 : (ph < 0.5f ? 1.0f : -1.0f);
      sx = x + v * amp * c, sy = y - v * amp * s;
      return true;
    },
    fx::Edge::Transparent);
}

bool heat_haze(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float amount = fx::get(p, "amount", 12), size = std::max(2.0f, fx::get(p, "scale", 30)), t = fx::time_sec(f) * fx::get(p, "speed", 3);
  const float h = (float)f->img->height;
  return offset_field(
    f, 3,
    [=](float x, float y) {
      const float k = fx::smooth(0.0f, 1.0f, y / h) * amount * 2; // 下ほど強い
      return cv::Vec2f((fx::noise(x / size, y / size * 0.5f + t, 4) - 0.5f) * k, (fx::noise(x / size, y / size * 0.5f + t, 5) - 0.5f) * k * 0.6f);
    },
    fx::Edge::Clamp);
}

bool liquid(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float k = fx::get(p, "strength", 60), size = std::max(2.0f, fx::get(p, "scale", 180)), t = fx::time_sec(f) * fx::get(p, "speed", 1);
  return offset_field(
    f, 4,
    [=](float x, float y) {
      // ノイズを2段重ねて流れるような歪みにする
      const float u = x / size, v = y / size;
      const float qx = fx::fbm(u + t * 0.3f, v, 2, 11), qy = fx::fbm(u, v - t * 0.25f, 2, 12);
      return cv::Vec2f((fx::fbm(u + qx * 3, v + qy * 3 + t * 0.2f, 2, 13) - 0.5f) * 2 * k, (fx::fbm(u + qy * 3 - t * 0.2f, v + qx * 3, 2, 14) - 0.5f) * 2 * k);
    },
    fx::Edge::Mirror);
}

bool underwater(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float wave = fx::get(p, "wave_height", 10), size = std::max(4.0f, fx::get(p, "size", 100)), t = fx::time_sec(f) * fx::get(p, "speed", 1);
  const float depth = fx::clamp01(fx::get(p, "depth", 40) / 100), light = fx::get(p, "light", 45) / 100;
  offset_field(f, 3, [=](float x, float y) { return cv::Vec2f(std::sin(y / size * 5 + t * 3) * 0.6f + fx::noise(x / size + t, y / size, 6) - 0.5f, std::cos(x / size * 4 + t * 2.3f) * 0.6f + fx::noise(x / size, y / size - t, 7) - 0.5f) * wave; }, fx::Edge::Clamp);
  cv::Mat m = fx::view(f->img);
  // コースティクス(光の網目): 2つのノイズの等値線が明るくなる。半解像度で計算する
  cv::Mat net((m.rows + 1) / 2, (m.cols + 1) / 2, CV_32F);
#pragma omp parallel for
  for(int y = 0; y < net.rows; y++)
    for(int x = 0; x < net.cols; x++) {
      const float u = x * 2 / size * 1.5f, v = y * 2 / size * 1.5f;
      const float a = 1 - std::abs(fx::noise(u + t * 0.6f, v, 21) * 2 - 1), b = 1 - std::abs(fx::noise(u, v - t * 0.5f, 22) * 2 - 1);
      net.at<float>(y, x) = std::pow(std::max(a * b, 0.0f), 4.0f);
    }
#pragma omp parallel for
  for(int y = 0; y < m.rows; y++) {
    auto* row     = m.ptr<cv::Vec4b>(y);
    const float d = depth * (0.4f + 0.6f * y / m.rows);
    for(int x = 0; x < m.cols; x++) {
      const float l       = net.at<float>(y / 2, x / 2) * light * 220;
      const float tint[3] = {20, 90, 140};
      for(int i = 0; i < 3; i++) row[x][i] = cv::saturate_cast<uint8_t>(fx::mix((float)row[x][i], tint[i], d) + l);
    }
  }
  return true;
}

} // namespace

void add_noise(mu::ABIContext* abi, uint64_t g) {
  auto speed = [](float d) { return fx::num("speed", "速度", d, -20, 20, 0.1f); };
  fx::add(abi, g++, "ディスプレイスメントマップ", "マップの明るさで画素をずらす",
          {fx::choice("map_type", "マップ", 1, "自身の明るさ|ノイズ|縞|同心円"), fx::num("scale_x", "横のずれ", 40, -500, 500), fx::num("scale_y", "縦のずれ", 40, -500, 500), fx::num("size", "模様の大きさ", 80, 2, 1000), speed(1)}, &displacement);
  fx::add(abi, g++, "タービュレントディスプレイス", "フラクタルノイズで有機的に歪ませる", {fx::num("amount", "適用量", 40, 0, 500), fx::num("size", "サイズ", 90, 2, 1000), fx::num("complexity", "複雑度", 3, 1, 8, 0.1f), fx::num("evolution", "展開", 0, -3600, 3600), speed(1)}, &turbulent);
  fx::add(abi, g++, "ラスター(波形ゆがみ)", "走査線ごとに波形でずらす", {fx::num("width", "振幅", 30, -500, 500), fx::num("height", "周期", 100, 2, 2000), speed(1), fx::choice("waveform", "波形", 0, "正弦波|三角波|矩形波"), fx::num("angle", "角度", 0, -360, 360)}, &raster);
  fx::add(abi, g++, "陽炎", "下から立ちのぼる熱の揺らぎ", {fx::num("amount", "強さ", 12, 0, 100), fx::num("scale", "細かさ", 30, 2, 500), speed(3)}, &heat_haze);
  fx::add(abi, g++, "リキッドディストーション", "液体のように流れる歪み", {fx::num("strength", "強さ", 60, 0, 500), fx::num("scale", "大きさ", 180, 2, 1000), speed(1)}, &liquid);
  fx::add(abi, g++, "水中ゆらぎ(コースティクス)", "水面越しの屈折と光の網目", {fx::num("wave_height", "波の高さ", 10, 0, 100), fx::num("size", "模様の大きさ", 100, 4, 1000), fx::num("depth", "深さ(青み)", 40, 0, 100), fx::num("light", "光の強さ", 45, 0, 200), speed(1)}, &underwater);
}

} // namespace distort
