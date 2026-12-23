// 紙や立体の表面に貼る変形: ページカール、円筒、球
#include "distort.hpp"

namespace distort {
namespace {

bool page_curl(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float a = rad(fx::get(p, "angle", -35)), nx = std::cos(a), ny = -std::sin(a);
  const float R        = std::max(1.0f, fx::get(p, "radius", 60));
  const float amount   = fx::clamp01(fx::get(p, "amount", 40) / 100);
  const mu::Vec4b back = fx::get_color(p, "back_color", mu::Vec4b(235, 232, 220, 255));
  // nの向きの端からめくれていく。lineは折り目の位置
  const float ext   = std::abs(nx) * w / 2 + std::abs(ny) * h / 2;
  const float line  = ext - amount * (2 * ext + PI * R);
  const cv::Mat src = fx::view(f->img).clone();
  cv::Mat dst       = fx::view(f->img);
#pragma omp parallel for schedule(dynamic, 8)
  for(int y = 0; y < dst.rows; y++)
    for(int x = 0; x < dst.cols; x++) {
      const float px = x + 0.5f, py = y + 0.5f;
      const float d = (px - w / 2) * nx + (py - h / 2) * ny - line; // 折り目からの距離
      auto at       = [&](float nd) { return fx::sample(src, px + (nd - d) * nx, py + (nd - d) * ny); };
      cv::Vec4f c(0, 0, 0, 0);
      auto put = [&](const cv::Vec4f& s, float shade, bool is_back) {
        if(c[3] >= 0.999f || s[3] <= 0) return;
        cv::Vec4f v = s;
        if(is_back)
          for(int i = 0; i < 3; i++) v[i] = fx::mix(v[i], back[i] * s[3], 0.85f);
        for(int i = 0; i < 3; i++) v[i] *= shade;
        const float k = 1 - c[3];
        for(int i = 0; i < 4; i++) c[i] += v[i] * k;
      };
      if(amount <= 0)
        put(at(d), 1, false);
      else {
        if(d < 0) put(at(PI * R - d), 0.92f, true); // 裏返って手前にある部分
        if(d >= 0 && d < R) {
          const float t = std::asin(std::clamp(d / R, 0.0f, 1.0f));
          put(at(R * (PI - t)), 0.65f + 0.35f * std::cos(t), true); // 円筒の上側
          put(at(R * t), 0.6f + 0.4f * std::cos(t), false);         // 円筒の下側
        }
        if(d < 0) put(at(d), 1 - 0.35f * fx::smooth(-R * 1.2f, 0, d), false);
        // めくれた紙が下に落とす影
        if(c[3] < 0.999f && d >= 0 && d < R * 2.5f) {
          const float s = 0.45f * (1 - d / (R * 2.5f)) * (1 - c[3]);
          c[3] += s;
        }
      }
      dst.at<cv::Vec4b>(y, x) = fx::unpremul(c);
    }
  f->img->has_alpha = true;
  return true;
}

bool cylinder(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float R     = std::max(1.0f, w / 2 * fx::get(p, "radius", 70) / 100);
  const float rot   = fx::get(p, "rotation", 30) / 360 + fx::time_sec(f) * fx::get(p, "speed", 0) / 360;
  const float light = fx::clamp01(fx::get(p, "light", 70) / 100);
  fx::warp_image(
    f,
    [=](float x, float y, float& sx, float& sy) {
      const float u = (x - w / 2) / R;
      if(std::abs(u) >= 1) return false;
      float t = std::asin(u) / (2 * PI) + 0.5f + rot;
      sx      = (t - std::floor(t)) * w;
      sy      = y;
      return true;
    },
    fx::Edge::Clamp);
  cv::Mat m = fx::view(f->img);
#pragma omp parallel for
  for(int x = 0; x < m.cols; x++) {
    const float u = std::min(1.0f, std::abs(x + 0.5f - w / 2) / R);
    const float s = 1 - light * (1 - std::sqrt(1 - u * u));
    for(int y = 0; y < m.rows; y++)
      for(int i = 0; i < 3; i++) m.at<cv::Vec4b>(y, x)[i] = (uint8_t)(m.at<cv::Vec4b>(y, x)[i] * s);
  }
  return true;
}

bool sphere3d(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float R  = std::max(1.0f, std::min(w, h) / 2 * fx::get(p, "radius", 90) / 100);
  const float rx = rad(fx::get(p, "rot_x", 20)), ry = rad(fx::get(p, "rot_y", 30) + fx::time_sec(f) * fx::get(p, "speed", 30));
  const float light = fx::clamp01(fx::get(p, "light", 70) / 100);
  const cv::Mat src = fx::view(f->img).clone();
  cv::Mat dst       = fx::view(f->img);
#pragma omp parallel for schedule(dynamic, 8)
  for(int y = 0; y < dst.rows; y++)
    for(int x = 0; x < dst.cols; x++) {
      const float u = (x + 0.5f - w / 2) / R, v = (y + 0.5f - h / 2) / R, r2 = u * u + v * v;
      auto& o = dst.at<cv::Vec4b>(y, x);
      o       = cv::Vec4b(0, 0, 0, 0);
      if(r2 >= 1) continue;
      const float z  = std::sqrt(1 - r2);
      const float y1 = v * std::cos(rx) - z * std::sin(rx), z1 = v * std::sin(rx) + z * std::cos(rx);
      const float x2 = u * std::cos(ry) - z1 * std::sin(ry), z2 = u * std::sin(ry) + z1 * std::cos(ry);
      const float lon = std::atan2(x2, z2) / (2 * PI) + 0.5f, lat = std::asin(std::clamp(y1, -1.0f, 1.0f)) / PI + 0.5f;
      cv::Vec4f c      = fx::sample(src, lon * w, lat * h, fx::Edge::Mirror);
      const float lit  = std::max(0.0f, -0.4f * u - 0.5f * v + 0.77f * z);
      const float s    = 1 - light + light * lit * 1.2f;
      const float spec = light * 140 * std::pow(lit, 24.0f);
      for(int i = 0; i < 3; i++) c[i] = c[i] * s + spec * c[3];
      const float aa = fx::clamp01((1 - std::sqrt(r2)) * R);
      for(int i = 0; i < 4; i++) c[i] *= aa;
      o = fx::unpremul(c);
    }
  f->img->has_alpha = true;
  return true;
}

} // namespace

void add_surface(mu::ABIContext* abi, uint64_t g) {
  fx::add(abi, g++, "ページカール", "紙の端がめくれる", {fx::num("amount", "めくれ量", 40, 0, 100), fx::num("angle", "めくる向き", -35, -360, 360), fx::num("radius", "丸みの半径", 60, 1, 500), fx::color("back_color", "裏面の色", 235, 232, 220)}, &page_curl);
  fx::add(abi, g++, "円筒に巻く", "画像を円柱面に貼って回転させる", {fx::num("radius", "半径", 70, 1, 100), fx::num("rotation", "回転", 30, -3600, 3600), fx::num("speed", "回転速度(度/秒)", 0, -720, 720), fx::num("light", "陰影", 70, 0, 100)}, &cylinder);
  fx::add(abi, g++, "球体マッピング", "画像を球に貼って回転させる", {fx::num("radius", "半径", 90, 1, 100), fx::num("rot_x", "X回転", 20, -360, 360), fx::num("rot_y", "Y回転", 30, -3600, 3600), fx::num("speed", "回転速度(度/秒)", 30, -720, 720), fx::num("light", "陰影", 70, 0, 100)}, &sphere3d);
}

} // namespace distort
