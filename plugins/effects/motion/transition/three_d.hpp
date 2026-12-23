// 平面を3次元で回して描く部品。画像はすべて乗算済みアルファで扱う
#pragma once
#include "tr_common.hpp"
#include <array>

namespace tr {

using Quad3 = std::array<cv::Point3f, 4>; // 左上, 右上, 右下, 左下。zは奥が正

// 矩形(中心cen, 幅w, 高さh)を、中心まわりにX軸(rx)・Y軸(ry)で回した四隅
inline Quad3 rotated_rect(cv::Point3f cen, float w, float h, float rx, float ry) {
  Quad3 q;
  const float xs[] = {-w / 2, w / 2, w / 2, -w / 2}, ys[] = {-h / 2, -h / 2, h / 2, h / 2};
  for(int i = 0; i < 4; i++) {
    float x = xs[i], y = ys[i], z = 0;
    const float y1 = y * std::cos(rx) - z * std::sin(rx), z1 = y * std::sin(rx) + z * std::cos(rx);
    const float x2 = x * std::cos(ry) - z1 * std::sin(ry), z2 = x * std::sin(ry) + z1 * std::cos(ry);
    q[i] = cv::Point3f(cen.x + x2, cen.y + y1, cen.z + z2);
  }
  return q;
}

struct Camera {
  float cx, cy, focal; // 消失点と焦点距離(px)
  cv::Point2f project(const cv::Point3f& p) const {
    const float k = focal / std::max(focal + p.z, focal * 0.05f);
    return {cx + (p.x - cx) * k, cy + (p.y - cy) * k};
  }
};

// texの全面を四角形qに貼ってdstに重ねる。表面(頂点が画面上で時計回り)ならtrue側のtex/明るさを使う
inline void draw_quad(cv::Mat& dst, const cv::Mat& tex, const Quad3& q, const Camera& cam, float light = 1.0f, const Vec4b* back = nullptr, float alpha = 1.0f) {
  if(tex.empty()) return;
  std::vector<cv::Point2f> p(4);
  for(int i = 0; i < 4; i++) p[i] = cam.project(q[i]);
  const double area = cv::contourArea(p, true);
  if(std::abs(area) < 1.0) return;
  const cv::Rect box = cv::boundingRect(p) & cv::Rect(0, 0, dst.cols, dst.rows);
  if(box.empty()) return;
  std::vector<cv::Point2f> from = {{-0.5f, -0.5f}, {tex.cols - 0.5f, -0.5f}, {tex.cols - 0.5f, tex.rows - 0.5f}, {-0.5f, tex.rows - 0.5f}};
  for(auto& v : p) v -= cv::Point2f((float)box.x + 0.5f, (float)box.y + 0.5f);
  cv::Mat warped;
  cv::warpPerspective(tex, warped, cv::getPerspectiveTransform(from, p), box.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT);
  const bool is_back = area < 0 && back;
#pragma omp parallel for schedule(static) if(box.area() > 40000)
  for(int y = 0; y < box.height; y++) {
    const Vec4b* s = warped.ptr<Vec4b>(y);
    Vec4b* d       = dst.ptr<Vec4b>(box.y + y) + box.x;
    for(int x = 0; x < box.width; x++) {
      if(s[x][3] == 0) continue;
      Vec4b v = s[x];
      for(int i = 0; i < 3; i++) v[i] = cv::saturate_cast<uint8_t>((is_back ? (*back)[i] * v[3] / 255.0f : v[i]) * light);
      over_pm(d[x], v, alpha);
    }
  }
}

} // namespace tr
