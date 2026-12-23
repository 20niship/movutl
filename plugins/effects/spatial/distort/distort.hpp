// 変形エフェクト内の共通部品
#pragma once
#include <fx_raster.hpp>

namespace distort {

using fx::PI;
using fx::rad;

// 中心(画像中心からの%指定)と基準半径(短辺の半分に対する%)
struct Frame {
  float w, h, cx, cy, r;
};
inline Frame frame(const mu::FilterInData* f, const cutil::Prop& p, float def_radius = 100) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  return {w, h, w * (0.5f + fx::get(p, "cx", 0) / 100), h * (0.5f + fx::get(p, "cy", 0) / 100), std::max(1.0f, std::min(w, h) * 0.5f * fx::get(p, "radius", def_radius) / 100)};
}

// 中心からの極座標で変形する(半径r内だけ)。fn(t, d, ang) は t=d/r を受けて読み出し元の距離と角度を書き換える
template <class Fn> inline bool radial(mu::FilterInData* f, const Frame& c, Fn fn, fx::Edge edge = fx::Edge::Clamp) {
  return fx::warp_image(
    f,
    [=](float x, float y, float& sx, float& sy) {
      const float dx = x - c.cx, dy = y - c.cy;
      float d = std::hypot(dx, dy);
      if(d >= c.r) return true;
      float a = std::atan2(dy, dx);
      fn(d / c.r, d, a);
      sx = c.cx + d * std::cos(a), sy = c.cy + d * std::sin(a);
      return true;
    },
    edge);
}

// グリッド(nx×ny分割)の格子点をpos(u,v)へ移して画像を貼り直す。はみ出す分はキャンバスを広げる
template <class Fn> inline bool mesh(mu::FilterInData* f, int nx, int ny, Fn pos) {
  const cv::Mat src = fx::view(f->img).clone();
  const float w = (float)src.cols, h = (float)src.rows;
  std::vector<cv::Point2f> pts((nx + 1) * (ny + 1));
  float ex = 0, ey = 0;
  for(int j = 0; j <= ny; j++)
    for(int i = 0; i <= nx; i++) {
      const cv::Point2f q   = pos((float)i / nx, (float)j / ny);
      pts[j * (nx + 1) + i] = q;
      ex                    = std::max({ex, -q.x, q.x - w});
      ey                    = std::max({ey, -q.y, q.y - h});
    }
  cv::Mat dst = fx::padded(cv::Mat(src.rows, src.cols, CV_8UC4, cv::Scalar(0, 0, 0, 0)), ex, ey);
  const cv::Point2f o((dst.cols - src.cols) * 0.5f, (dst.rows - src.rows) * 0.5f);
  constexpr int BAND = 48;
#pragma omp parallel for schedule(dynamic, 1)
  for(int y0 = 0; y0 < dst.rows; y0 += BAND)
    for(int j = 0; j < ny; j++)
      for(int i = 0; i < nx; i++) {
        auto at                 = [&](int a, int b) { return pts[b * (nx + 1) + a] + o; };
        auto uv                 = [&](int a, int b) { return cv::Point2f(w * a / nx, h * b / ny); };
        const cv::Point2f d1[3] = {at(i, j), at(i + 1, j), at(i + 1, j + 1)}, s1[3] = {uv(i, j), uv(i + 1, j), uv(i + 1, j + 1)};
        const cv::Point2f d2[3] = {at(i, j), at(i + 1, j + 1), at(i, j + 1)}, s2[3] = {uv(i, j), uv(i + 1, j + 1), uv(i, j + 1)};
        fx::triangle(dst, src, d1, s1, 1.0f, 1.0f, y0, y0 + BAND);
        fx::triangle(dst, src, d2, s2, 1.0f, 1.0f, y0, y0 + BAND);
      }
  return fx::output(f, dst);
}

void add_geometry(mu::ABIContext* abi, uint64_t guid);
void add_radial(mu::ABIContext* abi, uint64_t guid);
void add_noise(mu::ABIContext* abi, uint64_t guid);
void add_glass(mu::ABIContext* abi, uint64_t guid);
void add_surface(mu::ABIContext* abi, uint64_t guid);
void add_cut(mu::ABIContext* abi, uint64_t guid);

} // namespace distort
