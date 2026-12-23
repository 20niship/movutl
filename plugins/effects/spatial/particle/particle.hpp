// パーティクル/複製エフェクト内の共通部品
#pragma once
#include <fx_raster.hpp>

namespace particle {

using fx::PI;
using fx::rad;

// 乱数列。(番号, 系列, シード)から0..1を返す
struct Rand {
  int seed;
  float operator()(int i, int k) const { return fx::hash01(i, k, seed); }
  float range(int i, int k, float lo, float hi) const { return lo + (hi - lo) * (*this)(i, k); }
  float signed1(int i, int k) const { return (*this)(i, k) * 2 - 1; }
};
inline Rand rand_of(const cutil::Prop& p, int def = 1) { return {(int)fx::get(p, "seed", (float)def)}; }

inline cv::Mat source(mu::FilterInData* f) { return fx::view(f->img).clone(); }

// 長辺がsize(px)になるように縮小した画像。小さくしてから重ねるとジャギが出ない
inline cv::Mat sprite(const cv::Mat& src, float size) {
  const float k = std::clamp(size / (float)std::max(src.cols, src.rows), 0.0f, 4.0f);
  cv::Mat out;
  cv::resize(src, out, cv::Size(std::max(1, (int)std::lround(src.cols * k)), std::max(1, (int)std::lround(src.rows * k))), 0, 0, k < 1 ? cv::INTER_AREA : cv::INTER_LINEAR);
  return out;
}

inline cv::Mat blank(int w, int h) { return cv::Mat(std::clamp(h, 1, 4096), std::clamp(w, 1, 4096), CV_8UC4, cv::Scalar(0, 0, 0, 0)); }

// spの中心を(x,y)に置いて重ねる
inline void stamp(cv::Mat& dst, const cv::Mat& sp, float x, float y, float scale = 1, float deg = 0, float opacity = 1, float shade = 1) { fx::blit(dst, sp, fx::place(sp, x, y, scale, scale, deg), opacity, shade); }

inline int count_of(const cutil::Prop& p, int def, int max) { return std::clamp((int)fx::get(p, "count", (float)def), 0, max); }

void add_emit(mu::ABIContext* abi, uint64_t guid);
void add_ambient(mu::ABIContext* abi, uint64_t guid);
void add_break(mu::ABIContext* abi, uint64_t guid);
void add_array(mu::ABIContext* abi, uint64_t guid);
void add_tile(mu::ABIContext* abi, uint64_t guid);

} // namespace particle
