// 一方向だけのフェザー(縁の片側は鋭いまま、反対側をやわらかくする)
#include "key_util.hpp"

namespace key {
namespace {

bool proc_side_feather(void*, mu::FilterInData* f, const cutil::Prop& p) {
  cv::Mat m         = fx::view(f->img);
  const float range = std::max(0.0f, std::min(500.0f, fx::get(p, "range", 40)));
  const float a     = fx::get(p, "angle", 0) * 3.14159265f / 180;
  const float dx = std::cos(a), dy = std::sin(a);
  if(range < 0.5f) return true;
  cv::Mat alpha;
  cv::extractChannel(m, alpha, 3);
  const int steps = std::min(64, (int)std::ceil(range));
  cv::Mat out     = alpha.clone();
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* d = out.ptr<uint8_t>(y);
    for(int x = 0; x < m.cols; x++) {
      if(!d[x]) continue;
      // 指定方向にrange進む間に透明(または画像外)へ出るまでの距離で不透明度を落とす
      float t = 1.0f;
      for(int i = 1; i <= steps; i++) {
        const float s = range * i / steps;
        const int xx = (int)std::lround(x + dx * s), yy = (int)std::lround(y + dy * s);
        if(xx < 0 || yy < 0 || xx >= m.cols || yy >= m.rows || alpha.at<uint8_t>(yy, xx) < 128) {
          t = (float)(i - 1) / steps;
          break;
        }
      }
      d[x] = cv::saturate_cast<uint8_t>(d[x] * t * t * (3 - 2 * t));
    }
  }
  cv::insertChannel(out, m, 3);
  f->img->has_alpha = true;
  return true;
}

} // namespace

void register_side_feather(mu::ABIContext* abi) { fx::add(abi, 0x22300, "方向フェザー", "指定した方向の縁だけをやわらかくする", {fx::num("range", "ぼかし幅", 40, 0, 500), fx::num("angle", "方向(度)", 0, -360, 360)}, &proc_side_feather); }

} // namespace key
