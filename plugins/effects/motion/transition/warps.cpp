// 歪みを伴う切り替え
#include "tr_common.hpp"

namespace tr {
namespace {

void cross_warp(Ctx& c) {
  const float deg[] = {0, 180, 90, 270};
  const Axis a(deg[std::clamp(c.choice("direction", 0), 0, 3)], c.w(), c.h());
  const float cx = c.w() / 2.0f, cy = c.h() / 2.0f;
  // 進む側から順に、中心に縮んでいた像が元の大きさに戻る
  auto weight = [&](int x, int y) { return smooth(c.t * 2 - a.at(x, y)); };
  warp(c, [&](int x, int y) {
    const float k = weight(x, y);
    return cv::Point2f(cx + (x - cx) * k, cy + (y - cy) * k);
  });
#pragma omp parallel for schedule(static)
  for(int y = 0; y < c.h(); y++) {
    Vec4b* d = c.out.ptr<Vec4b>(y);
    for(int x = 0; x < c.w(); x++) d[x][3] = uint8_t(d[x][3] * weight(x, y));
  }
}

void ripple_in(Ctx& c) {
  const float u = 1 - c.t, amp = c.num("amplitude", 40) * u;
  const float len = std::max(c.num("length", 80), 2.0f), phase = c.num("speed", 3) * 2 * PI * (c.sec - c.t);
  const float cx = c.w() / 2.0f, cy = c.h() / 2.0f;
  warp(
    c,
    [&](int x, int y) {
      const float dx = x - cx, dy = y - cy, r = std::sqrt(dx * dx + dy * dy) + 1e-3f;
      const float o = std::sin(r * 2 * PI / len - phase) * amp / r;
      return cv::Point2f(x + dx * o, y + dy * o);
    },
    cv::BORDER_REFLECT_101);
  scale_alpha(c.out, c.t * 1.5f);
}

void swirl_in(Ctx& c) {
  const float u = 1 - c.t, angle = c.num("angle", 540) * PI / 180 * u;
  const float cx = c.w() / 2.0f, cy = c.h() / 2.0f;
  const float R = std::max(std::sqrt(cx * cx + cy * cy) * c.num("radius", 100) / 100, 1.0f);
  warp(c, [&](int x, int y) {
    const float dx = x - cx, dy = y - cy, k = std::max(1 - std::sqrt(dx * dx + dy * dy) / R, 0.0f);
    const float th = angle * k * k, cs = std::cos(th), sn = std::sin(th);
    return cv::Point2f(cx + dx * cs - dy * sn, cy + dx * sn + dy * cs);
  });
  scale_alpha(c.out, c.t * 1.5f);
}

void morph(Ctx& c) {
  const float k = c.num("strength", 150) * (1 - c.t) / 255.0f;
  cv::Mat field;
  // 縮小してぼかした色を移動量の元にする
  cv::resize(c.src, field, cv::Size(std::max(c.w() / 8, 1), std::max(c.h() / 8, 1)), 0, 0, cv::INTER_AREA);
  cv::blur(field, field, cv::Size(5, 5));
  cv::resize(field, field, c.src.size(), 0, 0, cv::INTER_LINEAR);
  warp(
    c,
    [&](int x, int y) {
      const Vec4b v = field.at<Vec4b>(y, x);
      return cv::Point2f(x + (v[0] - v[2]) * k, y + (v[1] - 128) * k);
    },
    cv::BORDER_REFLECT_101);
  scale_alpha(c.out, c.t * 1.3f);
}

} // namespace

void register_warps() {
  add<cross_warp>("クロスワープ", "引き伸ばし歪みで切り替わる", fx::choice("direction", "進む向き", 0, "右へ|左へ|下へ|上へ"));
  add<ripple_in>("波打ち出現", "波紋に揺れながら現れる", fx::num("amplitude", "振幅(px)", 40, 0, 500), fx::num("length", "波長(px)", 80, 2, 1000), fx::num("speed", "速さ(波/秒)", 3, -20, 20, 0.1f));
  add<swirl_in>("渦出現", "渦を巻きながら現れる", fx::num("angle", "ねじれ角", 540, -2880, 2880), fx::num("radius", "半径(%)", 100, 1, 300));
  add<morph>("モーフ出現", "画像の色で歪ませながら現れる", fx::num("strength", "歪みの強さ(px)", 150, 0, 1000));
}

} // namespace tr
