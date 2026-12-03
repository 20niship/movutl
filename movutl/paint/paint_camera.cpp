#include <algorithm>
#include <cmath>
#include <movutl/paint/paint_camera.hpp>
#include <movutl/paint/paint_document.hpp>

namespace mu {

namespace {
constexpr float kDeg = 3.14159265f / 180.0f;
}

CameraPose PaintCamera::pose(int frame) const {
  const Vec4 v = clip.get((uint32_t)std::max(frame, 0));
  return {v[0], v[1], std::clamp(v[2], kMinScale, kMaxScale), v[3]}; // Back系のイージングは範囲を超える
}

void PaintCamera::set_key(int frame, const CameraPose& p) {
  const uint32_t f = (uint32_t)std::max(frame, 0);
  clip.add_keyframe(f, Vec4(p.x, p.y, std::clamp(p.scale, kMinScale, kMaxScale), p.angle), clip.get_ease_type(f));
}

bool PaintCamera::operator==(const PaintCamera& o) const {
  return std::equal(clip.keys.begin(), clip.keys.end(), o.clip.keys.begin(), o.clip.keys.end(), [](const AnimKeyframe<Vec4>& a, const AnimKeyframe<Vec4>& b) {
    for(int i = 0; i < 4; i++)
      if(a.value_[i] != b.value_[i]) return false;
    return a.frame_ == b.frame_ && a.type == b.type && a.ease_ == b.ease_ && a.ease2_ == b.ease2_ && a.ease3_ == b.ease3_ && a.ease4_ == b.ease4_;
  });
}

Vec2 camera_to_canvas(const CameraPose& p, int w, int h, const Vec2& out) {
  const float c = std::cos(p.angle * kDeg), s = std::sin(p.angle * kDeg);
  const float dx = (out[0] - w * 0.5f) * p.scale, dy = (out[1] - h * 0.5f) * p.scale;
  return Vec2(w * 0.5f + p.x + dx * c - dy * s, h * 0.5f + p.y + dx * s + dy * c);
}

std::array<Vec2, 4> camera_corners(const CameraPose& p, int w, int h) { return {camera_to_canvas(p, w, h, Vec2(0, 0)), camera_to_canvas(p, w, h, Vec2((float)w, 0)), camera_to_canvas(p, w, h, Vec2((float)w, (float)h)), camera_to_canvas(p, w, h, Vec2(0, (float)h))}; }

// ponytail: 双線形補間だけなので、大きく引く(scale>2)と細線がちらつく。気になれば縮小前に平均化する
void apply_camera(const PixelBuffer8& src, PixelBuffer8& dst, const CameraPose& p, const Vec4b& outside) {
  const int w = src.width(), h = src.height();
  if(dst.width() != w || dst.height() != h) dst.resize(w, h);
  if(p == CameraPose{}) {
    std::copy_n(src.data(), (size_t)w * h, dst.data());
    return;
  }
  const Vec2 o  = camera_to_canvas(p, w, h, Vec2(0.5f, 0.5f));
  const Vec2 ex = camera_to_canvas(p, w, h, Vec2(1.5f, 0.5f)), ey = camera_to_canvas(p, w, h, Vec2(0.5f, 1.5f));
#pragma omp parallel for schedule(static)
  for(int y = 0; y < h; y++) {
    for(int x = 0; x < w; x++) {
      // 画素の中心を基準にする
      const float u = o[0] + (ex[0] - o[0]) * x + (ey[0] - o[0]) * y - 0.5f;
      const float v = o[1] + (ex[1] - o[1]) * x + (ey[1] - o[1]) * y - 0.5f;
      const int u0 = (int)std::floor(u), v0 = (int)std::floor(v);
      const float fu = u - u0, fv = v - v0;
      float sum[4] = {}; // アルファを掛けた色(透明画素の色がにじまないように)
      for(int k = 0; k < 4; k++) {
        const int sx = u0 + (k & 1), sy = v0 + (k >> 1);
        const float weight = ((k & 1) ? fu : 1 - fu) * ((k >> 1) ? fv : 1 - fv);
        const Vec4b q      = sx >= 0 && sy >= 0 && sx < w && sy < h ? src(sx, sy) : outside;
        const float a      = q[3] * weight;
        for(int c = 0; c < 3; c++) sum[c] += q[c] * a;
        sum[3] += a;
      }
      Vec4b r;
      if(sum[3] >= 0.5f) {
        for(int c = 0; c < 3; c++) r[c] = (unsigned char)std::min(sum[c] / sum[3] + 0.5f, 255.0f);
        r[3] = (unsigned char)std::min(sum[3] + 0.5f, 255.0f);
      }
      dst(x, y) = r;
    }
  }
}

void render_paint_frame(const PaintDocument& d, PixelBuffer8& out, int frame, const Vec4b& bg) {
  const auto lock        = d.lock();
  const PaintTimeline* t = d.timeline();
  const CameraPose pose  = t && t->camera ? t->camera->pose(frame) : CameraPose{};
  if(pose == CameraPose{}) {
    d.composite_frame(out, frame, bg, false);
    return;
  }
  PixelBuffer8 canvas;
  d.composite_frame(canvas, frame, bg, false);
  apply_camera(canvas, out, pose, bg);
}

} // namespace mu
