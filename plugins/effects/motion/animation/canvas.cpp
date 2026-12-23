#include "canvas.hpp"

namespace anim {

cv::Matx33f matrix(const cv::Rect2f& r, const cv::Size& img, const Xf& x) {
  const float cx = r.x + r.width / 2 - img.width / 2.0f, cy = r.y + r.height / 2 - img.height / 2.0f;
  const float d = PI / 180.0f;
  const cv::Matx33f rz(std::cos(x.rz * d), -std::sin(x.rz * d), 0, std::sin(x.rz * d), std::cos(x.rz * d), 0, 0, 0, 1);
  const cv::Matx33f rxm(1, 0, 0, 0, std::cos(x.rx * d), -std::sin(x.rx * d), 0, std::sin(x.rx * d), std::cos(x.rx * d));
  const cv::Matx33f rym(std::cos(x.ry * d), 0, std::sin(x.ry * d), 0, 1, 0, -std::sin(x.ry * d), 0, std::cos(x.ry * d));
  const cv::Matx33f R = rym * rxm * rz;
  const float F       = std::max({r.width, r.height, 64.0f}) * 2.0f; // 遠近の焦点距離
  const cv::Matx33f H(R(0, 0), R(0, 1), 0, R(1, 0), R(1, 1), 0, R(2, 0) / F, R(2, 1) / F, 1);
  const cv::Matx33f to(1, 0, cx + x.pivot.x + x.dx, 0, 1, cy + x.pivot.y + x.dy, 0, 0, 1);
  const cv::Matx33f S(x.sx, 0, 0, 0, x.sy, 0, 0, 0, 1);
  const cv::Matx33f from(1, 0, -(r.width / 2 + x.pivot.x), 0, 1, -(r.height / 2 + x.pivot.y), 0, 0, 1);
  return to * H * S * from;
}

cv::Mat premultiply(const cv::Mat& a) {
  cv::Mat out(a.size(), CV_8UC4);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < a.rows; y++) {
    const uint8_t* s = a.ptr<uint8_t>(y);
    uint8_t* d       = out.ptr<uint8_t>(y);
    for(int x = 0; x < a.cols; x++, s += 4, d += 4) {
      const int al = s[3];
      d[0]         = (uint8_t)((s[0] * al + 127) / 255);
      d[1]         = (uint8_t)((s[1] * al + 127) / 255);
      d[2]         = (uint8_t)((s[2] * al + 127) / 255);
      d[3]         = (uint8_t)al;
    }
  }
  return out;
}

// Image::set_cv_imgはimage.cpp経由で本体全体をリンクしてしまう(Tracyが非PICで失敗する)ので、インラインのresizeで書き戻す
void store(mu::Image* img, const cv::Mat& m) {
  img->resize(m.cols, m.rows);
  cv::Mat out = fx::view(img);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    const uint8_t* s = m.ptr<uint8_t>(y);
    uint8_t* d       = out.ptr<uint8_t>(y);
    for(int x = 0; x < m.cols; x++, s += 4, d += 4) {
      const int al = s[3];
      for(int i = 0; i < 3; i++) d[i] = al == 0 ? 0 : al == 255 ? s[i] : (uint8_t)std::min(255, (s[i] * 255 + al / 2) / al);
      d[3] = (uint8_t)al;
    }
  }
  img->has_alpha = true; // falseのままだと透明部分が黒で合成される
}

Canvas::Canvas(mu::Image* img) : img_(img), size_((int)img->width, (int)img->height), src_(premultiply(fx::view(img))) {}

void Canvas::draw(const cv::Rect& r, const cv::Matx33f& m, const Style& s) { draw_image(src_, m, s, r); }

void Canvas::draw_image(const cv::Mat& px, const cv::Matx33f& m, const Style& s, const cv::Rect& r) {
  const cv::Rect roi = (r.empty() ? cv::Rect(0, 0, px.cols, px.rows) : r) & cv::Rect(0, 0, px.cols, px.rows);
  if(roi.empty() || s.alpha <= 0.002f) return;
  items_.push_back({px(roi), m, s});
}

static void blend(cv::Mat& dst, const cv::Mat& src, const Style& s) {
  if(s.additive && s.tint <= 0) {
    cv::addWeighted(dst, 1.0, src, std::clamp(s.alpha, 0.0f, 1.0f), 0.0, dst);
    return;
  }
  const int a = (int)std::lround(std::clamp(s.alpha, 0.0f, 1.0f) * 256), k = (int)std::lround(std::clamp(s.tint, 0.0f, 1.0f) * 256);
#pragma omp parallel for schedule(static) if(dst.total() > 20000)
  for(int y = 0; y < dst.rows; y++) {
    const uint8_t* sp = src.ptr<uint8_t>(y);
    uint8_t* d        = dst.ptr<uint8_t>(y);
    for(int x = 0; x < dst.cols; x++, sp += 4, d += 4) {
      if(sp[3] == 0) continue;
      if(sp[3] == 255 && a == 256 && !k && !s.additive) { // 不透明をそのまま重ねるのが大半なので近道
        std::memcpy(d, sp, 4);
        continue;
      }
      int c[4] = {sp[0], sp[1], sp[2], sp[3]};
      if(k)
        for(int i = 0; i < 3; i++) c[i] += ((s.color[i] * c[3] / 255 - c[i]) * k) >> 8;
      for(int i = 0; i < 4; i++) c[i] = (c[i] * a + 128) >> 8;
      const int inv = s.additive ? 255 : 255 - c[3];
      for(int i = 0; i < 4; i++) d[i] = (uint8_t)std::min(255, c[i] + (d[i] * inv + 127) / 255);
    }
  }
}

void Canvas::commit(bool expand) {
  const float hw = size_.width / 2.0f, hh = size_.height / 2.0f;
  // 1枚を等倍でそのまま描くだけなら元のまま
  if(items_.size() == 1) {
    const auto& it = items_[0];
    const cv::Matx33f id(1, 0, -hw, 0, 1, -hh, 0, 0, 1);
    if(it.px.data == src_.data && it.px.size() == size_ && cv::norm(it.m - id) < 1e-4 && it.s.alpha >= 0.999f && it.s.tint <= 0 && !it.s.additive) return;
  }
  std::vector<cv::Rect2f> boxes;
  float ex = hw, ey = hh;
  for(const auto& it : items_) {
    float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
    for(int i = 0; i < 4; i++) {
      const cv::Vec3f v = it.m * cv::Vec3f((i & 1) ? (float)it.px.cols : 0.0f, (i & 2) ? (float)it.px.rows : 0.0f, 1.0f);
      const float w     = std::max(v[2], 0.1f);
      const float x = std::clamp(v[0] / w, -1e5f, 1e5f), y = std::clamp(v[1] / w, -1e5f, 1e5f);
      x0 = std::min(x0, x), x1 = std::max(x1, x), y0 = std::min(y0, y), y1 = std::max(y1, y);
    }
    boxes.emplace_back(x0, y0, x1 - x0, y1 - y0);
    ex = std::max({ex, -x0, x1}), ey = std::max({ey, -y0, y1});
  }
  // 余白は1辺4096pxを超えない範囲に抑える(それより外は画面外とみなして切る)
  const int px   = std::min((int)std::ceil(ex - hw - 0.01f), std::max(0, (4096 - size_.width) / 2));
  const int py   = std::min((int)std::ceil(ey - hh - 0.01f), std::max(0, (4096 - size_.height) / 2));
  cv::Mat out    = cv::Mat::zeros(size_.height + (expand ? 2 * std::max(py, 0) : 0), size_.width + (expand ? 2 * std::max(px, 0) : 0), CV_8UC4);
  const float ox = out.cols / 2.0f, oy = out.rows / 2.0f;
  for(size_t i = 0; i < items_.size(); i++) {
    const auto& it      = items_[i];
    const cv::Rect2f& b = boxes[i];
    const int bx = (int)std::floor(b.x + ox), by = (int)std::floor(b.y + oy);
    const cv::Rect dst = cv::Rect(bx, by, (int)std::ceil(b.x + b.width + ox) - bx, (int)std::ceil(b.y + b.height + oy) - by) & cv::Rect(0, 0, out.cols, out.rows);
    if(dst.empty()) continue;
    // warpは画素中心基準なので0.5ずらす
    const cv::Matx33f m = cv::Matx33f(1, 0, ox - dst.x - 0.5f, 0, 1, oy - dst.y - 0.5f, 0, 0, 1) * it.m * cv::Matx33f(1, 0, 0.5f, 0, 1, 0.5f, 0, 0, 1);
    const bool affine   = std::abs(m(2, 0)) < 1e-7 && std::abs(m(2, 1)) < 1e-7;
    const bool shift    = affine && std::abs(m(0, 0) - 1) < 1e-4 && std::abs(m(1, 1) - 1) < 1e-4 && std::abs(m(0, 1)) < 1e-4 && std::abs(m(1, 0)) < 1e-4;
    const bool whole    = it.s.additive || (std::abs(m(0, 2) - std::round(m(0, 2))) < 0.02f && std::abs(m(1, 2) - std::round(m(1, 2))) < 0.02f);
    cv::Mat tmp;
    if(shift && whole) { // 整数の平行移動(とブラー用の分身)は切り出すだけでよい
      const cv::Rect r(dst.x + (int)std::lround(m(0, 2)), dst.y + (int)std::lround(m(1, 2)), it.px.cols, it.px.rows);
      const cv::Rect on = r & cv::Rect(0, 0, out.cols, out.rows);
      if(on.empty()) continue;
      cv::Mat d = out(on);
      blend(d, it.px(on - r.tl()), it.s);
      continue;
    }
    if(affine)
      cv::warpAffine(it.px, tmp, cv::Matx23f(m(0, 0), m(0, 1), m(0, 2), m(1, 0), m(1, 1), m(1, 2)), dst.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0, 0));
    else
      cv::warpPerspective(it.px, tmp, m, dst.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0, 0));
    cv::Mat d = out(dst);
    blend(d, tmp, it.s);
  }
  store(img_, out);
}

} // namespace anim
