#include <algorithm>
#include <cmath>
#include <movutl/core/opencv_compat.hpp>
#include <movutl/raster/selection.hpp>

namespace mu {

PaintRect unite(const PaintRect& a, const PaintRect& b) {
  if(a.empty()) return b;
  if(b.empty()) return a;
  const int x = std::min(a.x, b.x), y = std::min(a.y, b.y);
  return {x, y, std::max(a.x + a.w, b.x + b.w) - x, std::max(a.y + a.h, b.y + b.h) - y};
}

Selection Selection::rect(int w, int h, int x0, int y0, int x1, int y1) {
  Selection s(w, h);
  x0 = std::clamp(x0, 0, w);
  x1 = std::clamp(x1, x0, w);
  for(int y = std::max(0, y0); y < std::min(h, y1); y++) std::fill_n(s.m.data() + (size_t)y * w + x0, x1 - x0, (uint8_t)255);
  return s;
}

Selection Selection::polygon(int w, int h, const std::vector<Vec2>& pts) {
  Selection s(w, h);
  if(pts.size() < 3) return s;
  std::vector<float> xs;
  for(int y = 0; y < h; y++) {
    const float yc = y + 0.5f;
    xs.clear();
    for(size_t i = 0, j = pts.size() - 1; i < pts.size(); j = i++) {
      const Vec2 &a = pts[j], &b = pts[i];
      if((a[1] <= yc) != (b[1] <= yc)) xs.push_back(a[0] + (yc - a[1]) / (b[1] - a[1]) * (b[0] - a[0]));
    }
    std::sort(xs.begin(), xs.end());
    for(size_t i = 0; i + 1 < xs.size(); i += 2) {
      // 画素の中心が[xs[i], xs[i+1])に入るもの
      const int x0 = (int)std::clamp(std::ceil(xs[i] - 0.5f), 0.0f, (float)w), x1 = (int)std::clamp(std::ceil(xs[i + 1] - 0.5f), 0.0f, (float)w);
      if(x1 > x0) std::fill_n(s.m.data() + (size_t)y * w + x0, x1 - x0, (uint8_t)255);
    }
  }
  return s;
}

PaintRect Selection::bounds() const {
  int x0 = w, y0 = h, x1 = -1, y1 = -1;
  for(int y = 0; y < h; y++) {
    const uint8_t* row = m.data() + (size_t)y * w;
    int l              = 0;
    while(l < w && !row[l]) l++;
    if(l == w) continue;
    int r = w - 1;
    while(!row[r]) r--;
    x0 = std::min(x0, l);
    x1 = std::max(x1, r);
    y0 = std::min(y0, y);
    y1 = y;
  }
  if(x1 < 0) return {};
  return {x0, y0, x1 - x0 + 1, y1 - y0 + 1};
}

void Selection::invert() {
  for(auto& v : m) v = 255 - v;
}

void Selection::combine(const Selection& s, SelectOp op) {
  if(s.w != w || s.h != h) return;
  if(op == SelectOp::Replace) {
    m = s.m;
    return;
  }
  for(size_t i = 0; i < m.size(); i++) {
    switch(op) {
      case SelectOp::Add: m[i] = std::max(m[i], s.m[i]); break;
      case SelectOp::Subtract: m[i] = std::min<uint8_t>(m[i], 255 - s.m[i]); break;
      default: m[i] = std::min(m[i], s.m[i]); break;
    }
  }
}

std::vector<SelectionEdge> Selection::outline() const {
  std::vector<SelectionEdge> out;
  const PaintRect b = bounds();
  if(b.empty()) return out;
  const auto inside = [&](int x, int y) { return x >= 0 && y >= 0 && x < w && y < h && m[(size_t)y * w + x] >= 128; };
  // 境界が続く間を1本の線分にまとめる
  for(int y = b.y; y <= b.y + b.h; y++) {
    for(int x = b.x, start = -1; x <= b.x + b.w; x++) {
      const bool edge = x < b.x + b.w && inside(x, y - 1) != inside(x, y);
      if(edge && start < 0) start = x;
      if(!edge && start >= 0) out.push_back({std::exchange(start, -1), y, x, y});
    }
  }
  for(int x = b.x; x <= b.x + b.w; x++) {
    for(int y = b.y, start = -1; y <= b.y + b.h; y++) {
      const bool edge = y < b.y + b.h && inside(x - 1, y) != inside(x, y);
      if(edge && start < 0) start = y;
      if(!edge && start >= 0) out.push_back({x, std::exchange(start, -1), x, y});
    }
  }
  return out;
}

Selection flood_select(const PixelBuffer8& ref, int x, int y, const FloodOptions& o, const Selection* limit) {
  const int w = ref.width(), h = ref.height();
  Selection out(w, h);
  if(x < 0 || y < 0 || x >= w || y >= h) return out;
  if(limit && (limit->w != w || limit->h != h)) limit = nullptr;

  // 透明な画素の色は見えないので、乗算済みアルファで比べる
  const auto premul = [](const Vec4b& c, int i) { return i == 3 ? (int)c[3] : c[i] * c[3] / 255; };
  const Vec4b seed  = ref(x, y);
  int sv[4];
  for(int i = 0; i < 4; i++) sv[i] = premul(seed, i);

  cv::Mat pass(h, w, CV_8U);
#pragma omp parallel for
  for(int j = 0; j < h; j++) {
    uint8_t* row = pass.ptr<uint8_t>(j);
    for(int i = 0; i < w; i++) {
      const Vec4b& c = ref(i, j);
      bool ok        = !limit || limit->m[(size_t)j * w + i] > 0;
      for(int k = 0; k < 4 && ok; k++) ok = std::abs(premul(c, k) - sv[k]) <= o.tolerance;
      row[i] = ok ? 255 : 0;
    }
  }
  if(!pass.at<uint8_t>(y, x)) return out;

  // 正方形で太らせると、太らせて戻した時に領域の角が欠けない
  const auto square = [](int r) { return cv::getStructuringElement(cv::MORPH_RECT, cv::Size(2 * r + 1, 2 * r + 1)); };
  cv::Mat region    = pass;
  if(o.contiguous) {
    // 隙間閉じ: 線を太らせた状態で辿り、見つけた領域を同じだけ太らせて線際まで戻す
    int r        = (std::clamp(o.close_gap, 0, 100) + 1) / 2;
    cv::Mat core = pass.clone();
    if(r > 0) {
      cv::Mat barrier = ~pass, thick;
      cv::dilate(barrier, thick, square(r));
      core = pass & ~thick;
      if(!core.at<uint8_t>(y, x)) { // 線のすぐ近くを指した時は隙間閉じをしない
        core = pass.clone();
        r    = 0;
      }
    }
    cv::floodFill(core, cv::Point(x, y), cv::Scalar(128), nullptr, cv::Scalar(), cv::Scalar(), 4);
    region = core == 128;
    if(r > 0) {
      cv::dilate(region, region, square(r));
      region &= pass;
    }
  }
  const int e = std::clamp(o.expand, -100, 100);
  if(e > 0) cv::dilate(region, region, square(e));
  if(e < 0) cv::erode(region, region, square(-e));

  for(int j = 0; j < h; j++) {
    const uint8_t* row = region.ptr<uint8_t>(j);
    for(int i = 0; i < w; i++) {
      const size_t p = (size_t)j * w + i;
      out.m[p]       = !row[i] ? 0 : limit ? limit->m[p] : 255;
    }
  }
  return out;
}

} // namespace mu
