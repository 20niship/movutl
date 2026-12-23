// 絵画・版画風: 油絵、カートゥーン、鉛筆、木炭、クロスハッチ、筆致、点描、木版画、コピー機
#include "common.hpp"

namespace st {
namespace {

bool oil_paint(void*, FilterInData* f, const Prop& p) {
  const int radius  = inum(p, "radius", 6, 1, 30);
  const float sharp = num(p, "sharpness", 4, 0.5f, 8);
  Mat img           = input(f);
  const int scale   = radius >= 3 ? 2 : 1;
  Mat s = shrink(img, scale), g = gray(s), sum, lsum, lsq;
  Mat c3;
  cv::cvtColor(s, c3, cv::COLOR_RGBA2RGB);
  cv::integral(c3, sum, CV_32S);
  cv::integral(g, lsum, lsq, CV_32S, CV_64F);
  const int r = std::max(1, radius / scale);
  Mat res     = s.clone();
  each(res, [&](Px& out, int x, int y) {
    float acc[3] = {0, 0, 0}, wsum = 0;
    for(int q = 0; q < 4; q++) {
      const int x0 = std::max(0, x - ((q & 1) ? 0 : r)), x1 = std::min(s.cols, x + ((q & 1) ? r : 0) + 1);
      const int y0 = std::max(0, y - ((q & 2) ? 0 : r)), y1 = std::min(s.rows, y + ((q & 2) ? r : 0) + 1);
      const float inv = 1.0f / ((x1 - x0) * (y1 - y0));
      const double l  = lsum.at<int>(y1, x1) - lsum.at<int>(y0, x1) - lsum.at<int>(y1, x0) + lsum.at<int>(y0, x0);
      const double l2 = lsq.at<double>(y1, x1) - lsq.at<double>(y0, x1) - lsq.at<double>(y1, x0) + lsq.at<double>(y0, x0);
      const float var = std::max(0.0f, (float)(l2 * inv - (l * inv) * (l * inv)));
      const float w   = std::pow(1.0f / (1.0f + var / 16.0f), sharp);
      const auto &a = sum.at<cv::Vec3i>(y0, x0), &b = sum.at<cv::Vec3i>(y0, x1), &c = sum.at<cv::Vec3i>(y1, x0), &d = sum.at<cv::Vec3i>(y1, x1);
      const float wn = std::max(w, 1e-12f);
      for(int i = 0; i < 3; i++) acc[i] += (d[i] - b[i] - c[i] + a[i]) * inv * wn;
      wsum += wn;
    }
    for(int i = 0; i < 3; i++) out[i] = u8(acc[i] / wsum);
  });
  Mat big = grow(res, img.size(), cv::INTER_CUBIC);
  each(img, [&](Px& c, int x, int y) {
    const Px& o = big.ptr<Px>(y)[x];
    c           = Px(o[0], o[1], o[2], c[3]);
  });
  return true;
}

bool cartoon(void*, FilterInData* f, const Prop& p) {
  const int levels  = inum(p, "levels", 5, 2, 32);
  const float thres = num(p, "edge_threshold", 60, 1, 255);
  const int width   = inum(p, "edge_width", 2, 1, 15);
  Mat img           = input(f);
  Mat s             = shrink(img, 2), flat;
  cv::cvtColor(s, flat, cv::COLOR_RGBA2RGB);
  cv::medianBlur(flat, flat, 5);
  cv::medianBlur(flat, flat, 5);
  flat  = grow(flat, img.size());
  Mat g = gray_on_white(img), dx, dy, mag;
  cv::GaussianBlur(g, g, {0, 0}, 1.0);
  cv::Sobel(g, dx, CV_32F, 1, 0);
  cv::Sobel(g, dy, CV_32F, 0, 1);
  cv::magnitude(dx, dy, mag);
  Mat edge = mag > thres * 2;
  if(width > 1) cv::dilate(edge, edge, cv::getStructuringElement(cv::MORPH_ELLIPSE, {width, width}));
  cv::GaussianBlur(edge, edge, {3, 3}, 0);
  const float step = 255.0f / (levels - 1);
  each(img, [&](Px& c, int x, int y) {
    const auto& v   = flat.ptr<cv::Vec3b>(y)[x];
    const float l   = 0.299f * v[0] + 0.587f * v[1] + 0.114f * v[2];
    const float q   = std::floor(l / step + 0.5f) * step;
    const float k   = (q + 8) / (l + 8);
    const float ink = 1 - edge.at<uint8_t>(y, x) / 255.0f;
    for(int i = 0; i < 3; i++) c[i] = u8(v[i] * k * ink);
  });
  return true;
}

// angle方向に伸びた線状ノイズ(0..1)
inline float streak(int x, int y, const cv::Point2f& d, int seed) {
  const float u = x * d.x + y * d.y, v = -x * d.y + y * d.x;
  return noise(u / 14.0f, v / 1.6f, seed);
}

bool sketch(void*, FilterInData* f, const Prop& p) {
  const float radius   = num(p, "radius", 6, 1, 60);
  const float strength = num(p, "strength", 100, 0, 300) / 100;
  const auto d         = dir(num(p, "angle", 45, -360, 360));
  Mat img              = input(f);
  Mat g                = gray_on_white(img);
  Mat bg               = blur(g, radius);
  each(img, [&](Px& c, int x, int y) {
    const float v = g.at<uint8_t>(y, x), m = std::max<float>(1, bg.at<uint8_t>(y, x));
    const float line  = clamp01(1 - (1 - std::min(1.0f, (v + 4) / (m + 4))) * 4 * strength);
    const float dark  = 1 - v / 255.0f;
    const float hatch = 1 - clamp01((streak(x, y, d, 3) - 0.35f) * 2.5f) * dark * std::min(1.0f, strength) * 0.8f;
    const float o     = 250 * line * hatch;
    c                 = Px(u8(o), u8(o), u8(o * 0.98f), c[3]);
  });
  return true;
}

bool charcoal(void*, FilterInData* f, const Prop& p) {
  const float radius = num(p, "radius", 2, 0.3f, 20);
  const float grain  = num(p, "grain", 60, 0, 100) / 100;
  const float strong = num(p, "strength", 100, 0, 300) / 100;
  Mat img            = input(f);
  Mat g              = blur(gray_on_white(img), radius), dx, dy, mag;
  cv::Sobel(g, dx, CV_32F, 1, 0);
  cv::Sobel(g, dy, CV_32F, 0, 1);
  cv::magnitude(dx, dy, mag);
  const auto d = dir(-35);
  each(img, [&](Px& c, int x, int y) {
    const float e     = clamp01(mag.at<float>(y, x) / 90.0f);
    const float dark  = std::pow(1 - g.at<uint8_t>(y, x) / 255.0f, 1.3f);
    const float tooth = noise(x / 2.0f, y / 2.0f, 9) - 0.5f;
    const float s     = streak(x, y, d, 5) - 0.5f;
    const float ink   = clamp01((e * 1.1f + dark * 0.85f) * strong + (tooth * 1.2f + s * 0.8f) * grain * (0.2f + dark + e));
    const float o     = 238 + tooth * 14 * grain - ink * 215;
    c                 = Px(u8(o), u8(o * 0.985f), u8(o * 0.955f), c[3]);
  });
  return true;
}

bool crosshatch(void*, FilterInData* f, const Prop& p) {
  const float spacing = num(p, "spacing", 9, 3, 100);
  const float width   = num(p, "width", 2, 0.5f, 50);
  const int levels    = inum(p, "levels", 4, 1, 4);
  const bool keep     = fx::get_check(p, "keep_color", false);
  const auto ink = col(p, "ink", 30, 30, 40), paper = col(p, "paper", 246, 242, 232);
  Mat img = input(f);
  Mat g   = blur(gray_on_white(img), 1.0);
  each(img, [&](Px& c, int x, int y) {
    const float dark = 1 - g.at<uint8_t>(y, x) / 255.0f;
    float cover      = 0;
    const float u[4] = {(x + y) * 0.7071f, (x - y) * 0.7071f, (float)y, (float)x};
    for(int i = 0; i < levels; i++) {
      if(dark < (i + 0.5f) / (levels + 0.5f)) break;
      const float m = u[i] - std::floor(u[i] / spacing) * spacing;
      cover         = std::max(cover, clamp01(width / 2 + 0.5f - std::abs(m - spacing / 2)));
    }
    const cv::Vec3f line = keep ? cv::Vec3f(c[0] * 0.7f, c[1] * 0.7f, c[2] * 0.7f) : ink;
    const cv::Vec3f o    = paper + (line - paper) * cover;
    c                    = Px(u8(o[0]), u8(o[1]), u8(o[2]), c[3]);
  });
  return true;
}

bool brush(void*, FilterInData* f, const Prop& p) {
  const float angle   = num(p, "angle", 35, -360, 360);
  const float length  = num(p, "length", 24, 1, 300);
  const int size      = inum(p, "size", 6, 1, 80);
  const float density = num(p, "density", 100, 10, 300) / 100;
  const float jitter  = num(p, "jitter", 20, 0, 180);
  Mat img             = input(f);
  const Mat src       = img.clone();
  const float step    = std::max(2.0f, std::max(size * 0.9f, 2.0f) / std::sqrt(density));
  const int nx = (int)(src.cols / step) + 1, ny = (int)(src.rows / step) + 1;
  const int64_t n = (int64_t)nx * ny;
  int64_t mul     = 7919; // 描く順番をばらけさせる(nと互いに素な乗数)
  while(std::__gcd(mul, n) != 1) mul++;
  struct Stroke {
    float x, y, dx, dy;
    cv::Scalar color;
  };
  std::vector<Stroke> strokes;
  for(int64_t i = 0; i < n; i++) {
    const int k = (int)((i * mul) % n), gx = k % nx, gy = k / nx;
    const float x = (gx + fx::hash01(gx, gy, 1)) * step, y = (gy + fx::hash01(gx, gy, 2)) * step;
    const Px c = at(src, (int)x, (int)y);
    if(c[3] < 8) continue;
    const auto d      = dir(angle + (fx::hash01(gx, gy, 3) - 0.5f) * 2 * jitter);
    const float h     = length * (0.6f + 0.8f * fx::hash01(gx, gy, 4)) / 2;
    const float shade = 0.9f + 0.2f * fx::hash01(gx, gy, 5);
    strokes.push_back({x, y, d.x * h, d.y * h, cv::Scalar(u8(c[0] * shade), u8(c[1] * shade), u8(c[2] * shade), c[3])});
  }
  banded(img, [&](Mat& roi, int y0, int y1) {
    for(const auto& s : strokes) {
      const float ext = std::abs(s.dy) + size;
      if(s.y + ext < y0 || s.y - ext > y1) continue;
      cv::line(roi, {cvRound((s.x - s.dx) * 4), cvRound((s.y - s.dy - y0) * 4)}, {cvRound((s.x + s.dx) * 4), cvRound((s.y + s.dy - y0) * 4)}, s.color, size, cv::LINE_AA, 2);
    }
  });
  return true;
}

bool pointillism(void*, FilterInData* f, const Prop& p) {
  const float dot    = num(p, "dot_size", 10, 2, 100);
  const float jitter = num(p, "jitter", 70, 0, 100) / 100;
  const auto paper   = col(p, "paper", 245, 240, 228);
  Mat img            = input(f);
  const Mat src      = blur(img, dot * 0.2);
  each(img, [&](Px& c, int, int) { mix_rgb(c, paper, 1); });
  struct Dot {
    float x, y, r;
    cv::Scalar color;
  };
  std::vector<Dot> dots;
  for(int layer = 0; layer < 2; layer++) {
    const float step = dot * (layer ? 0.85f : 0.75f);
    for(int gy = 0; gy <= (int)(src.rows / step); gy++)
      for(int gx = 0; gx <= (int)(src.cols / step); gx++) {
        const float x = (gx + 0.5f * layer + (fx::hash01(gx, gy, 10 + layer) - 0.5f) * jitter * 1.4f) * step;
        const float y = (gy + 0.5f * layer + (fx::hash01(gx, gy, 20 + layer) - 0.5f) * jitter * 1.4f) * step;
        const Px s    = at(src, (int)x, (int)y);
        if(s[3] < 8) continue;
        // 色を少し散らして点描らしくする
        const float sat = 1.25f, l = lumaf(s) * 255, var = (fx::hash01(gx, gy, 30 + layer) - 0.5f) * 40;
        const float radius = dot * (layer ? 0.28f + 0.3f * (1 - lumaf(s)) : 0.62f);
        dots.push_back({x, y, radius, cv::Scalar(u8(l + (s[0] - l) * sat + var), u8(l + (s[1] - l) * sat), u8(l + (s[2] - l) * sat - var), s[3])});
      }
  }
  banded(img, [&](Mat& roi, int y0, int y1) {
    for(const auto& q : dots) {
      if(q.y + q.r + 1 < y0 || q.y - q.r - 1 > y1) continue;
      cv::circle(roi, {cvRound(q.x * 8), cvRound((q.y - y0) * 8)}, cvRound(q.r * 8), q.color, -1, cv::LINE_AA, 3);
    }
  });
  return true;
}

bool woodcut(void*, FilterInData* f, const Prop& p) {
  const float width    = num(p, "line_width", 9, 3, 100);
  const auto d         = dir(num(p, "angle", 20, -360, 360));
  const float contrast = num(p, "contrast", 120, 10, 400) / 100;
  const float warp     = num(p, "warp", 60, 0, 300) / 100;
  const auto ink = col(p, "ink", 35, 22, 16), paper = col(p, "paper", 240, 224, 190);
  Mat img = input(f);
  Mat g = gray_on_white(img), soft = blur(g, width * 0.8);
  each(img, [&](Px& c, int x, int y) {
    const float dark  = clamp01((0.5f - g.at<uint8_t>(y, x) / 255.0f) * contrast + 0.5f);
    const float v     = -x * d.y + y * d.x + soft.at<uint8_t>(y, x) / 255.0f * width * 2.5f * warp + (noise(x / 30.0f, y / 30.0f, 4) - 0.5f) * width * 0.8f;
    const float ph    = v / width - std::floor(v / width);
    const float cover = clamp01((dark / 2 - std::abs(ph - 0.5f)) * width + 0.5f);
    const cv::Vec3f o = paper + (ink - paper) * cover;
    c                 = Px(u8(o[0]), u8(o[1]), u8(o[2]), c[3]);
  });
  return true;
}

bool photocopy(void*, FilterInData* f, const Prop& p) {
  const float detail   = num(p, "detail", 8, 1, 60);
  const float darkness = num(p, "darkness", 50, 0, 100) / 100;
  const auto toner = col(p, "toner", 20, 20, 25), paper = col(p, "paper", 250, 250, 245);
  Mat img = input(f);
  Mat g = blur(gray_on_white(img), 0.8), mean = blur(g, detail);
  each(img, [&](Px& c, int x, int y) {
    const float v = g.at<uint8_t>(y, x), m = mean.at<uint8_t>(y, x);
    const float edge  = clamp01((m - v - 3) / 14.0f);
    const float solid = clamp01((darkness * 200 - v) / 24.0f);
    const float grain = (fx::hash01(x, y, 7) - 0.5f) * 0.25f;
    const float t     = clamp01(std::max(edge, solid) + grain * std::max(edge, solid));
    const cv::Vec3f o = paper + (toner - paper) * t;
    c                 = Px(u8(o[0]), u8(o[1]), u8(o[2]), c[3]);
  });
  return true;
}

} // namespace

void register_paint(mu::ABIContext* abi) {
  uint64_t id = 0x25000;
  fx::add(abi, id++, "油絵風", "Kuwaharaフィルタで筆塗り風にする", {fx::num("radius", "半径", 6, 1, 30, 0.2f), fx::num("sharpness", "鋭さ", 4, 0.5f, 8, 0.1f)}, &oil_paint);
  fx::add(abi, id++, "カートゥーン", "平坦化と輪郭線でアニメ調にする", {fx::num("levels", "階調数", 5, 2, 32, 0.2f), fx::num("edge_threshold", "輪郭のしきい値", 60, 1, 255), fx::num("edge_width", "輪郭の太さ", 2, 1, 15, 0.1f)}, &cartoon);
  fx::add(abi, id++, "鉛筆スケッチ", "鉛筆画風の線とハッチング", {fx::num("radius", "線の太さ", 6, 1, 60, 0.2f), fx::num("strength", "濃さ", 100, 0, 300), fx::num("angle", "ハッチングの角度", 45, -360, 360)}, &sketch);
  fx::add(abi, id++, "木炭画", "木炭デッサン風", {fx::num("radius", "ぼかし", 2, 0.3f, 20, 0.1f), fx::num("strength", "濃さ", 100, 0, 300), fx::num("grain", "紙の粒子", 60, 0, 100)}, &charcoal);
  fx::add(abi, id++, "クロスハッチ", "明度に応じた斜線の重ねで描く",
          {fx::num("spacing", "線の間隔", 9, 3, 100, 0.2f), fx::num("width", "線の太さ", 2, 0.5f, 50, 0.1f), fx::num("levels", "重ねる段数", 4, 1, 4, 0.05f), fx::check("keep_color", "元の色で描く", false), fx::color("ink", "線の色", 30, 30, 40), fx::color("paper", "紙の色", 246, 242, 232)},
          &crosshatch);
  fx::add(abi, id++, "ブラシストローク", "短い筆致の集まりにする", {fx::num("angle", "角度", 35, -360, 360), fx::num("length", "長さ", 24, 1, 300), fx::num("size", "太さ", 6, 1, 80, 0.2f), fx::num("density", "密度", 100, 10, 300), fx::num("jitter", "角度のばらつき", 20, 0, 180)}, &brush);
  fx::add(abi, id++, "点描", "大小の色点で再構成", {fx::num("dot_size", "点の大きさ", 10, 2, 100, 0.2f), fx::num("jitter", "位置のばらつき", 70, 0, 100), fx::color("paper", "下地の色", 245, 240, 228)}, &pointillism);
  fx::add(abi, id++, "木版画風", "彫り跡の線で明暗を表す",
          {fx::num("line_width", "線の間隔", 9, 3, 100, 0.2f), fx::num("angle", "角度", 20, -360, 360), fx::num("contrast", "コントラスト", 120, 10, 400), fx::num("warp", "線のうねり", 60, 0, 300), fx::color("ink", "墨の色", 35, 22, 16), fx::color("paper", "紙の色", 240, 224, 190)}, &woodcut);
  fx::add(abi, id++, "線画化(写真)", "輪郭を強調したコピー機風の2値化", {fx::num("detail", "線の細かさ", 8, 1, 60, 0.2f), fx::num("darkness", "黒つぶれ量", 50, 0, 100), fx::color("toner", "線の色", 20, 20, 25), fx::color("paper", "紙の色", 250, 250, 245)}, &photocopy);
}

} // namespace st
