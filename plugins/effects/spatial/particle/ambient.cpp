// 画像の上に重ねる降りもの・漂うもの: 雪、雨、ほこり、泡、キラキラ、星の飛来、紙吹雪、波紋
#include "particle.hpp"

namespace particle {
namespace {

// 共通の準備: 元の画像を残すかどうかを反映した描画先を作り、drawに渡す
template <class Fn> bool overlay(mu::FilterInData* f, const cutil::Prop& p, Fn draw) {
  cv::Mat dst = fx::get_check(p, "keep", true) ? source(f) : blank((int)f->img->width, (int)f->img->height);
  draw(dst, fx::time_sec(f), rand_of(p));
  return fx::output(f, dst);
}
inline float wrap(float v, float n) { return fx::fold(v, n, fx::Edge::Repeat); }

bool snow(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int count  = count_of(p, 400, 5000);
  const float size = fx::get(p, "size", 6), speed = fx::get(p, "speed", 90), wind = fx::get(p, "wind", 25);
  const mu::Vec4b col = fx::get_color(p, "color", mu::Vec4b(255, 255, 255, 255));
  return overlay(f, p, [&](cv::Mat& d, float t, Rand r) {
    for(int k = 0; k < count; k++) {
      const float depth = r.range(k, 2, 0.3f, 1.0f); // 手前ほど大きく速い
      const float x     = wrap(r(k, 0) * d.cols + wind * t * depth + std::sin(t * 1.5f + r(k, 3) * 6.28f) * 15 * depth, (float)d.cols);
      const float y     = wrap(r(k, 1) * d.rows + speed * t * depth, (float)d.rows);
      fx::disc(d, x, y, size * depth, col, 0.5f + 0.5f * depth, size * depth * 0.8f);
    }
  });
}

bool rain(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int count = count_of(p, 500, 5000);
  const float len = fx::get(p, "length", 45), a = rad(fx::get(p, "angle", 12)), speed = fx::get(p, "speed", 1400), width = fx::get(p, "width", 1.2f);
  const mu::Vec4b col = fx::get_color(p, "color", mu::Vec4b(200, 220, 255, 170));
  return overlay(f, p, [&](cv::Mat& d, float t, Rand r) {
    const float dx = -std::sin(a), dy = std::cos(a), span = d.rows + len * 2, spanx = d.cols + len * 2;
    for(int k = 0; k < count; k++) {
      const float depth = r.range(k, 2, 0.4f, 1.0f), m = speed * depth * t + r(k, 1) * span;
      const float y = wrap(m * dy, span) - len, x = wrap(r(k, 0) * spanx + m * dx, spanx) - len;
      fx::capsule(d, x, y, x - dx * len * depth, y - dy * len * depth, width * depth, col, depth);
    }
  });
}

bool dust(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int count  = count_of(p, 150, 5000);
  const float size = fx::get(p, "size", 4), drift = fx::get(p, "drift", 30), tw = fx::clamp01(fx::get(p, "twinkle", 60) / 100);
  const mu::Vec4b col = fx::get_color(p, "color", mu::Vec4b(255, 240, 210, 220));
  return overlay(f, p, [&](cv::Mat& d, float t, Rand r) {
    for(int k = 0; k < count; k++) {
      const float x     = wrap(r(k, 0) * d.cols + drift * (r.signed1(k, 2) * t + std::sin(t * 0.7f + k)), (float)d.cols);
      const float y     = wrap(r(k, 1) * d.rows + drift * (r.signed1(k, 3) * t * 0.5f + std::cos(t * 0.6f + k * 1.3f)), (float)d.rows);
      const float blink = 1 - tw * (0.5f + 0.5f * std::sin(t * r.range(k, 4, 1, 5) + k));
      const float rr    = size * r.range(k, 5, 0.3f, 1.0f);
      fx::disc(d, x, y, rr, col, blink, rr * 1.5f);
    }
  });
}

bool bubbles(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int count  = count_of(p, 40, 1000);
  const float size = std::max(1.0f, fx::get(p, "size", 28)), speed = fx::get(p, "speed", 110), wob = fx::get(p, "wobble", 18);
  const mu::Vec4b col = fx::get_color(p, "color", mu::Vec4b(220, 245, 255, 255));
  return overlay(f, p, [&](cv::Mat& d, float t, Rand r) {
    for(int k = 0; k < count; k++) {
      const float R = size * r.range(k, 2, 0.35f, 1.0f), span = d.rows + R * 4;
      const float x = r(k, 0) * d.cols + std::sin(t * 2 + r(k, 3) * 6.28f) * wob;
      const float y = span - wrap(r(k, 1) * span + speed * r.range(k, 4, 0.7f, 1.3f) * t, span) - R * 2;
      // 膜は縁ほど濃く、左上に光沢
      for(int py = std::max(0, (int)(y - R - 1)); py < std::min(d.rows, (int)(y + R + 2)); py++)
        for(int px = std::max(0, (int)(x - R - 1)); px < std::min(d.cols, (int)(x + R + 2)); px++) {
          const float u = (px + 0.5f - x) / R, v = (py + 0.5f - y) / R, q = std::hypot(u, v);
          const float cover = fx::clamp01((1 - q) * R + 0.5f);
          if(cover <= 0) continue;
          fx::over(d.at<cv::Vec4b>(py, px), col, cover * (0.08f + 0.75f * std::pow(std::min(q, 1.0f), 5.0f)));
          const float spec = fx::clamp01(1 - std::hypot(u + 0.4f, v + 0.4f) * 3.5f);
          if(spec > 0) fx::over(d.at<cv::Vec4b>(py, px), mu::Vec4b(255, 255, 255, 255), spec * cover);
        }
    }
  });
}

bool sparkles(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int count  = count_of(p, 45, 2000);
  const float size = fx::get(p, "size", 28), rate = fx::get(p, "rate", 1.5f);
  const mu::Vec4b col  = fx::get_color(p, "color", mu::Vec4b(255, 245, 180, 255));
  const bool on_opaque = fx::get_check(p, "on_shape", false);
  const cv::Mat src    = source(f);
  return overlay(f, p, [&](cv::Mat& d, float t, Rand r) {
    for(int k = 0; k < count; k++) {
      const float u = r(k, 0) + t * rate * r.range(k, 1, 0.6f, 1.4f);
      const int gen = (int)std::floor(u); // 消えるたびに場所を変える
      const float x = fx::hash01(k, gen, r.seed + 3) * d.cols, y = fx::hash01(k, gen, r.seed + 4) * d.rows;
      if(on_opaque && src.at<cv::Vec4b>(std::min((int)y, src.rows - 1), std::min((int)x, src.cols - 1))[3] < 128) continue;
      const float k_ = std::sin((u - gen) * PI), R = size * r.range(k, 2, 0.4f, 1.0f) * k_;
      fx::capsule(d, x - R, y, x + R, y, R * 0.05f, col, k_, 1.5f);
      fx::capsule(d, x, y - R, x, y + R, R * 0.05f, col, k_, 1.5f);
      fx::disc(d, x, y, R * 0.18f, col, k_, R * 0.4f);
    }
  });
}

bool star_burst(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float speed = fx::get(p, "speed", 0.5f), streak = fx::get(p, "streak", 12) / 100, size = fx::get(p, "size", 3);
  const int count     = std::clamp((int)fx::get(p, "density", 500), 0, 5000);
  const mu::Vec4b col = fx::get_color(p, "color", mu::Vec4b(230, 240, 255, 255));
  return overlay(f, p, [&](cv::Mat& d, float t, Rand r) {
    const float cx = d.cols / 2.0f, cy = d.rows / 2.0f;
    for(int k = 0; k < count; k++) {
      float z = r(k, 2) - t * speed;
      z -= std::floor(z);
      z             = z * 0.95f + 0.05f; // 奥行き(小さいほど手前)
      const float x = r.signed1(k, 0) * cx * 0.5f, y = r.signed1(k, 1) * cy * 0.5f;
      const float zt = z + streak * (speed >= 0 ? 1 : -1);
      const float z0 = std::max(0.05f, zt);
      fx::capsule(d, cx + x / z, cy + y / z, cx + x / z0, cy + y / z0, size * (1 - z) * 0.8f + 0.3f, col, fx::clamp01((1 - z) * 1.6f));
    }
  });
}

bool confetti(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int count  = count_of(p, 220, 3000);
  const float size = fx::get(p, "size", 16), grav = fx::get(p, "gravity", 130), flutter = fx::get(p, "flutter", 40);
  const int colors = std::clamp((int)fx::get(p, "colors", 6), 1, 24);
  return overlay(f, p, [&](cv::Mat& d, float t, Rand r) {
    for(int k = 0; k < count; k++) {
      const float span = d.rows + size * 4, v = grav * r.range(k, 2, 0.6f, 1.4f);
      const float x    = r(k, 0) * d.cols + std::sin(t * r.range(k, 3, 1, 3) + k) * flutter;
      const float y    = wrap(r(k, 1) * span + v * t, span) - size * 2;
      const float ang  = r(k, 4) * 6.28f + t * r.signed1(k, 5) * 4;
      const float flip = std::cos(t * r.range(k, 6, 3, 9) + k); // 裏返ると細く暗くなる
      mu::Vec4b col    = fx::hsv((float)(k % colors) / colors, 0.75f, flip >= 0 ? 1.0f : 0.65f);
      const float c = std::cos(ang), s = std::sin(ang), hw = size / 2, hh = size * 0.3f * std::max(0.12f, std::abs(flip));
      cv::Point pts[4];
      for(int i = 0; i < 4; i++) {
        const float u = (i == 1 || i == 2) ? hw : -hw, w = i >= 2 ? hh : -hh;
        pts[i] = cv::Point((int)std::lround((x + u * c - w * s) * 16), (int)std::lround((y + u * s + w * c) * 16));
      }
      cv::fillConvexPoly(d, pts, 4, cv::Scalar(col[0], col[1], col[2], 255), cv::LINE_8, 4);
    }
  });
}

bool drizzle(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float rate = std::clamp(fx::get(p, "rate", 14), 0.0f, 300.0f), radius = fx::get(p, "radius", 70), life = std::clamp(fx::get(p, "life", 1.2f), 0.05f, 10.0f), width = fx::get(p, "width", 2);
  const mu::Vec4b col = fx::get_color(p, "color", mu::Vec4b(230, 245, 255, 230));
  return overlay(f, p, [&](cv::Mat& d, float t0, Rand r) {
    const float t = t0 + life;
    if(rate <= 0) return;
    const int last = (int)std::floor(t * rate), first = std::max({0, (int)std::ceil((t - life) * rate), last - 1000});
    for(int k = first; k <= last; k++) {
      const float u = fx::clamp01((t - k / rate) / life);
      const cv::Point c((int)(r(k, 0) * d.cols * 16), (int)(r(k, 1) * d.rows * 16));
      const float R = radius * std::sqrt(u) * r.range(k, 2, 0.5f, 1.0f);
      // 外側と内側の2重の輪(遠近で横長にする)
      for(int ring = 0; ring < 2; ring++) {
        const float rr = R * (ring ? 0.55f : 1.0f);
        const float a  = (1 - u) * col[3] / 255.0f * (ring ? 0.6f : 1.0f);
        const int x = c.x / 16, y = c.y / 16, m = (int)rr + 4;
        const cv::Rect box = cv::Rect(x - m, y - m, m * 2 + 1, m * 2 + 1) & cv::Rect(0, 0, d.cols, d.rows);
        if(box.area() <= 0 || rr < 1) continue;
        cv::Mat mask(box.size(), CV_8U, cv::Scalar(0));
        cv::ellipse(mask, cv::Point(c.x - box.x * 16, c.y - box.y * 16), cv::Size((int)(rr * 16), (int)(rr * 0.45f * 16)), 0, 0, 360, cv::Scalar(255), std::max(1, (int)std::lround(width)), cv::LINE_AA, 4);
        for(int j = 0; j < box.height; j++)
          for(int i = 0; i < box.width; i++)
            if(const uint8_t v = mask.at<uint8_t>(j, i)) fx::over(d.at<cv::Vec4b>(box.y + j, box.x + i), col, a * v / col[3]);
      }
    }
  });
}

} // namespace

void add_ambient(mu::ABIContext* abi, uint64_t g) {
  const auto seed = fx::num("seed", "シード", 1, 0, 9999);
  const auto keep = fx::check("keep", "元の画像を残す", true);
  auto count      = [](float d) { return fx::num("count", "個数", d, 0, 3000); };
  fx::add(abi, g++, "雪", "降る雪を重ねる", {count(400), fx::num("size", "大きさ", 6, 0.5f, 100, 0.2f), fx::num("speed", "落下速度", 90, -2000, 2000), fx::num("wind", "風", 25, -2000, 2000), fx::color("color", "色", 255, 255, 255), seed, keep}, &snow);
  fx::add(abi, g++, "雨", "雨筋を重ねる", {count(500), fx::num("length", "長さ", 45, 1, 500), fx::num("width", "太さ", 1.2f, 0.3f, 20, 0.1f), fx::num("angle", "角度", 12, -80, 80), fx::num("speed", "速度", 1400, 0, 6000), fx::color("color", "色", 200, 220, 255, 170), seed, keep}, &rain);
  fx::add(abi, g++, "ほこり・浮遊粒子", "漂う微粒子を重ねる", {count(150), fx::num("size", "大きさ", 4, 0.5f, 100, 0.2f), fx::num("drift", "漂う速さ", 30, 0, 1000), fx::num("twinkle", "瞬き", 60, 0, 100), fx::color("color", "色", 255, 240, 210, 220), seed, keep}, &dust);
  fx::add(abi, g++, "泡", "立ちのぼる泡を描く", {count(40), fx::num("size", "大きさ", 28, 1, 300), fx::num("speed", "速度", 110, -2000, 2000), fx::num("wobble", "横揺れ", 18, 0, 300), fx::color("color", "色", 220, 245, 255), seed, keep}, &bubbles);
  fx::add(abi, g++, "キラキラ", "瞬く十字の輝きを散らす", {count(45), fx::num("size", "大きさ", 28, 1, 300), fx::num("rate", "瞬きの速さ", 1.5f, 0, 20, 0.05f), fx::color("color", "色", 255, 245, 180), fx::check("on_shape", "絵のある所だけ", false), seed, keep}, &sparkles);
  fx::add(abi, g++, "星の飛来", "星の中を突き進むように点が流れる", {fx::num("speed", "速度", 0.5f, -5, 5, 0.01f), fx::num("density", "密度", 500, 0, 5000), fx::num("streak", "尾の長さ", 12, 0, 100), fx::num("size", "大きさ", 3, 0.5f, 30, 0.1f), fx::color("color", "色", 230, 240, 255), seed, keep},
          &star_burst);
  fx::add(abi, g++, "紙吹雪", "色紙が舞い落ちる", {count(220), fx::num("size", "大きさ", 16, 1, 200), fx::num("colors", "色数", 6, 1, 24, 0.1f), fx::num("gravity", "落下速度", 130, -2000, 2000), fx::num("flutter", "ひらひら", 40, 0, 500), seed, keep}, &confetti);
  fx::add(abi, g++, "雨粒の波紋", "落ちた雨粒の輪が次々に広がる",
          {fx::num("rate", "雨粒の数(個/秒)", 14, 0, 300), fx::num("radius", "輪の半径", 70, 1, 1000), fx::num("life", "寿命(秒)", 1.2f, 0.05f, 10, 0.05f), fx::num("width", "線の太さ", 2, 1, 30, 0.2f), fx::color("color", "色", 230, 245, 255, 230), seed, keep}, &drizzle);
}

} // namespace particle
