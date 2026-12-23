// 光の表現: ライティング、スポット、閃光、光条、クロスフィルター、フレア、ハレーション、グロー、光沢、光漏れ
#include "common.hpp"

namespace st {
namespace {

constexpr int kDown = 4; // 光は縮小して計算する

// しきい値より明るい部分(0..1のRGB, CV_32FC3)。縮小版を返す
Mat bright(const Mat& img, float threshold, int down) {
  const Mat s = shrink(img, down);
  Mat r(s.size(), CV_32FC3);
  const float inv = 1.0f / std::max(0.05f, 1 - threshold);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < s.rows; y++)
    for(int x = 0; x < s.cols; x++) {
      const Px& c            = s.ptr<Px>(y)[x];
      const float m          = std::max(c[0], std::max(c[1], c[2])) / 255.0f;
      const float l          = (lumaf(c) + m) / 2;
      const float k          = clamp01((l - threshold) * inv) * c[3] / 255.0f / 255.0f;
      r.ptr<cv::Vec3f>(y)[x] = {c[0] * k, c[1] * k, c[2] * k};
    }
  return r;
}
inline Mat warp_const(const Mat& m, const cv::Matx23f& t) {
  Mat r;
  cv::warpAffine(m, r, t, m.size(), cv::INTER_LINEAR | cv::WARP_INVERSE_MAP, cv::BORDER_CONSTANT);
  return r;
}
// 中心(cx,cy)から外向きに、length(中心までの距離に対する割合)だけ伸ばす
Mat radial_streak(const Mat& src, float cx, float cy, float length, float decay) {
  constexpr int passes = 3, taps = 6;
  Mat cur    = src;
  float span = length;
  for(int pass = 0; pass < passes; pass++) {
    Mat acc     = cur.clone();
    float total = 1, w = 1;
    for(int i = 1; i < taps; i++) {
      const float s = 1 - span * i / taps; // 中心寄りの画素を参照する
      w *= std::pow(decay, 1.0f / (taps - 1));
      Mat m = warp_const(cur, cv::Matx23f(s, 0, cx * (1 - s), 0, s, cy * (1 - s)));
      cv::scaleAdd(m, w, acc, acc);
      total += w;
    }
    cur = acc / total;
    span /= taps;
  }
  return cur;
}
void tint_gain(Mat& l, const cv::Vec3f& color255, float gain) { cv::multiply(l, cv::Scalar(color255[0] / 255 * gain, color255[1] / 255 * gain, color255[2] / 255 * gain), l); }

bool directional_light(void*, FilterInData* f, const Prop& p) {
  const auto d          = dir(num(p, "angle", -45, -360, 360));
  const float intensity = num(p, "intensity", 80, 0, 300) / 100;
  const float spread    = num(p, "spread", 60, 1, 200) / 100;
  const float ambient   = num(p, "ambient", 40, 0, 200) / 100;
  const auto color      = col(p, "color", 255, 190, 110);
  Mat img               = input(f);
  const float cx = img.cols / 2.0f, cy = img.rows / 2.0f, half = std::max(1.0f, std::abs(cx * d.x) + std::abs(cy * d.y));
  each(img, [&](Px& c, int x, int y) {
    const float t = ((x - cx) * d.x + (y - cy) * d.y) / half; // 光源側が+1
    const float k = std::pow(clamp01((t - 1 + spread * 2) / (spread * 2)), 1.6f) * intensity;
    for(int i = 0; i < 3; i++) {
      const float base = c[i] * (ambient + (1 - ambient) * std::min(1.0f, k));
      c[i]             = u8(base + (255 - std::min(255.0f, base)) * color[i] / 255 * k * 0.6f);
    }
  });
  return true;
}

bool spotlight(void*, FilterInData* f, const Prop& p) {
  Mat img = input(f);
  const cv::Point2f from(num(p, "from_x", 20, -500, 600) / 100 * img.cols, num(p, "from_y", -10, -500, 600) / 100 * img.rows);
  const cv::Point2f to(num(p, "to_x", 50, -500, 600) / 100 * img.cols, num(p, "to_y", 60, -500, 600) / 100 * img.rows);
  const float cone    = num(p, "cone", 40, 1, 179) * (float)CV_PI / 360;
  const float soft    = num(p, "softness", 35, 0, 100) / 100;
  const float ambient = num(p, "ambient", 15, 0, 100) / 100;
  const float gain    = num(p, "intensity", 120, 0, 400) / 100;
  const auto color    = col(p, "color", 255, 245, 220);
  cv::Point2f axis    = to - from;
  const float len     = std::max(1.0f, std::hypot(axis.x, axis.y));
  axis *= 1 / len;
  const float outer = std::cos(std::min(1.55f, cone * (1 + soft))), inner = std::cos(cone * (1 - soft));
  each(img, [&](Px& c, int x, int y) {
    const float dx = x - from.x, dy = y - from.y, r = std::max(1e-3f, std::hypot(dx, dy));
    float k = clamp01(((dx * axis.x + dy * axis.y) / r - outer) / std::max(1e-4f, inner - outer));
    k       = k * k * (3 - 2 * k);
    k *= 1 / (1 + 0.35f * std::max(0.0f, r / len - 1));
    for(int i = 0; i < 3; i++) c[i] = u8(c[i] * (ambient + k * gain * color[i] / 255));
  });
  return true;
}

bool flash_rays(void*, FilterInData* f, const Prop& p) {
  const float strength = num(p, "strength", 150, 0, 600) / 100;
  const float length   = num(p, "length", 50, 0, 95) / 100;
  const float thres    = num(p, "threshold", 60, 0, 100) / 100;
  Mat img              = input(f);
  const float cxr = num(p, "center_x", 50, -500, 600) / 100, cyr = num(p, "center_y", 45, -500, 600) / 100;
  img         = pad_for_glow(f, img, (int)(std::max(img.cols, img.rows) * length * 0.3f));
  const Mat b = bright(img, thres, kDown);
  Mat l       = radial_streak(b, cxr * b.cols, cyr * b.rows, length, 0.6f);
  l *= strength * 1.6;
  add_light(img, l);
  output(f, img);
  return true;
}

bool god_rays(void*, FilterInData* f, const Prop& p) {
  const int source   = fx::get_choice(p, "source", 0);
  const float decay  = num(p, "decay", 70, 1, 100) / 100;
  const float length = num(p, "density", 60, 0, 95) / 100;
  const float weight = num(p, "weight", 180, 0, 800) / 100;
  const float thres  = num(p, "threshold", 55, 0, 100) / 100;
  const float cxr = num(p, "center_x", 50, -500, 600) / 100, cyr = num(p, "center_y", 20, -500, 600) / 100;
  const auto color = col(p, "color", 255, 220, 150);
  Mat img          = pad_for_glow(f, input(f), (int)(std::max(f->img->width, f->img->height) * length * 0.3f));
  Mat src;
  if(source == 1) {
    Mat a = shrink(alpha_of(img), kDown), af;
    a.convertTo(af, CV_32F, 1.0 / 255);
    cv::merge(std::vector<Mat>{af, af, af}, src);
  } else {
    src = bright(img, thres, kDown);
    Mat g;
    cv::transform(src, g, cv::Matx13f(0.33f, 0.34f, 0.33f));
    cv::merge(std::vector<Mat>{g, g, g}, src);
  }
  // 光条の筋が出るように中心からの角度で強弱を付ける
  const float cx = cxr * src.cols, cy = cyr * src.rows;
  for(int y = 0; y < src.rows; y++)
    for(int x = 0; x < src.cols; x++) {
      const float ang = std::atan2(y - cy, x - cx);
      src.at<cv::Vec3f>(y, x) *= 0.4f + 1.2f * noise(ang * 14, 0, 3);
    }
  Mat l = radial_streak(src, cx, cy, length, decay);
  tint_gain(l, color, weight);
  add_light(img, l);
  output(f, img);
  return true;
}

bool glint(void*, FilterInData* f, const Prop& p) {
  const float thres  = num(p, "threshold", 70, 0, 100) / 100;
  const int points   = inum(p, "points", 4, 1, 16);
  const float length = num(p, "length", 80, 2, 600);
  const float angle  = num(p, "angle", 20, -360, 360);
  const float gain   = num(p, "intensity", 120, 0, 600) / 100;
  Mat img            = pad_for_glow(f, input(f), (int)length);
  const Mat b        = bright(img, thres, kDown);
  // 明部の面積が大きいと光条が潰れるので、角や縁を中心に残す
  Mat soft;
  cv::GaussianBlur(b, soft, {0, 0}, 3);
  Mat peak = cv::max(b - soft * 0.92, 0);
  Mat sum  = Mat::zeros(b.size(), CV_32FC3);
  for(int i = 0; i < points; i++) {
    const auto d = dir(angle + 360.0f * i / points);
    Mat cur      = peak.clone();
    // 移動量を倍々にして指数減衰の筋を作る
    for(float step = 1; step < length / kDown; step *= 2) {
      const float decay = std::pow(0.08f, step * kDown / length);
      const Mat m       = warp_const(cur, cv::Matx23f(1, 0, -d.x * step, 0, 1, -d.y * step));
      cv::scaleAdd(m, decay, cur, cur);
    }
    sum += cur;
  }
  sum *= gain * 24 / length;
  add_light(img, sum);
  output(f, img);
  return true;
}

bool anamorphic(void*, FilterInData* f, const Prop& p) {
  const float thres  = num(p, "threshold", 65, 0, 100) / 100;
  const float length = num(p, "length", 260, 4, 2000);
  const float gain   = num(p, "intensity", 150, 0, 800) / 100;
  const auto tint    = col(p, "tint", 90, 150, 255);
  Mat img            = pad_for_glow(f, input(f), (int)std::min(length, 600.0f));
  const Mat b        = bright(img, thres, kDown);
  Mat wide, thin;
  cv::GaussianBlur(b, wide, {0, 1}, length / kDown / 2, 0.8, cv::BORDER_CONSTANT);
  cv::GaussianBlur(b, thin, {0, 1}, length / kDown / 8, 0.8, cv::BORDER_CONSTANT);
  Mat l = wide * 3 + thin * 1.5;
  tint_gain(l, tint, gain);
  add_light(img, l);
  output(f, img);
  return true;
}

bool halation(void*, FilterInData* f, const Prop& p) {
  const float thres  = num(p, "threshold", 65, 0, 100) / 100;
  const float radius = num(p, "radius", 18, 1, 300);
  const float gain   = num(p, "intensity", 160, 0, 800) / 100;
  const auto color   = col(p, "color", 255, 80, 30);
  Mat img            = pad_for_glow(f, input(f), (int)(radius * 2));
  const Mat b        = bright(img, thres, 2);
  Mat g;
  cv::transform(b, g, cv::Matx13f(0.33f, 0.34f, 0.33f));
  Mat spread = blur(g, radius / 2), edge = cv::max(spread - g * 0.8, 0), l;
  cv::merge(std::vector<Mat>{edge, edge, edge}, l);
  tint_gain(l, color, gain);
  add_light(img, l);
  output(f, img);
  return true;
}

bool physical_glow(void*, FilterInData* f, const Prop& p) {
  const float strength = num(p, "strength", 120, 0, 800) / 100;
  const float radius   = num(p, "radius", 120, 4, 1000);
  const float falloff  = num(p, "falloff", 100, 0, 300) / 100;
  const float thres    = num(p, "threshold", 50, 0, 100) / 100;
  const float aspect   = num(p, "aspect", 0, -90, 90) / 100;
  Mat img              = pad_for_glow(f, input(f), (int)std::min(radius, 300.0f));
  const Mat b          = bright(img, thres, kDown);
  // 半径の違うぼかしを距離のべき乗の重みで足し合わせて逆二乗に近い減衰にする
  Mat sum     = Mat::zeros(b.size(), CV_32FC3);
  float total = 0;
  for(int i = 0; i < 5; i++) {
    const float sigma = std::max(0.5f, radius / kDown / 32 * (1 << i));
    const float w     = std::pow(1.0f / (1 << i), falloff * 0.6f);
    Mat t;
    cv::GaussianBlur(b, t, {0, 0}, sigma * (1 - aspect), sigma * (1 + aspect), cv::BORDER_CONSTANT);
    cv::scaleAdd(t, w, sum, sum);
    total += w;
  }
  sum *= strength * 2.5 / total;
  // 明部が白く飽和しすぎないように指数で圧縮する
  cv::exp(-sum, sum);
  sum = cv::Scalar(1, 1, 1) - sum;
  add_light(img, sum);
  output(f, img);
  return true;
}

bool light_sweep(void*, FilterInData* f, const Prop& p) {
  const float pos       = num(p, "position", 45, -1000, 1000) + num(p, "speed", 30, -1000, 1000) * fx::time_sec(f);
  const auto d          = dir(num(p, "angle", 25, -360, 360));
  const float width     = num(p, "width", 120, 2, 2000);
  const float intensity = num(p, "intensity", 80, 0, 300) / 100;
  const auto color      = col(p, "color", 255, 255, 255);
  const bool loop       = fx::get_check(p, "loop", true);
  Mat img               = input(f);
  const float half      = std::abs(img.cols / 2.0f * d.x) + std::abs(img.rows / 2.0f * d.y) + width;
  float t               = pos / 100;
  if(loop) t -= std::floor(t);
  const float center = -half + 2 * half * t;
  each(img, [&](Px& c, int x, int y) {
    const float v = std::abs((x - img.cols / 2.0f) * d.x + (y - img.rows / 2.0f) * d.y - center) / (width / 2);
    if(v >= 1) return;
    const float k = ((1 - v * v) * (1 - v * v) * 0.7f + (v < 0.18f ? 0.3f : 0)) * intensity;
    for(int i = 0; i < 3; i++) c[i] = u8(c[i] + (255 - c[i] * 0.5f) * color[i] / 255 * k);
  });
  return true;
}

bool light_leak(void*, FilterInData* f, const Prop& p) {
  const auto color     = col(p, "color", 255, 120, 40);
  const float position = num(p, "position", 0, -1000, 1000) / 100;
  const float speed    = num(p, "speed", 100, -1000, 1000) / 100;
  const float gain     = num(p, "intensity", 100, 0, 400) / 100;
  const int seed       = inum(p, "seed", 1, 0, 100000);
  Mat img              = input(f);
  const float t        = fx::time_sec(f) * speed + position * 4;
  Mat l(std::max(1, img.rows / 8), std::max(1, img.cols / 8), CV_32FC3, cv::Scalar(0, 0, 0));
  const cv::Vec3f base = color * (1.0f / 255);
  for(int y = 0; y < l.rows; y++)
    for(int x = 0; x < l.cols; x++) {
      const float u = (x + 0.5f) / l.cols, v = (y + 0.5f) / l.rows;
      cv::Vec3f sum(0, 0, 0);
      for(int i = 0; i < 3; i++) {
        // 左右の端の近くを漂う光の塊
        const float bx       = (i & 1 ? 1.0f : 0.0f) + (noise(t * 0.35f, (float)i * 7.3f, seed) - 0.5f) * 0.7f;
        const float by       = noise(t * 0.25f, (float)i * 3.1f, seed + 5) * 1.4f - 0.2f;
        const float wob      = 0.6f + 0.8f * noise(u * 3 + t * 0.4f, v * 3, seed + i);
        const float r2       = ((u - bx) * (u - bx) * 3.0f + (v - by) * (v - by)) / (0.22f * wob);
        const float k        = std::exp(-r2) * (0.6f + 0.6f * noise(t * 0.9f, (float)i, seed + 9)) * gain;
        const cv::Vec3f tone = i == 1 ? cv::Vec3f(base[0], base[1] * 0.45f, base[2] * 1.6f) : i == 2 ? cv::Vec3f(base[0], std::min(1.0f, base[1] * 1.6f), base[2]) : base;
        sum += tone * k;
      }
      l.at<cv::Vec3f>(y, x) = sum;
    }
  add_light(img, l);
  return true;
}

} // namespace

void register_light(mu::ABIContext* abi) {
  uint64_t id = 0x25400;
  fx::add(abi, id++, "ライティング", "光の当たる方向と色を付ける", {fx::num("angle", "光源の方向", -45, -360, 360), fx::num("intensity", "強さ", 80, 0, 300), fx::num("spread", "広がり", 60, 1, 200), fx::num("ambient", "環境光", 40, 0, 200), fx::color("color", "光の色", 255, 190, 110)},
          &directional_light);
  fx::add(abi, id++, "スポットライト", "円錐の光で一部を照らし周囲を落とす",
          {fx::num("from_x", "光源X(%)", 20, -500, 600), fx::num("from_y", "光源Y(%)", -10, -500, 600), fx::num("to_x", "照射先X(%)", 50, -500, 600), fx::num("to_y", "照射先Y(%)", 60, -500, 600), fx::num("cone", "円錐の角度", 40, 1, 179), fx::num("softness", "縁の柔らかさ", 35, 0, 100),
           fx::num("ambient", "周囲の明るさ", 15, 0, 100), fx::num("intensity", "光の強さ", 120, 0, 400), fx::color("color", "光の色", 255, 245, 220)},
          &spotlight);
  fx::add(abi, id++, "閃光", "中心から明部の光が放射状に伸びる", {fx::num("strength", "強さ", 150, 0, 600), fx::num("length", "長さ", 50, 0, 95), fx::num("threshold", "しきい値", 60, 0, 100), fx::num("center_x", "中心X(%)", 50, -500, 600), fx::num("center_y", "中心Y(%)", 45, -500, 600)},
          &flash_rays);
  fx::add(abi, id++, "光の筋(ゴッドレイ)", "明部や形から光条を伸ばす",
          {fx::choice("source", "光のもと", 0, "明部|形(アルファ)"), fx::num("density", "長さ", 60, 0, 95), fx::num("decay", "残り方", 70, 1, 100), fx::num("weight", "強さ", 180, 0, 800), fx::num("threshold", "しきい値", 55, 0, 100), fx::num("center_x", "中心X(%)", 50, -500, 600),
           fx::num("center_y", "中心Y(%)", 20, -500, 600), fx::color("color", "光の色", 255, 220, 150)},
          &god_rays);
  fx::add(abi, id++, "クロスフィルター", "明部に十字や星形の光条", {fx::num("threshold", "しきい値", 70, 0, 100), fx::num("points", "光条の数", 4, 1, 16, 0.1f), fx::num("length", "長さ", 80, 2, 600), fx::num("angle", "角度", 20, -360, 360), fx::num("intensity", "強さ", 120, 0, 600)}, &glint);
  fx::add(abi, id++, "アナモルフィックフレア", "明部から横長の光の筋", {fx::num("threshold", "しきい値", 65, 0, 100), fx::num("length", "長さ", 260, 4, 2000), fx::num("intensity", "強さ", 150, 0, 800), fx::color("tint", "色", 90, 150, 255)}, &anamorphic);
  fx::add(abi, id++, "ハレーション", "明部の縁に赤橙の滲み", {fx::num("threshold", "しきい値", 65, 0, 100), fx::num("radius", "広がり", 18, 1, 300, 0.3f), fx::num("intensity", "強さ", 160, 0, 800), fx::color("color", "色", 255, 80, 30)}, &halation);
  fx::add(abi, id++, "物理減衰グロー", "逆二乗で減衰する広い発光", {fx::num("strength", "強さ", 120, 0, 800), fx::num("radius", "半径", 120, 4, 1000), fx::num("falloff", "減衰", 100, 0, 300), fx::num("threshold", "しきい値", 50, 0, 100), fx::num("aspect", "縦横比", 0, -90, 90)}, &physical_glow);
  fx::add(abi, id++, "光沢スイープ", "帯状の反射光が横切る",
          {fx::num("position", "位置(%)", 45, -1000, 1000), fx::num("speed", "速度(%/秒)", 30, -1000, 1000), fx::num("angle", "角度", 25, -360, 360), fx::num("width", "幅", 120, 2, 2000), fx::num("intensity", "強さ", 80, 0, 300), fx::color("color", "色", 255, 255, 255),
           fx::check("loop", "繰り返し", true)},
          &light_sweep);
  fx::add(abi, id++, "ライトリーク", "フィルムの光漏れを重ねる", {fx::color("color", "色", 255, 120, 40), fx::num("intensity", "強さ", 100, 0, 400), fx::num("position", "位置", 0, -1000, 1000), fx::num("speed", "速度", 100, -1000, 1000), fx::num("seed", "乱数の種", 1, 0, 100000)}, &light_leak);
}

} // namespace st
