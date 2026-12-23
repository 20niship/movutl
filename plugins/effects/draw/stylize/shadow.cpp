// 影と立体化: ベベル、凸エッジ、押し出し、各種シャドウ、ニューモーフィズム
#include "common.hpp"

namespace st {
namespace {

inline float a8(const Mat& m, int x, int y) { return (x < 0 || y < 0 || x >= m.cols || y >= m.rows) ? 0.0f : m.ptr<uint8_t>(y)[x] / 255.0f; }
// 外側を0とする平行移動
inline Mat shift(const Mat& a, float dx, float dy) {
  Mat r;
  cv::warpAffine(a, r, cv::Matx23f(1, 0, dx, 0, 1, dy), a.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
  return r;
}
// 影(0..255のマスク)を画像の背後に敷く
inline void put_under(Mat& img, const Mat& mask, const cv::Vec3f& color, float opacity) {
  each(img, [&](Px& c, int x, int y) { under(c, color, mask.ptr<uint8_t>(y)[x] / 255.0f * opacity); });
}
inline int padding(float dist, float soft) { return (int)std::ceil(std::min(std::abs(dist) + soft * 2 + 2, 1024.0f)); }

bool drop_shadow(void*, FilterInData* f, const Prop& p) {
  const float dist = num(p, "distance", 18, 0, 800);
  const auto d     = dir(num(p, "angle", 45, -360, 360));
  const float soft = num(p, "softness", 8, 0, 200);
  const float op   = num(p, "opacity", 65, 0, 100) / 100;
  const auto color = col(p, "color", 0, 0, 0);
  const bool only  = fx::get_check(p, "shadow_only", false);
  Mat img          = pad(input(f), padding(dist * d.x, soft), padding(dist * d.y, soft));
  const Mat mask   = blur(shift(alpha_of(img), dist * d.x, dist * d.y), soft);
  if(only) img.setTo(cv::Scalar(0, 0, 0, 0));
  put_under(img, mask, color, op);
  output(f, img);
  return true;
}

bool long_shadow(void*, FilterInData* f, const Prop& p) {
  const float length = num(p, "length", 160, 0, 1000);
  const auto d       = dir(num(p, "angle", 45, -360, 360));
  const float fade   = num(p, "fade", 70, 0, 100) / 100;
  const float op     = num(p, "opacity", 80, 0, 100) / 100;
  const auto color   = col(p, "color", 40, 20, 60);
  Mat img            = pad(input(f), padding(length * d.x, 0), padding(length * d.y, 0));
  Mat m              = alpha_of(img);
  // 移動量を倍々にしながら最大値を重ねる(距離に比例して薄くする)
  for(float covered = 0; covered < length;) {
    const float step = std::min(covered + 1, length - covered);
    Mat s            = shift(m, d.x * step, d.y * step);
    cv::subtract(s, cv::Scalar(255.0 * fade * step / std::max(length, 1.0f)), s);
    cv::max(m, s, m);
    covered += step;
  }
  put_under(img, m, color, op);
  output(f, img);
  return true;
}

bool inner_shadow(void*, FilterInData* f, const Prop& p) {
  const float x = num(p, "x", 14, -800, 800), y = num(p, "y", 14, -800, 800);
  const float soft = num(p, "blur", 10, 0, 200);
  const float op   = num(p, "opacity", 75, 0, 100) / 100;
  const auto color = col(p, "color", 0, 0, 0);
  Mat img          = input(f);
  const int px = padding(x, soft), py = padding(y, soft);
  const Mat big = pad(img, px, py);
  Mat inv       = 255 - alpha_of(big);
  Mat r;
  cv::warpAffine(inv, r, cv::Matx23f(1, 0, x, 0, 1, y), inv.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(255));
  const Mat mask = blur(r, soft)(cv::Rect(px, py, img.cols, img.rows));
  each(img, [&](Px& c, int ix, int iy) { mix_rgb(c, color, mask.ptr<uint8_t>(iy)[ix] / 255.0f * op); });
  return true;
}

bool radial_shadow(void*, FilterInData* f, const Prop& p) {
  const float lx = num(p, "light_x", 30, -500, 600) / 100, ly = num(p, "light_y", 15, -500, 600) / 100;
  const float proj = num(p, "projection", 20, 0, 200) / 100;
  const float soft = num(p, "softness", 6, 0, 200);
  const float op   = num(p, "opacity", 60, 0, 100) / 100;
  const auto color = col(p, "color", 0, 0, 0);
  const Mat in     = input(f);
  const float cx = lx * in.cols, cy = ly * in.rows;
  // 投影で広がる分の余白
  const float mx = proj * std::max(std::abs(cx), std::abs(in.cols - cx)), my = proj * std::max(std::abs(cy), std::abs(in.rows - cy));
  const int px = padding(mx, soft), py = padding(my, soft);
  Mat img       = pad(in, px, py);
  const float s = 1 + proj;
  Mat m;
  cv::warpAffine(alpha_of(img), m, cv::Matx23f(s, 0, (cx + px) * (1 - s), 0, s, (cy + py) * (1 - s)), img.size(), cv::INTER_LINEAR);
  put_under(img, blur(m, soft), color, op);
  output(f, img);
  return true;
}

bool ground_shadow(void*, FilterInData* f, const Prop& p) {
  const float angle  = num(p, "angle", 45, -80, 80);
  const float squash = num(p, "squash", 40, -200, 200) / 100;
  const float soft   = num(p, "blur", 6, 0, 200);
  const float op     = num(p, "opacity", 55, 0, 100) / 100;
  const auto color   = col(p, "color", 0, 0, 0);
  const Mat in       = input(f);
  const cv::Rect box = cv::boundingRect(alpha_of(in));
  if(box.empty()) return true;
  const float height = (float)box.height, skew = std::tan(angle * (float)CV_PI / 180);
  const int px     = padding(std::abs(skew * squash) * height, soft);
  const int py     = padding(std::max(0.0f, -squash - 0.0f) * height, soft);
  Mat img          = pad(in, px, py);
  const float base = (float)(box.y + box.height + py);
  // x' = x + skew*(base-y)*squash,  y' = base - (base-y)*squash
  Mat m;
  if(std::abs(squash) < 0.01f)
    m = Mat::zeros(img.size(), CV_8U);
  else
    cv::warpAffine(alpha_of(img), m, cv::Matx23f(1, -skew * squash, skew * squash * base, 0, squash, base * (1 - squash)), img.size(), cv::INTER_LINEAR);
  put_under(img, blur(m, soft), color, op);
  output(f, img);
  return true;
}

bool neumorphism(void*, FilterInData* f, const Prop& p) {
  const float dist = num(p, "distance", 14, 0, 400);
  const float soft = num(p, "blur", 12, 0, 200);
  const float op   = num(p, "opacity", 80, 0, 100) / 100;
  const auto light = col(p, "light", 255, 255, 255), dark = col(p, "dark", 40, 50, 80);
  const bool inset = fx::get_check(p, "inset", false);
  const int pd     = inset ? 0 : padding(dist, soft);
  Mat img          = pad(input(f), pd, pd);
  const Mat a      = alpha_of(img);
  if(inset) {
    const int q   = padding(dist, soft);
    const Mat big = pad(img, q, q);
    const Mat inv = 255 - alpha_of(big);
    const cv::Rect roi(q, q, img.cols, img.rows);
    auto moved = [&](float d) {
      Mat r;
      cv::warpAffine(inv, r, cv::Matx23f(1, 0, d, 0, 1, d), inv.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(255));
      return Mat(blur(r, soft)(roi).clone());
    };
    const Mat md = moved(dist * 0.707f), ml = moved(-dist * 0.707f);
    each(img, [&](Px& c, int x, int y) {
      mix_rgb(c, dark, md.ptr<uint8_t>(y)[x] / 255.0f * op);
      mix_rgb(c, light, ml.ptr<uint8_t>(y)[x] / 255.0f * op);
    });
  } else {
    const float d = dist * 0.707f;
    const Mat md = blur(shift(a, d, d), soft), ml = blur(shift(a, -d, -d), soft);
    put_under(img, md, dark, op);
    put_under(img, ml, light, op);
  }
  output(f, img);
  return true;
}

// 縁からの距離で盛り上げた高さマップに光を当てる
void bevel_light(Mat& img, float thickness, float angle, float intensity, const cv::Vec3f& color) {
  const Mat a = alpha_of(img);
  Mat bin     = a > 127, dist, h;
  cv::copyMakeBorder(bin, bin, 1, 1, 1, 1, cv::BORDER_CONSTANT, cv::Scalar(0));
  cv::distanceTransform(bin, dist, cv::DIST_L2, 3);
  h = cv::min(dist(cv::Rect(1, 1, img.cols, img.rows)), thickness);
  cv::GaussianBlur(h, h, {0, 0}, std::max(0.7f, thickness * 0.12f));
  Mat dx, dy;
  cv::Sobel(h, dx, CV_32F, 1, 0, 3, 0.125);
  cv::Sobel(h, dy, CV_32F, 0, 1, 3, 0.125);
  const auto l = dir(angle);
  each(img, [&](Px& c, int x, int y) {
    // 高さの勾配の逆向きが面の外向き法線
    const float v = -(dx.at<float>(y, x) * l.x + dy.at<float>(y, x) * l.y) * 1.3f * intensity;
    if(v > 0)
      mix_rgb(c, color, std::min(1.0f, v));
    else
      mix_rgb(c, {0, 0, 0}, std::min(0.85f, -v * 0.8f));
  });
}

bool bevel_alpha(void*, FilterInData* f, const Prop& p) {
  Mat img = input(f);
  bevel_light(img, num(p, "thickness", 18, 1, 300), num(p, "light_angle", -125, -360, 360), num(p, "intensity", 80, 0, 300) / 100, col(p, "color", 255, 255, 255));
  return true;
}

bool convex_edge(void*, FilterInData* f, const Prop& p) {
  const int width    = inum(p, "width", 12, 1, 100);
  const float height = num(p, "height", 100, 0, 400) / 100;
  const auto d       = dir(num(p, "angle", -45, -360, 360));
  Mat img            = input(f);
  const Mat a        = alpha_of(img);
  Mat g              = gray(img);
  // 不透明度と明度の段差を縁とする
  Mat src;
  cv::multiply(a, g * 0.5 + 128, src, 1.0 / 255);
  // 縁の陰影は半分の解像度で作る
  const int down = width >= 4 ? 2 : 1;
  Mat sf;
  shrink(src, down).convertTo(sf, CV_32F);
  Mat acc     = Mat::zeros(sf.size(), CV_32F);
  const int n = std::min(width, 24);
  for(int i = 1; i <= n; i++) {
    const float k = (float)i * width / n / down;
    Mat m, q;
    cv::warpAffine(sf, m, cv::Matx23f(1, 0, -d.x * k, 0, 1, -d.y * k), sf.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT);
    cv::warpAffine(sf, q, cv::Matx23f(1, 0, d.x * k, 0, 1, d.y * k), sf.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT);
    acc += q - m; // 光の向きの逆側が暗く、光の側が明るくなる
  }
  acc = grow(acc, img.size());
  each(img, [&](Px& c, int x, int y) {
    const float v = -acc.at<float>(y, x) / n * height;
    for(int i = 0; i < 3; i++) c[i] = u8(c[i] + v);
  });
  return true;
}

bool extrude(void*, FilterInData* f, const Prop& p) {
  const int depth   = inum(p, "depth", 40, 0, 400);
  const auto d      = dir(num(p, "angle", 45, -360, 360));
  const float bevel = num(p, "bevel", 6, 0, 100);
  const float shade = num(p, "shade", 55, 0, 100) / 100;
  const auto side   = col(p, "side_color", 150, 60, 40);
  Mat face          = pad(input(f), padding(depth * d.x, 0), padding(depth * d.y, 0));
  const Mat a       = alpha_of(face);
  if(bevel > 0) bevel_light(face, bevel, -125, 0.7f, {255, 255, 255});
  const cv::Rect box = cv::boundingRect(a);
  if(!box.empty() && depth > 0) {
    const int ex = (int)std::ceil(std::abs(d.x) * depth) + 1, ey = (int)std::ceil(std::abs(d.y) * depth) + 1;
    const cv::Rect area = cv::Rect(box.x - ex, box.y - ey, box.width + ex * 2, box.height + ey * 2) & cv::Rect(0, 0, a.cols, a.rows);
    std::vector<cv::Point> off(depth + 1);
    for(int k = 0; k <= depth; k++) off[k] = {(int)std::lround(d.x * k), (int)std::lround(d.y * k)};
#pragma omp parallel for schedule(dynamic, 8)
    for(int y = area.y; y < area.y + area.height; y++)
      for(int x = area.x; x < area.x + area.width; x++) {
        Px& c = face.ptr<Px>(y)[x];
        if(c[3] == 255) continue;
        float cover = 0;
        int at_k    = 0;
        for(int k = 1; k <= depth && cover < 1; k++) { // 手前の層から探す
          const float v = a8(a, x - off[k].x, y - off[k].y);
          if(v > cover) {
            if(cover < 0.5f) at_k = k;
            cover = v;
          }
        }
        if(cover > 0) {
          const float k = 1 - shade * at_k / depth;
          under(c, side * k, cover);
        }
      }
  }
  output(f, face);
  return true;
}

} // namespace

void register_shadow(mu::ABIContext* abi) {
  uint64_t id = 0x25300;
  fx::add(abi, id++, "ベベル(アルファ)", "縁の不透明度から立体の光沢を作る", {fx::num("thickness", "厚み", 18, 1, 300, 0.3f), fx::num("light_angle", "光の角度", -125, -360, 360), fx::num("intensity", "強さ", 80, 0, 300), fx::color("color", "光の色", 255, 255, 255)}, &bevel_alpha);
  fx::add(abi, id++, "凸エッジ", "縁を押し出して立体的に見せる", {fx::num("width", "幅", 12, 1, 100, 0.2f), fx::num("height", "高さ", 100, 0, 400), fx::num("angle", "角度", -45, -360, 360)}, &convex_edge);
  fx::add(abi, id++, "押し出し立体化", "奥行き方向に伸ばし面取りする", {fx::num("depth", "奥行き", 40, 0, 400), fx::num("angle", "角度", 45, -360, 360), fx::num("bevel", "面取り", 6, 0, 100, 0.2f), fx::num("shade", "奥の暗さ", 55, 0, 100), fx::color("side_color", "側面の色", 150, 60, 40)},
          &extrude);
  fx::add(abi, id++, "ドロップシャドウ", "ずらした影を落とす",
          {fx::num("distance", "距離", 18, 0, 800), fx::num("angle", "角度", 45, -360, 360), fx::num("softness", "柔らかさ", 8, 0, 200, 0.3f), fx::num("opacity", "不透明度", 65, 0, 100), fx::color("color", "色", 0, 0, 0), fx::check("shadow_only", "影のみ", false)}, &drop_shadow);
  fx::add(abi, id++, "ロングシャドウ", "斜めに長く伸びるフラットな影", {fx::num("length", "長さ", 160, 0, 1000), fx::num("angle", "角度", 45, -360, 360), fx::num("fade", "先の薄れ", 70, 0, 100), fx::num("opacity", "不透明度", 80, 0, 100), fx::color("color", "色", 40, 20, 60)}, &long_shadow);
  fx::add(abi, id++, "内側シャドウ", "形の内側に影を付ける", {fx::num("x", "X", 14, -800, 800), fx::num("y", "Y", 14, -800, 800), fx::num("blur", "ぼかし", 10, 0, 200, 0.3f), fx::num("opacity", "不透明度", 75, 0, 100), fx::color("color", "色", 0, 0, 0)}, &inner_shadow);
  fx::add(abi, id++, "放射シャドウ", "点光源から投影した影",
          {fx::num("light_x", "光源X(%)", 30, -500, 600), fx::num("light_y", "光源Y(%)", 15, -500, 600), fx::num("projection", "投影距離", 20, 0, 200), fx::num("softness", "柔らかさ", 6, 0, 200, 0.3f), fx::num("opacity", "不透明度", 60, 0, 100), fx::color("color", "色", 0, 0, 0)}, &radial_shadow);
  fx::add(abi, id++, "地面への影", "床や壁に倒れたような影", {fx::num("angle", "傾き", 45, -80, 80), fx::num("squash", "影の高さ(%)", 40, -200, 200), fx::num("blur", "ぼかし", 6, 0, 200, 0.3f), fx::num("opacity", "不透明度", 55, 0, 100), fx::color("color", "色", 0, 0, 0)}, &ground_shadow);
  fx::add(abi, id++, "ニューモーフィズム", "明暗2つの影で浮き出た質感にする",
          {fx::num("distance", "距離", 14, 0, 400, 0.3f), fx::num("blur", "ぼかし", 12, 0, 200, 0.3f), fx::num("opacity", "不透明度", 80, 0, 100), fx::color("light", "明るい影", 255, 255, 255), fx::color("dark", "暗い影", 40, 50, 80), fx::check("inset", "くぼみ", false)}, &neumorphism);
}

} // namespace st
