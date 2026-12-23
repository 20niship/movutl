// 中心を持つ変形: 膨張/球面/渦/つまみ/極座標/魚眼/CRT/収差/ジグザグ/同心円ひねり/入れ子
#include "distort.hpp"

namespace distort {
namespace {

bool bulge(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float k = std::clamp(fx::get(p, "height", 60), -100.0f, 100.0f) / 100;
  return radial(f, frame(f, p, 100), [k](float t, float& d, float&) { d *= 1 - k * (1 - t) * (1 - t); });
}

bool spherize(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float k = std::clamp(fx::get(p, "amount", 100), -100.0f, 100.0f) / 100;
  return radial(f, frame(f, p, 100), [k](float t, float& d, float&) {
    if(t <= 1e-6f) return;
    const float s = k >= 0 ? std::asin(t) * 2 / PI : std::sin(t * PI / 2);
    d *= fx::mix(1.0f, s / t, std::abs(k));
  });
}

bool twirl(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float a = rad(fx::get(p, "angle", 180));
  return radial(f, frame(f, p, 100), [a](float t, float&, float& ang) { ang -= a * (1 - t) * (1 - t); });
}

bool pinch(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float k = std::clamp(fx::get(p, "amount", 60), -100.0f, 100.0f) / 100;
  return radial(f, frame(f, p, 100), [k](float t, float& d, float&) {
    if(t > 1e-6f) d *= std::pow(std::sin(t * PI / 2), -k * 0.9f);
  });
}

bool polar(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const Frame c      = frame(f, p, 100);
  const float amount = fx::clamp01(fx::get(p, "amount", 100) / 100);
  const float swirl  = fx::get(p, "swirl", 0) / 360;
  const bool to_rect = fx::get_choice(p, "direction", 0) == 1;
  return fx::warp_image(
    f,
    [=](float x, float y, float& sx, float& sy) {
      float u, v;
      if(!to_rect) { // 直交→極: 横が角度、縦が半径
        const float d = std::hypot(x - c.cx, y - c.cy) / c.r;
        if(amount >= 1 && d > 1) return false;
        u = std::atan2(x - c.cx, -(y - c.cy)) / (2 * PI) + 0.5f + swirl * d;
        u = (u - std::floor(u)) * c.w;
        v = d * c.h;
      } else {
        const float a = (x / c.w - 0.5f + swirl * y / c.h) * 2 * PI, d = y / c.h * c.r;
        u = c.cx + d * std::sin(a), v = c.cy - d * std::cos(a);
      }
      sx = fx::mix(x, u, amount), sy = fx::mix(y, v, amount);
      return true;
    },
    fx::Edge::Transparent);
}

// 中心からの距離(半対角線で正規化)を変換するレンズ歪み
template <class Fn> bool lens(mu::FilterInData* f, Fn scale) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float cx = w / 2, cy = h / 2, R = std::max(1.0f, std::hypot(cx, cy));
  return fx::warp_image(f, [=](float x, float y, float& sx, float& sy) {
    const float dx = x - cx, dy = y - cy;
    const float k = scale(std::hypot(dx, dy) / R);
    if(!(k > 0)) return false;
    sx = cx + dx * k, sy = cy + dy * k;
    return true;
  });
}

bool fisheye(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float half = rad(std::clamp(fx::get(p, "fov", 130), 1.0f, 175.0f)) / 2;
  const float k    = fx::clamp01(fx::get(p, "strength", 100) / 100);
  const bool inv   = fx::get_check(p, "reverse", false);
  return lens(f, [=](float r) {
    if(r < 1e-6f) return 1.0f;
    const float s = inv ? std::atan(r * std::tan(half)) / half : std::tan(std::min(r * half, 1.55f)) / std::tan(half);
    return fx::mix(1.0f, s / r, k);
  });
}

bool optics(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float half = rad(std::clamp(fx::get(p, "fov", 70), 0.0f, 170.0f)) / 2;
  const bool inv   = fx::get_check(p, "reverse", false);
  return lens(f, [=](float r) {
    if(r < 1e-6f || half < 1e-4f) return 1.0f;
    // 画角分の半径方向の歪みを足し引きする(中心の倍率は1)
    const float s = inv ? std::tan(std::min(r * half, 1.55f)) / half : std::atan(r * half) / half;
    return s / r;
  });
}

bool crt_curve(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float curve = fx::get(p, "curve", 30) / 100, mask = fx::clamp01(fx::get(p, "mask", 40) / 100), edge = fx::clamp01(fx::get(p, "edge", 50) / 100);
  fx::warp_image(f, [=](float x, float y, float& sx, float& sy) {
    const float u = x / w * 2 - 1, v = y / h * 2 - 1;
    const float uu = u * (1 + curve * v * v * 0.5f) * (1 + curve * 0.08f), vv = v * (1 + curve * u * u * 0.5f) * (1 + curve * 0.08f);
    sx = (uu + 1) / 2 * w, sy = (vv + 1) / 2 * h;
    return std::abs(uu) <= 1 && std::abs(vv) <= 1;
  });
  cv::Mat m = fx::view(f->img);
#pragma omp parallel for
  for(int y = 0; y < m.rows; y++) {
    auto* row = m.ptr<cv::Vec4b>(y);
    for(int x = 0; x < m.cols; x++) {
      const float u = (x + 0.5f) / w * 2 - 1, v = (y + 0.5f) / h * 2 - 1;
      const float vig  = 1 - edge * fx::smooth(0.5f, 1.0f, std::max(u * u, v * v));
      const float line = 1 - mask * 0.4f * (y % 3 == 0);
      for(int i = 0; i < 3; i++) row[x][i] = cv::saturate_cast<uint8_t>(row[x][i] * vig * line * (x % 3 == i ? 1.0f + mask * 0.25f : 1.0f - mask * 0.3f));
    }
  }
  return true;
}

bool zigzag(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const Frame c      = frame(f, p, 100);
  const float amount = fx::get(p, "amount", 20), ridges = fx::get(p, "ridges", 6), phase = fx::time_sec(f) * fx::get(p, "speed", 1);
  const int style = fx::get_choice(p, "style", 0);
  return radial(f, c, [=](float t, float& d, float& a) {
    const float s    = t * ridges - phase;
    const float wave = (std::abs(s - std::floor(s) - 0.5f) * 4 - 1) * (1 - t);
    if(style == 0) // 放射状
      d = std::max(0.0f, d + wave * amount);
    else if(style == 1) // 回転
      a += wave * amount / 100;
    else
      d = std::max(0.0f, d + wave * amount), a += wave * amount / 200;
  });
}

bool circular_disp(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float amount = rad(fx::get(p, "amount", 25)), period = std::max(2.0f, fx::get(p, "period", 40));
  const float phase = fx::time_sec(f) * fx::get(p, "speed", 0);
  const Frame c     = frame(f, p, 100);
  return radial(f, c, [=](float, float& d, float& a) { a += ((int)std::floor(d / period - phase) & 1) ? amount : -amount; });
}

bool droste(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float inner = std::clamp(fx::get(p, "inner", 60), 5.0f, 95.0f) / 100;
  const float spin  = rad(fx::get(p, "rotate", 10));
  float z           = fx::time_sec(f) * fx::get(p, "speed", 0.5f);
  z                 = z - std::floor(z);
  const float zoom  = std::pow(inner, z); // 1周期で内側の像が全体になる
  const cv::Mat src = fx::view(f->img).clone();
  cv::Mat dst       = fx::view(f->img);
#pragma omp parallel for schedule(dynamic, 8)
  for(int y = 0; y < dst.rows; y++)
    for(int x = 0; x < dst.cols; x++) {
      cv::Vec4f acc(0, 0, 0, 0);
      // 手前(内側)の階層から順に下の階層を透かして重ねる
      for(int level = 7; level >= -1 && acc[3] < 0.999f; level--) {
        const float s = zoom / std::pow(inner, (float)level), a = -spin * (level + 1 - z);
        const float dx = (x + 0.5f - w / 2) * s, dy = (y + 0.5f - h / 2) * s;
        const float sx = w / 2 + dx * std::cos(a) - dy * std::sin(a), sy = h / 2 + dx * std::sin(a) + dy * std::cos(a);
        if(sx < 0 || sy < 0 || sx > w || sy > h) continue;
        const cv::Vec4f c = fx::sample(src, sx, sy, fx::Edge::Clamp);
        const float k     = 1 - acc[3];
        for(int i = 0; i < 4; i++) acc[i] += c[i] * k;
      }
      dst.at<cv::Vec4b>(y, x) = fx::unpremul(acc);
    }
  return true;
}

} // namespace

void add_radial(mu::ABIContext* abi, uint64_t g) {
  const auto cx = fx::num("cx", "中心X", 0, -100, 100, 0.5f), cy = fx::num("cy", "中心Y", 0, -100, 100, 0.5f);
  auto radius = [](float d) { return fx::num("radius", "半径", d, 0, 400); };
  fx::add(abi, g++, "膨張レンズ", "円形の領域を膨らませる/凹ませる", {fx::num("height", "膨らみ", 60, -100, 100), radius(100), cx, cy}, &bulge);
  fx::add(abi, g++, "球面化", "球に貼ったように歪ませる", {fx::num("amount", "適用量", 100, -100, 100), radius(100), cx, cy}, &spherize);
  fx::add(abi, g++, "渦巻き", "中心に近いほど大きく回転させる", {fx::num("angle", "ねじれ角", 180, -1440, 1440), radius(100), cx, cy}, &twirl);
  fx::add(abi, g++, "つまみ", "中心へ吸い込む・押し出す", {fx::num("amount", "適用量", 60, -100, 100), radius(120), cx, cy}, &pinch);
  fx::add(abi, g++, "極座標変換", "直交座標と極座標を相互に変換", {fx::num("amount", "適用量", 100, 0, 100), fx::choice("direction", "変換", 0, "直交→極|極→直交"), fx::num("swirl", "ひねり", 0, -720, 720), radius(100), cx, cy}, &polar);
  fx::add(abi, g++, "魚眼化", "強い樽型の魚眼表現(逆補正も)", {fx::num("fov", "画角", 130, 1, 175), fx::num("strength", "適用量", 100, 0, 100), fx::check("reverse", "逆補正", false)}, &fisheye);
  fx::add(abi, g++, "ブラウン管の湾曲", "CRTの曲面とマスク", {fx::num("curve", "湾曲", 30, 0, 100), fx::num("mask", "マスク", 40, 0, 100), fx::num("edge", "周辺の暗さ", 50, 0, 100)}, &crt_curve);
  fx::add(abi, g++, "ジグザグ", "放射状の折れ線波で歪ませる", {fx::num("amount", "振幅", 20, -200, 200), fx::num("ridges", "山の数", 6, 0, 50, 0.1f), fx::choice("style", "種類", 0, "放射状|回転|両方"), fx::num("speed", "速度", 1, -20, 20, 0.1f), radius(120), cx, cy}, &zigzag);
  fx::add(abi, g++, "回転ひねり変位", "同心円ごとに回転をずらす", {fx::num("amount", "回転のずれ", 25, -180, 180), fx::num("period", "輪の幅", 40, 2, 500), fx::num("speed", "速度", 0, -20, 20, 0.1f), radius(150), cx, cy}, &circular_disp);
  fx::add(abi, g++, "無限ズーム(入れ子)", "自身を入れ子にして寄り続ける", {fx::num("inner", "内側の大きさ", 60, 5, 95), fx::num("speed", "速度", 0.5f, -5, 5, 0.01f), fx::num("rotate", "階層ごとの回転", 10, -180, 180)}, &droste);
  fx::add(abi, g++, "光学収差補正", "画角指定で樽型/糸巻き歪みを加減する", {fx::num("fov", "画角", 70, 0, 170), fx::check("reverse", "逆方向(糸巻き)", false)}, &optics);
}

} // namespace distort
