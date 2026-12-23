// 揺れ・回転・往復などの繰り返し運動
#include "canvas.hpp"

namespace anim {
namespace {

bool shake(void*, FilterInData* f, const Prop& p) {
  const float amp = num(p, "amplitude", 20), ang = num(p, "angle", 3), interval = std::max(num(p, "interval", 1), 1.0f);
  const int seed = (int)num(p, "seed", 0), k = (int)std::floor(local_frame(f) / interval);
  Xf x;
  x.dx = (fx::hash01(k, 0, seed) * 2 - 1) * amp;
  x.dy = (fx::hash01(k, 1, seed) * 2 - 1) * amp;
  x.rz = (fx::hash01(k, 2, seed) * 2 - 1) * ang;
  transform(f->img, x);
  return true;
}

bool wiggle(void*, FilterInData* f, const Prop& p) {
  const float t = fx::time_sec(f) * num(p, "freq", 3);
  const int oct = (int)num(p, "octaves", 1), seed = (int)num(p, "seed", 1);
  Xf x;
  const float pos = num(p, "amp", 30), rot = num(p, "rotation", 5), sc = num(p, "scale", 0) / 100, op = num(p, "opacity", 0) / 100;
  x.dx = fbm(t, seed, oct) * pos;
  x.dy = fbm(t, seed + 1000, oct) * pos;
  x.rz = fbm(t, seed + 2000, oct) * rot;
  x.sx = x.sy = std::max(0.0f, 1 + fbm(t, seed + 3000, oct) * sc);
  transform(f->img, x, 1 - std::abs(fbm(t, seed + 4000, oct)) * op);
  return true;
}

bool handheld(void*, FilterInData* f, const Prop& p) {
  const float amount = num(p, "amount", 25), rot = num(p, "rotation", 1.5f);
  const float t  = fx::time_sec(f) * num(p, "freq", 1);
  const int seed = (int)num(p, "seed", 7);
  Xf x;
  x.dx = (fbm(t, seed, 3) + 0.15f * noise(t * 9, seed + 5)) * amount;
  x.dy = (fbm(t, seed + 100, 3) + 0.15f * noise(t * 9, seed + 105)) * amount;
  x.rz = fbm(t * 0.7f, seed + 200, 2) * rot;
  if(!flag(p, "hide_edges", false)) {
    transform(f->img, x);
    return true;
  }
  // 端が見えないように揺れ幅の分だけ拡大し、元の大きさのまま描く
  const cv::Mat src = fx::view(f->img).clone();
  const float w = (float)src.cols, h = (float)src.rows;
  const float zoom = 1 + 2 * std::min(1.2f * std::abs(amount) / std::max(std::min(w, h), 1.0f) + std::abs(rot) * PI / 180, 1.0f);
  cv::Mat m        = cv::getRotationMatrix2D({w / 2, h / 2}, -x.rz, zoom);
  m.at<double>(0, 2) += x.dx;
  m.at<double>(1, 2) += x.dy;
  cv::Mat dst = fx::view(f->img);
  cv::warpAffine(src, dst, m, src.size(), cv::INTER_LINEAR, cv::BORDER_REFLECT);
  return true;
}

bool pendulum(void*, FilterInData* f, const Prop& p) {
  const float a = num(p, "angle", 20) * std::sin(TAU * (fx::time_sec(f) * num(p, "speed", 0.8f) + num(p, "phase", 25) / 100));
  Xf x;
  x.rz    = a;
  x.pivot = {0, (num(p, "pivot", -50) / 100) * f->img->height};
  transform(f->img, x);
  return true;
}

bool bounce(void*, FilterInData* f, const Prop& p) {
  const float u      = fx::time_sec(f) * num(p, "speed", 1.5f) + num(p, "offset", 25) / 100;
  const float ph     = u - std::floor(u);
  const float h      = 4 * ph * (1 - ph); // 放物線
  const float squash = num(p, "squash", 25) / 100 * std::max(0.0f, 1 - h * 4);
  Xf x;
  x.pivot = {0, f->img->height / 2.0f}; // 底を支点に潰す
  x.dy    = -h * num(p, "height", 100);
  x.rz    = num(p, "angle", 0) * std::sin(PI * u);
  x.sx    = 1 + squash;
  x.sy    = std::max(0.05f, 1 - squash);
  transform(f->img, x);
  return true;
}

bool elastic(void*, FilterInData* f, const Prop& p) {
  float t              = fx::time_sec(f) - num(p, "delay", 0);
  const float interval = num(p, "interval", 0);
  if(interval > 0 && t > 0) t = std::fmod(t, interval);
  const float env = t < 0 ? 0 : std::exp(-num(p, "decay", 4) * t) * std::cos(TAU * num(p, "frequency", 3) * t);
  const float v   = env * num(p, "amplitude", 60);
  Xf x;
  switch(sel(p, "target", 0)) {
    case 0: x.sx = x.sy = std::max(0.0f, 1 - v / 100); break;
    case 1: x.dx = -v * 3; break;
    case 2: x.dy = -v * 3; break;
    default: x.rz = -v; break;
  }
  transform(f->img, x);
  return true;
}

bool spin(void*, FilterInData* f, const Prop& p) {
  const float t = fx::time_sec(f);
  Xf x;
  x.rz = std::fmod(num(p, "speed_z", 120) * t, 360.0f);
  x.rx = std::fmod(num(p, "speed_x", 0) * t, 360.0f);
  x.ry = std::fmod(num(p, "speed_y", 0) * t, 360.0f);
  transform(f->img, x);
  return true;
}

bool oscillate(void*, FilterInData* f, const Prop& p) {
  const float u  = fx::time_sec(f) * num(p, "speed", 1) + num(p, "phase", 25) / 100;
  const float ph = u - std::floor(u);
  float w        = std::sin(TAU * ph);
  switch(sel(p, "wave", 0)) {
    case 1: w = ph < 0.25f ? 4 * ph : ph < 0.75f ? 2 - 4 * ph : 4 * ph - 4; break; // 三角
    case 2: w = ph < 0.5f ? 1.0f : -1.0f; break;                                   // 矩形
    case 3: w = 2 * ph - 1; break;                                                 // のこぎり
    default: break;
  }
  const float a = num(p, "angle", 0) * PI / 180, d = w * num(p, "distance", 100);
  Xf x;
  x.dx = d * std::cos(a);
  x.dy = d * std::sin(a);
  transform(f->img, x);
  return true;
}

bool orbit(void*, FilterInData* f, const Prop& p) {
  const float a  = TAU * (fx::time_sec(f) * num(p, "speed", 0.5f) + num(p, "phase", 0) / 360);
  const float t  = num(p, "tilt", 0) * PI / 180;
  const float ex = num(p, "radius_x", 150) * std::cos(a), ey = num(p, "radius_y", 60) * std::sin(a);
  const float depth = num(p, "depth", 0) / 100 * std::sin(a); // 手前で大きく
  Xf x;
  x.dx = ex * std::cos(t) - ey * std::sin(t);
  x.dy = ex * std::sin(t) + ey * std::cos(t);
  x.sx = x.sy = std::max(0.05f, 1 + depth);
  transform(f->img, x);
  return true;
}

bool breathing(void*, FilterInData* f, const Prop& p) {
  const float beat = fx::time_sec(f) * num(p, "bpm", 60) / 60 + num(p, "phase", 0) / 100;
  const float ph   = beat - std::floor(beat);
  float w          = 0.5f - 0.5f * std::cos(TAU * ph);
  if(sel(p, "shape", 0) == 1) w = std::exp(-6 * ph);                                                                           // 拍
  if(sel(p, "shape", 0) == 2) w = std::exp(-std::pow((ph - 0.1f) * 16, 2)) + 0.7f * std::exp(-std::pow((ph - 0.35f) * 16, 2)); // 鼓動
  Xf x;
  x.sx = x.sy = std::max(0.0f, 1 + w * num(p, "amount", 20) / 100);
  transform(f->img, x);
  return true;
}

} // namespace

void register_motion(mu::ABIContext* abi) {
  using fx::check;
  using fx::choice;
  using fx::num;
  add(abi, "震える", "小刻みにランダム移動・回転する", {num("amplitude", "振幅(px)", 20, 0, 1000), num("angle", "角度(度)", 3, 0, 180, 0.1f), num("interval", "間隔(frame)", 1, 1, 120), num("seed", "乱数の種", 0, 0, 9999)}, &shake);
  add(abi, "ウィグル", "滑らかな乱数で位置・回転・拡大・不透明度を揺らす",
      {num("freq", "周波数(Hz)", 3, 0, 60, 0.1f), num("amp", "位置(px)", 30, 0, 1000), num("rotation", "回転(度)", 5, 0, 180, 0.1f), num("scale", "拡大(%)", 0, 0, 200), num("opacity", "不透明度(%)", 0, 0, 100), num("octaves", "細かさ", 1, 1, 6), num("seed", "乱数の種", 1, 0, 9999)}, &wiggle);
  add(abi, "手持ちカメラ", "手持ち撮影風の緩い揺れ", {num("amount", "揺れ(px)", 25, 0, 500), num("freq", "速さ", 1, 0, 10, 0.05f), num("rotation", "回転(度)", 1.5f, 0, 45, 0.1f), check("hide_edges", "端を隠す(拡大)", false), num("seed", "乱数の種", 7, 0, 9999)}, &handheld);
  add(abi, "振り子", "支点を中心に揺れる", {num("angle", "角度(度)", 20, 0, 180), num("speed", "速さ(回/秒)", 0.8f, 0, 20, 0.05f), num("pivot", "支点の高さ(%)", -50, -500, 500), num("phase", "位相(%)", 25, 0, 100)}, &pendulum);
  add(abi, "弾む", "跳ねる運動を繰り返す", {num("speed", "速さ(回/秒)", 1.5f, 0, 20, 0.05f), num("height", "高さ(px)", 100, 0, 2000), num("squash", "潰れ(%)", 25, 0, 90), num("angle", "傾き(度)", 0, -180, 180), num("offset", "位相(%)", 25, 0, 100)}, &bounce);
  add(abi, "弾性イージング", "行き過ぎて戻るばね状の動き",
      {choice("target", "対象", 0, "拡大|横位置|縦位置|回転"), num("amplitude", "大きさ", 60, -500, 500), num("frequency", "周波数(Hz)", 3, 0, 30, 0.1f), num("decay", "減衰", 4, 0, 30, 0.1f), num("delay", "開始の遅れ(秒)", 0, 0, 60, 0.01f), num("interval", "繰り返し間隔(秒)", 0, 0, 60, 0.05f)},
      &elastic);
  add(abi, "一定回転", "時間で回り続ける", {num("speed_z", "Z回転(度/秒)", 120, -3600, 3600), num("speed_x", "X回転(度/秒)", 0, -3600, 3600), num("speed_y", "Y回転(度/秒)", 0, -3600, 3600)}, &spin);
  add(abi, "反復移動", "2点間を往復する", {num("speed", "速さ(回/秒)", 1, 0, 30, 0.05f), num("distance", "距離(px)", 100, 0, 3000), num("angle", "方向(度)", 0, -360, 360), choice("wave", "波形", 0, "正弦|三角|矩形|のこぎり"), num("phase", "位相(%)", 25, 0, 100)}, &oscillate);
  add(abi, "楕円軌道", "楕円や円の軌道を回る",
      {num("radius_x", "横の半径", 150, 0, 3000), num("radius_y", "縦の半径", 60, 0, 3000), num("speed", "速さ(周/秒)", 0.5f, -20, 20, 0.05f), num("phase", "開始角度", 0, -360, 360), num("tilt", "軌道の傾き", 0, -180, 180), num("depth", "奥行き(%)", 0, 0, 90)}, &orbit);
  add(abi, "呼吸(拍動)", "周期的に拡大縮小する", {num("bpm", "BPM", 60, 0, 600), num("amount", "拡大量(%)", 20, -90, 300), choice("shape", "形", 0, "呼吸|拍|鼓動"), num("phase", "位相(%)", 0, 0, 100)}, &breathing);
}

} // namespace anim
