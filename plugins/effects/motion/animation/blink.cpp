// 点滅・ストロボ・明滅・拍に合わせた変化
#include "canvas.hpp"

namespace anim {
namespace {

void fade(FilterInData* f, float alpha) {
  if(alpha >= 0.999f) return;
  cv::Mat m   = fx::view(f->img);
  const int a = (int)std::lround(std::clamp(alpha, 0.0f, 1.0f) * 256);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* row = m.ptr<cv::Vec4b>(y);
    for(int x = 0; x < m.cols; x++) row[x][3] = (uint8_t)((row[x][3] * a) >> 8);
  }
  f->img->has_alpha = true;
}

// 色を混ぜる(mode 0=指定色, 1=反転, 2=加算)
void colorize(FilterInData* f, const mu::Vec4b& c, int mode, float amount) {
  if(amount <= 0.001f) return;
  cv::Mat m = fx::view(f->img);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* row = m.ptr<cv::Vec4b>(y);
    for(int x = 0; x < m.cols; x++)
      for(int i = 0; i < 3; i++) {
        const int v = row[x][i], to = mode == 1 ? 255 - v : mode == 2 ? std::min(255, v + c[i]) : c[i];
        row[x][i] = cv::saturate_cast<uint8_t>(v + (to - v) * amount);
      }
  }
}

bool blink(void*, FilterInData* f, const Prop& p) {
  const float iv = std::max(num(p, "interval", 0.5f), 0.02f);
  const float u  = fx::time_sec(f) / iv + num(p, "phase", 0) / 100;
  if(u - std::floor(u) < num(p, "duty", 50) / 100) return true;
  const float a = num(p, "off_opacity", 0) / 100;
  colorize(f, fx::get_color(p, "color", mu::Vec4b(255, 0, 0, 255)), 0, num(p, "color_amount", 0) / 100);
  fade(f, a);
  return true;
}

bool blink_in(void*, FilterInData* f, const Prop& p) {
  const auto pr = progress(f, p);
  if(pr.raw >= 1) return true;
  if(pr.raw <= 0) {
    fade(f, 0);
    return true;
  }
  const float iv  = std::max(num(p, "interval", 0.12f), 0.01f);
  const bool on   = std::fmod(fx::time_sec(f), iv) < iv * 0.5f;
  const float amt = num(p, "color_amount", 100) / 100;
  if(on) colorize(f, fx::get_color(p, "color", mu::Vec4b(255, 255, 255, 255)), 0, amt * (1 - pr.raw));
  fade(f, on ? 1.0f : ease(sel(p, "ease", 0), pr.raw));
  return true;
}

bool strobe_color(void*, FilterInData* f, const Prop& p) {
  const float period = std::max(num(p, "period", 0.5f), 0.02f);
  const float t      = fx::time_sec(f);
  const float since  = t - std::floor(t / period) * period;
  if(since >= num(p, "length", 0.15f) && !(t < num(p, "length", 0.15f))) return true;
  mu::Vec4b c = fx::get_color(p, "color", mu::Vec4b(255, 40, 80, 255));
  int mode    = sel(p, "mode", 0);
  if(mode == 3) { // 虹色を順に
    const int k = (int)std::floor(t / period);
    for(int i = 0; i < 3; i++) c[i] = (uint8_t)(127.5f + 127.5f * std::cos(TAU * (k * 0.29f - i / 3.0f)));
    mode = 0;
  }
  if(mode == 2) {
    fade(f, 1 - num(p, "amount", 100) / 100);
    return true;
  }
  colorize(f, c, mode == 1 ? 1 : 0, num(p, "amount", 100) / 100);
  return true;
}

bool flicker(void*, FilterInData* f, const Prop& p) {
  const float amount = num(p, "amount", 60) / 100;
  const int k = (int)std::floor(fx::time_sec(f) * std::max(num(p, "rate", 15), 0.0f)), seed = (int)num(p, "seed", 3);
  float r          = fx::hash01(k, 0, seed);
  r                = r * r; // たまに大きく落ちる
  const float gain = 1 - r * amount;
  if(sel(p, "target", 0) == 1) {
    fade(f, gain);
    return true;
  }
  cv::Mat m   = fx::view(f->img);
  const int g = (int)std::lround(std::max(gain, 0.0f) * 256);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* row = m.ptr<cv::Vec4b>(y);
    for(int x = 0; x < m.cols; x++)
      for(int i = 0; i < 3; i++) row[x][i] = (uint8_t)((row[x][i] * g) >> 8);
  }
  return true;
}

bool beat_track(void*, FilterInData* f, const Prop& p) {
  const float beat = (fx::time_sec(f) - num(p, "offset", 0)) * num(p, "bpm", 120) / 60;
  const float n = std::floor(beat), ph = beat - n;
  float w = 0;
  switch(sel(p, "curve", 0)) {
    case 0: w = std::exp(-5 * ph); break;                          // 減衰
    case 1: w = ((int)std::fmod(std::abs(n), 4.0f)) / 3.0f; break; // 段階(4拍)
    case 2: w = 0.5f + 0.5f * std::cos(TAU * ph); break;           // 正弦
    case 3: w = 1 - std::abs(2 * ph - 1); break;                   // 三角
    default: w = fx::hash01((int)n, 0, 11); break;                 // 乱数
  }
  const float r = num(p, "range", 30);
  Xf x;
  switch(sel(p, "target", 0)) {
    case 0: x.sx = x.sy = std::max(0.0f, 1 + w * r / 100); break;
    case 1: x.rz = w * r; break;
    case 2: x.dx = w * r; break;
    case 3: x.dy = -w * r; break;
    case 4: fade(f, 1 - w * r / 100); return true;
    default: colorize(f, mu::Vec4b(255, 255, 255, 255), 0, std::clamp(w * r / 100, -1.0f, 1.0f)); return true;
  }
  transform(f->img, x);
  return true;
}

} // namespace

void register_blink(mu::ABIContext* abi) {
  using fx::choice;
  using fx::color;
  using fx::num;
  add(abi, "点滅", "一定周期で表示を切り替える",
      {num("interval", "周期(秒)", 0.5f, 0.02f, 30, 0.01f), num("duty", "表示の割合(%)", 50, 0, 100), num("off_opacity", "消灯時の不透明度(%)", 20, 0, 100), num("color_amount", "消灯時の色(%)", 0, 0, 100), color("color", "色", 255, 0, 0), num("phase", "位相(%)", 0, 0, 100)}, &blink);
  add(abi, "点滅して登場", "点滅しながら現れる", with_timing({num("interval", "点滅周期(秒)", 0.12f, 0.01f, 5, 0.01f), num("color_amount", "発光の色(%)", 100, 0, 100), color("color", "色", 80, 220, 255)}, 1.0f, 0), &blink_in);
  add(abi, "色ストロボ", "周期的に色や反転を挟む", {num("period", "周期(秒)", 0.5f, 0.02f, 30, 0.01f), num("length", "長さ(秒)", 0.15f, 0, 10, 0.01f), choice("mode", "方法", 0, "指定色|反転|透明|虹色"), num("amount", "強さ(%)", 100, 0, 100), color("color", "色", 255, 40, 80)}, &strobe_color);
  add(abi, "明滅", "不規則に明るさが揺れる", {num("amount", "強さ(%)", 60, 0, 100), num("rate", "速さ(回/秒)", 15, 0, 120), choice("target", "対象", 0, "明るさ|不透明度"), num("seed", "乱数の種", 3, 0, 9999)}, &flicker);
  add(abi, "BPM同期値変化", "拍に合わせて拡大や回転などを変える",
      {num("bpm", "BPM", 120, 1, 600), num("offset", "開始位置(秒)", 0, -60, 60, 0.01f), choice("curve", "変化の形", 2, "減衰|段階(4拍)|正弦|三角|乱数"), choice("target", "対象", 0, "拡大|回転|横位置|縦位置|不透明度|明るさ"), num("range", "変化量", 30, -1000, 1000)}, &beat_track);
}

} // namespace anim
