// 数値・時刻・進み具合の表示(文字はOpenCVの内蔵フォント: 半角英数字のみ)
#include "gen_common.hpp"
#include <cstdio>
#include <string>

namespace gen {
namespace {

// 位置(%)を中心に縁取り付きの文字を描く
bool draw_text(FilterInData* f, const Prop& p, const std::string& text, float def_x, float def_y, float def_size) {
  const cv::Mat m  = fx::view(f->img);
  const float size = std::max(4.0f, std::min(2000.0f, get(p, "size", def_size))), outline = std::max(0.0f, std::min(100.0f, get(p, "outline", 4)));
  const int font     = fx::get_choice(p, "font", 0) == 1 ? cv::FONT_HERSHEY_TRIPLEX : cv::FONT_HERSHEY_DUPLEX;
  const double scale = size / 22.0;
  const int thick    = std::max(1, std::min(255, (int)(size * 0.09f)));
  int base           = 0;
  const cv::Size ts  = cv::getTextSize(text, font, scale, thick, &base);
  const cv::Point org((int)(m.cols * get(p, "x", def_x) / 100 - ts.width * 0.5f), (int)(m.rows * get(p, "y", def_y) / 100 + ts.height * 0.5f));
  const Col c = col(p, "color", 255, 255, 255), oc = col(p, "outline_color", 0, 0, 0);
  auto layer_of = [&](int t, const Col& color) {
    cv::Mat mask(m.size(), CV_8UC1, cv::Scalar(0));
    cv::putText(mask, text, org, font, scale, cv::Scalar(255), t, cv::LINE_AA);
    return colorize(mask, color);
  };
  cv::Mat layer = layer_of(thick, c);
  if(outline >= 1) {
    cv::Mat back = layer_of(std::min(255, thick + (int)(outline * 2)), oc);
    composite(back, layer, kNormal, 1);
    layer = back;
  }
  return finish(f, layer, p, kNormal);
}

std::string format_time(double sec, int format, float fps) {
  const bool neg        = sec < 0;
  sec                   = std::min(3.6e8, std::fabs(sec));
  const long long total = (long long)std::floor(sec + 1e-6);
  const int h = (int)(total / 3600), mi = (int)(total / 60 % 60), s = (int)(total % 60);
  const double rest = sec - total;
  char buf[64];
  if(format == 0)
    std::snprintf(buf, sizeof(buf), "%02d:%02d:%02d:%02d", h, mi, s, (int)std::max(0.0, std::floor(rest * fps + 1e-3)));
  else if(format == 1)
    std::snprintf(buf, sizeof(buf), "%02d:%02d:%02d.%03d", h, mi, s, (int)std::max(0.0, rest * 1000));
  else if(format == 2)
    std::snprintf(buf, sizeof(buf), "%02d:%02d", h * 60 + mi, s);
  else
    std::snprintf(buf, sizeof(buf), "%lld", (long long)std::floor(sec * fps + 1e-3));
  return (neg ? "-" : "") + std::string(buf);
}

bool proc_counter(void*, FilterInData* f, const Prop& p) {
  const double v   = get(p, "start", 0) + (double)get(p, "speed", 100) * fx::time_sec(f);
  const int digits = std::max(0, std::min(12, (int)get(p, "digits", 4))), dec = std::max(0, std::min(6, (int)get(p, "decimals", 0))), format = fx::get_choice(p, "format", 0);
  std::string s;
  if(format == 3)
    s = format_time(v, 2, 30);
  else {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.*f", dec, std::max(-1e15, std::min(1e15, std::fabs(v))));
    s                = buf;
    const size_t dot = std::min(s.find('.'), s.size());
    if((int)dot < digits) s.insert(0, digits - dot, '0');
    if(format == 1) // 3桁区切り
      for(int i = (int)std::min(s.find('.'), s.size()) - 3; i > 0; i -= 3) s.insert(i, ",");
    if(v < 0 && s.find_first_not_of("0.,") != std::string::npos) s.insert(0, "-");
    if(format == 2) s += "%";
  }
  return draw_text(f, p, s, 50, 50, 120);
}

bool proc_timecode(void*, FilterInData* f, const Prop& p) {
  const float fps  = f->compo && f->compo->framerate > 0 ? f->compo->framerate : 30.0f;
  const int base   = fx::get_choice(p, "base", 0);
  const double sec = (base == 0 ? f->frame / fps : fx::time_sec(f)) + get(p, "offset", 0);
  return draw_text(f, p, format_time(sec, fx::get_choice(p, "format", 0), fps), 50, 88, 56);
}

bool proc_progress(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  float v         = clamp01(get(p, "progress", 100) / 100.0f);
  const float dur = get(p, "duration", 1);
  if(dur > 0) v *= clamp01(fx::time_sec(f) / dur);
  const int shape = fx::get_choice(p, "shape", 0);
  const float cx = m.cols * get(p, "x", 50) / 100, cy = m.rows * get(p, "y", 85) / 100;
  const float len = std::max(2.0f, get(p, "length", 70) / 100.0f * (shape == 1 ? std::min(m.cols, m.rows) : m.cols)), th = std::max(1.0f, get(p, "thickness", 30));
  const Col c = col(p, "color", 60, 210, 120), bg = col(p, "bg", 0, 0, 0, 140);
  const int seg = (int)get(p, "segments", 0);
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        const float u = x + 0.5f - cx, w = y + 0.5f - cy;
                        float sd, filled, t;
                        if(shape == 1) { // 円
                          const float r = std::hypot(u, w), R = len * 0.5f;
                          sd     = std::fabs(r - R + th * 0.5f) - th * 0.5f;
                          t      = fract(std::atan2(u, -w) / (2 * kPi));
                          filled = v >= 1 ? 1 : clamp01((v - t) * 2 * kPi * r + 0.5f);
                        } else {
                          sd     = sd_round_box(u, w, len * 0.5f, th * 0.5f, shape == 2 ? 0 : th * 0.5f);
                          t      = clamp01(u / len + 0.5f);
                          filled = v <= 0 ? 0 : clamp01((v - 0.5f) * len - u + 0.5f);
                        }
                        float a = cover(sd);
                        if(seg > 1) {
                          const float unit = fract(t * seg);
                          a *= clamp01((std::min(unit, 1 - unit)) * (shape == 1 ? kPi * len : len) / seg - 1.5f);
                        }
                        return px(mix(bg, c, filled), a);
                      }),
                p, kNormal);
}

#define TEXT_PARAMS(px_, py_, size_)                                                                                                                                                                                                                                                                       \
  fx::num("x", "位置X(%)", px_, -100, 200), fx::num("y", "位置Y(%)", py_, -100, 200), fx::num("size", "文字の大きさ", size_, 4, 1000), fx::choice("font", "書体", 0, "ゴシック風|明朝風"), fx::color("color", "文字の色", 255, 255, 255), fx::color("outline_color", "縁の色", 0, 0, 0),                   \
    fx::num("outline", "縁の太さ", 4, 0, 100), mode_param(kNormal), opacity_param()

} // namespace

void reg_info(mu::ABIContext* abi) {
  fx::add(abi, 0x26500, "カウンター", "数値を増減させて表示する",
          {fx::num("start", "開始値", 0, -1000000, 1000000), fx::num("speed", "1秒の増加量", 100, -1000000, 1000000), fx::num("digits", "最小桁数", 4, 0, 12, 0.1f), fx::num("decimals", "小数の桁", 0, 0, 6, 0.05f), fx::choice("format", "形式", 0, "数値|3桁区切り|パーセント|分:秒"),
           TEXT_PARAMS(50, 50, 120)},
          &proc_counter);
  fx::add(abi, 0x26501, "タイムコード", "現在の時刻を焼き込む",
          {fx::choice("format", "形式", 0, "時:分:秒:フレーム|時:分:秒.ミリ秒|分:秒|フレーム番号"), fx::choice("base", "基準", 0, "タイムライン|オブジェクト開始"), fx::num("offset", "ずらす秒数", 0, -360000, 360000, 0.1f), TEXT_PARAMS(50, 88, 56)}, &proc_timecode);
  fx::add(abi, 0x26502, "進行バー", "進み具合を示す帯や円を描く",
          {fx::choice("shape", "形", 0, "丸い帯|円|四角い帯"), fx::num("progress", "進行(%)", 100, 0, 100), fx::num("duration", "満ちる秒数(0で手動)", 1, 0, 3600, 0.05f), fx::num("x", "位置X(%)", 50, -100, 200), fx::num("y", "位置Y(%)", 85, -100, 200), fx::num("length", "長さ・直径(%)", 70, 0, 100),
           fx::num("thickness", "太さ", 30, 1, 500), fx::num("segments", "分割数", 0, 0, 100, 0.1f), fx::color("color", "色", 60, 210, 120), fx::color("bg", "下地の色", 0, 0, 0, 140), mode_param(kNormal), opacity_param()},
          &proc_progress);
}

} // namespace gen
