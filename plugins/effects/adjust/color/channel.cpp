// チャンネル単位の操作
#include "color_util.hpp"

namespace {
using namespace color;

bool proc_mixer(void*, mu::FilterInData* f, const cutil::Prop& p) {
  static const char* names[3][4] = {{"rr", "rg", "rb", "rc"}, {"gr", "gg", "gb", "gc"}, {"br", "bg", "bb", "bc"}};
  static const float defs[3][4]  = {{50, 0, 50, 0}, {0, 100, 0, 0}, {40, 0, 60, 0}};
  float m[3][4];
  for(int i = 0; i < 3; i++)
    for(int j = 0; j < 4; j++) m[i][j] = fx::get(p, names[i][j], defs[i][j]) / 100.0f;
  const bool mono = fx::get_check(p, "monochrome", false);
  map_rgb(f->img, [&](Rgb c, int, int) {
    Rgb o;
    for(int i = 0; i < 3; i++) {
      const float* row = m[mono ? 0 : i];
      o[i]             = row[0] * c.r + row[1] * c.g + row[2] * c.b + row[3];
    }
    return o;
  });
  return true;
}

bool proc_swap(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int from[4] = {fx::get_choice(p, "r_from", 2), fx::get_choice(p, "g_from", 0), fx::get_choice(p, "b_from", 1), fx::get_choice(p, "a_from", 3)};
  cv::Mat m         = fx::view(f->img);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* row = m.ptr<cv::Vec4b>(y);
    for(int x = 0; x < m.cols; x++) {
      const cv::Vec4b s    = row[x];
      const uint8_t src[7] = {s[0], s[1], s[2], s[3], (uint8_t)((s[0] * 77 + s[1] * 150 + s[2] * 29) >> 8), 255, 0};
      for(int i = 0; i < 4; i++) row[x][i] = src[std::clamp(from[i], 0, 6)];
    }
  }
  return true;
}

bool proc_offset(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float off[3] = {fx::get(p, "offset_r", 90), fx::get(p, "offset_g", 0), fx::get(p, "offset_b", -60)};
  const int overflow = fx::get_choice(p, "overflow", 0);
  apply_lut(f->img, make_lut([&](float v, int c) {
              float x = v + off[c] / 255.0f;
              if(overflow == 0 && (x < 0 || x > 1)) x -= std::floor(x);                       // 循環
              if(overflow == 1) x = 1.0f - std::fabs(x - 2.0f * std::floor(x / 2.0f) - 1.0f); // 折り返し
              return x;
            }));
  return true;
}

// 色成分が不透明度を超える画素(乗算済みアルファとしては不正な値)を整える
bool proc_overflow(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int mode = fx::get_choice(p, "mode", 0);
  cv::Mat m      = fx::view(f->img);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* row = m.ptr<cv::Vec4b>(y);
    for(int x = 0; x < m.cols; x++) {
      auto& px    = row[x];
      const int a = px[3], mx = std::max({px[0], px[1], px[2]});
      if(mx <= a) continue;
      if(mode == 0) {
        for(int i = 0; i < 3; i++) px[i] = (uint8_t)std::min<int>(px[i], a); // 切り詰め
      } else if(mode == 1) {
        for(int i = 0; i < 3; i++) px[i] = (uint8_t)(px[i] * a / mx); // 色相を保って縮める
      } else {
        px[3] = (uint8_t)mx; // 不透明度を引き上げる
      }
    }
  }
  return true;
}

} // namespace

void register_channel(mu::ABIContext* abi) {
  fx::add(abi, 0x20020, "チャンネルミキサー", "出力の各色を入力RGBの加重和で作る",
          {fx::num("rr", "赤←赤(%)", 50, -200, 200), fx::num("rg", "赤←緑(%)", 0, -200, 200), fx::num("rb", "赤←青(%)", 50, -200, 200), fx::num("rc", "赤の定数(%)", 0, -100, 100), fx::num("gr", "緑←赤(%)", 0, -200, 200), fx::num("gg", "緑←緑(%)", 100, -200, 200),
           fx::num("gb", "緑←青(%)", 0, -200, 200), fx::num("gc", "緑の定数(%)", 0, -100, 100), fx::num("br", "青←赤(%)", 40, -200, 200), fx::num("bg", "青←緑(%)", 0, -200, 200), fx::num("bb", "青←青(%)", 60, -200, 200), fx::num("bc", "青の定数(%)", 0, -100, 100),
           fx::check("monochrome", "モノクロ(赤の行を使う)", false)},
          &proc_mixer);
  const char* src = "赤|緑|青|アルファ|輝度|最大|0";
  fx::add(abi, 0x20021, "チャンネル入れ替え", "RGBAの割り当てを並べ替える", {fx::choice("r_from", "赤の入力", 2, src), fx::choice("g_from", "緑の入力", 0, src), fx::choice("b_from", "青の入力", 1, src), fx::choice("a_from", "アルファの入力", 3, src)}, &proc_swap);
  fx::add(abi, 0x20022, "カラーオフセット", "チャンネルごとに値を加算して循環させる", {fx::num("offset_r", "赤", 90, -255, 255), fx::num("offset_g", "緑", 0, -255, 255), fx::num("offset_b", "青", -60, -255, 255), fx::choice("overflow", "はみ出し", 0, "循環|折り返し|切り詰め")}, &proc_offset);
  fx::add(abi, 0x20023, "色オーバーフロー修正", "不透明度を超えた色成分を整える", {fx::choice("mode", "方式", 0, "切り詰め|色相を保って縮小|不透明度を上げる")}, &proc_overflow);
}
