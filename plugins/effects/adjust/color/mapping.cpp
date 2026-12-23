// 輝度や色相を別の配色へ写像する
#include "color_util.hpp"

namespace {
using namespace color;

// 輝度tをmap(t)の色に置き換え、mix(0..1)で元の色と混ぜる
template <typename F> void map_luma(fx::Image* img, float mix, F map) {
  map_rgb(img, [&](Rgb c, int, int) { return blend(c, map(clamp01(luma(c))), mix); });
}

void map_ramp(fx::Image* img, const Ramp& ramp, float mix) {
  map_luma(img, mix, [&](float t) { return sample(ramp, t); });
}

bool proc_tritone(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float mid = std::clamp(fx::get(p, "midpoint", 50) / 100.0f, 0.01f, 0.99f);
  const Ramp ramp = make_ramp(std::vector<Stop>{{0, to_rgb(fx::get_color(p, "shadow", {25, 20, 80, 255}))}, {mid, to_rgb(fx::get_color(p, "mid", {220, 70, 90, 255}))}, {1, to_rgb(fx::get_color(p, "highlight", {255, 235, 180, 255}))}});
  map_ramp(f->img, ramp, fx::get(p, "mix", 100) / 100.0f);
  return true;
}

bool proc_duotone(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const Ramp ramp      = make_ramp({to_rgb(fx::get_color(p, "dark", {30, 20, 90, 255})), to_rgb(fx::get_color(p, "light", {60, 240, 180, 255}))});
  const float contrast = fx::get(p, "contrast", 130) / 100.0f;
  map_luma(f->img, fx::get(p, "mix", 100) / 100.0f, [&](float t) { return sample(ramp, (t - 0.5f) * contrast + 0.5f); });
  return true;
}

bool proc_gradient_map(void*, mu::FilterInData* f, const cutil::Prop& p) {
  static const char* cn[5]     = {"color0", "color1", "color2", "color3", "color4"};
  static const fx::Vec4b cd[5] = {{10, 10, 40, 255}, {100, 30, 130, 255}, {230, 70, 90, 255}, {250, 180, 60, 255}, {255, 250, 220, 255}};
  const int count              = std::clamp(fx::get_choice(p, "count", 3), 0, 3) + 2;
  const int space              = fx::get_choice(p, "space", 0);
  std::vector<Rgb> cols;
  for(int i = 0; i < count; i++) cols.push_back(to_rgb(fx::get_color(p, cn[i], cd[i])));
  Ramp ramp;
  for(int i = 0; i < 256; i++) {
    const float x = i / 255.0f * (count - 1);
    const int k   = std::min((int)x, count - 2);
    const float t = x - k;
    const Rgb a = cols[k], b = cols[k + 1];
    if(space == 1) { // HSV(色相は近い回り)
      float ha, sa, va, hb, sb, vb;
      rgb_to_hsv(a, ha, sa, va);
      rgb_to_hsv(b, hb, sb, vb);
      if(sa <= 0) ha = hb;
      if(sb <= 0) hb = ha;
      float dh = hb - ha;
      dh -= std::round(dh);
      ramp[i] = hsv_to_rgb(ha + dh * t, blend(sa, sb, t), blend(va, vb, t));
    } else if(space == 2) { // リニア
      for(int c = 0; c < 3; c++) ramp[i][c] = linear_to_srgb(blend(srgb_to_linear(a[c]), srgb_to_linear(b[c]), t));
    } else {
      ramp[i] = blend(a, b, t);
    }
  }
  const bool reverse = fx::get_check(p, "reverse", false);
  map_luma(f->img, fx::get(p, "mix", 100) / 100.0f, [&](float t) { return sample(ramp, reverse ? 1 - t : t); });
  return true;
}

bool proc_colorama(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int source   = fx::get_choice(p, "source", 0);
  const int palette  = fx::get_choice(p, "palette", 0);
  const float cycles = fx::get(p, "cycles", 2);
  const float phase  = fx::get(p, "phase", 0) / 360.0f + fx::get(p, "speed", 0.25f) * fx::time_sec(f);
  const float mix    = fx::get(p, "mix", 100) / 100.0f;
  Ramp ramp; // 両端が同じ色になる循環パレット
  switch(palette) {
    case 1: ramp = make_ramp({{0.05f, 0, 0.2f}, {0.9f, 0.1f, 0.1f}, {1, 0.85f, 0.1f}, {0.05f, 0, 0.2f}}); break;     // 炎
    case 2: ramp = make_ramp({{0, 0.05f, 0.2f}, {0, 0.5f, 0.8f}, {0.8f, 1, 1}, {0, 0.05f, 0.2f}}); break;            // 海
    case 3: ramp = make_ramp({{1, 0.2f, 0.6f}, {0.1f, 0.9f, 1}, {1, 0.95f, 0.2f}, {1, 0.2f, 0.6f}}); break;          // ネオン
    case 4: ramp = make_ramp({{0, 0, 0}, {1, 1, 1}, {0, 0, 0}}); break;                                              // 白黒
    default: ramp = make_ramp({{1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 1, 1}, {0, 0, 1}, {1, 0, 1}, {1, 0, 0}}); break; // 虹
  }
  map_rgb(f->img, [&](Rgb c, int, int) {
    float h, s, v;
    rgb_to_hsv(c, h, s, v);
    const float t = (source == 1 ? h : luma(c)) * cycles + phase;
    return blend(c, sample(ramp, t - std::floor(t)), mix);
  });
  return true;
}

bool proc_false_color(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int preset = fx::get_choice(p, "preset", 0);
  Ramp ramp;
  switch(preset) {
    case 1: ramp = make_ramp({{0, 0, 0.02f}, {0.26f, 0.04f, 0.41f}, {0.58f, 0.15f, 0.40f}, {0.87f, 0.32f, 0.23f}, {0.99f, 0.65f, 0.04f}, {0.99f, 1, 0.64f}}); break; // inferno風
    case 2: ramp = make_ramp({{0.27f, 0, 0.33f}, {0.23f, 0.32f, 0.55f}, {0.13f, 0.57f, 0.55f}, {0.37f, 0.79f, 0.38f}, {0.99f, 0.91f, 0.14f}}); break;                // viridis風
    case 3:                                                                                                                                                          // 露出確認用の段階表示
      ramp = make_ramp(std::vector<Stop>{{0, {0.4f, 0, 0.6f}},
                                         {0.08f, {0.4f, 0, 0.6f}},
                                         {0.081f, {0, 0.3f, 0.9f}},
                                         {0.2f, {0, 0.3f, 0.9f}},
                                         {0.201f, {0.35f, 0.35f, 0.35f}},
                                         {0.42f, {0.45f, 0.45f, 0.45f}},
                                         {0.421f, {0.2f, 0.75f, 0.25f}},
                                         {0.52f, {0.2f, 0.75f, 0.25f}},
                                         {0.521f, {0.6f, 0.6f, 0.6f}},
                                         {0.7f, {0.7f, 0.7f, 0.7f}},
                                         {0.701f, {1, 0.9f, 0}},
                                         {0.92f, {1, 0.9f, 0}},
                                         {0.921f, {1, 0.1f, 0}},
                                         {1, {1, 0.1f, 0}}});
      break;
    default: ramp = make_ramp({{0, 0, 0.5f}, {0, 0, 1}, {0, 1, 1}, {1, 1, 0}, {1, 0, 0}, {0.5f, 0, 0}}); break; // jet
  }
  const bool invert = fx::get_check(p, "invert", false);
  map_luma(f->img, fx::get(p, "mix", 100) / 100.0f, [&](float t) { return sample(ramp, invert ? 1 - t : t); });
  return true;
}

bool proc_thermal(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int palette = fx::get_choice(p, "palette", 0);
  const float blur  = std::max(0.0f, fx::get(p, "blur", 4));
  const float mix   = fx::get(p, "mix", 100) / 100.0f;
  Ramp ramp;
  switch(palette) {
    case 1: ramp = make_ramp({{0, 0, 0}, {0.6f, 0, 0}, {1, 0.45f, 0}, {1, 0.9f, 0.2f}, {1, 1, 1}}); break; // 鉄
    case 2: ramp = make_ramp({{0, 0, 0}, {1, 1, 1}}); break;                                               // 白熱
    default: ramp = make_ramp({{0, 0, 0.15f}, {0.2f, 0, 0.7f}, {0.8f, 0, 0.65f}, {1, 0.3f, 0}, {1, 0.85f, 0}, {1, 1, 0.9f}}); break;
  }
  // 熱画像らしく輝度を少しぼかしてから配色する
  cv::Mat gray;
  cv::cvtColor(fx::view(f->img), gray, cv::COLOR_RGBA2GRAY);
  if(blur > 0) cv::GaussianBlur(gray, gray, {}, blur);
  map_rgb(f->img, [&](Rgb c, int x, int y) { return blend(c, ramp[gray.at<uint8_t>(y, x)], mix); });
  return true;
}

} // namespace

void register_mapping(mu::ABIContext* abi) {
  fx::add(abi, 0x20040, "トライトーン", "暗部・中間・明部を3色に置き換える", {fx::color("shadow", "暗部", 25, 20, 80), fx::color("mid", "中間", 220, 70, 90), fx::color("highlight", "明部", 255, 235, 180), fx::num("midpoint", "中間の位置(%)", 50, 1, 99), fx::num("mix", "適用量(%)", 100, 0, 100)},
          &proc_tritone);
  fx::add(abi, 0x20041, "デュオトーン", "輝度を2色の間に割り当てる", {fx::color("dark", "暗い色", 30, 20, 90), fx::color("light", "明るい色", 60, 240, 180), fx::num("contrast", "コントラスト(%)", 130, 0, 400), fx::num("mix", "適用量(%)", 100, 0, 100)}, &proc_duotone);
  fx::add(abi, 0x20042, "グラデーションマップ", "輝度を多色グラデーションに写像",
          {fx::choice("count", "色の数", 3, "2色|3色|4色|5色"), fx::color("color0", "色1(暗)", 10, 10, 40), fx::color("color1", "色2", 100, 30, 130), fx::color("color2", "色3", 230, 70, 90), fx::color("color3", "色4", 250, 180, 60), fx::color("color4", "色5", 255, 250, 220),
           fx::choice("space", "補間", 0, "RGB|HSV|リニア"), fx::check("reverse", "反転", false), fx::num("mix", "適用量(%)", 100, 0, 100)},
          &proc_gradient_map);
  fx::add(abi, 0x20043, "カラーサイクル", "輝度や色相を循環パレットに割り当てて回す",
          {fx::choice("source", "入力", 0, "輝度|色相"), fx::choice("palette", "パレット", 0, "虹|炎|海|ネオン|白黒"), fx::num("cycles", "繰り返し回数", 2, 0, 20, 0.05f), fx::num("phase", "位相", 0, -360, 360), fx::num("speed", "回転速度(周/秒)", 0.25f, -5, 5, 0.01f),
           fx::num("mix", "適用量(%)", 100, 0, 100)},
          &proc_colorama);
  fx::add(abi, 0x20044, "擬似カラー", "輝度をカラーマップに変換", {fx::choice("preset", "配色", 0, "Jet|Inferno風|Viridis風|露出確認"), fx::check("invert", "反転", false), fx::num("mix", "適用量(%)", 100, 0, 100)}, &proc_false_color);
  fx::add(abi, 0x20045, "サーモグラフィ風", "輝度を熱画像の配色にする", {fx::choice("palette", "配色", 0, "虹|鉄|白熱"), fx::num("blur", "ぼかし", 4, 0, 50, 0.2f), fx::num("mix", "適用量(%)", 100, 0, 100)}, &proc_thermal);
}
