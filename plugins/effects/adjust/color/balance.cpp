// 色味(カラーバランス)の調整
#include "color_util.hpp"

namespace {
using namespace color;

// 色温度(K)の黒体の色を近似する(Tanner Hellandの公開している近似式)
Rgb kelvin_rgb(float k) {
  const float t = std::clamp(k, 1000.0f, 40000.0f) / 100.0f;
  Rgb c;
  c.r = t <= 66 ? 255 : 329.698727446f * std::pow(t - 60, -0.1332047592f);
  c.g = t <= 66 ? 99.4708025861f * std::log(t) - 161.1195681661f : 288.1221695283f * std::pow(t - 60, -0.0755148492f);
  c.b = t >= 66 ? 255 : (t <= 19 ? 0 : 138.5177312231f * std::log(t - 10) - 305.0447927307f);
  return {clamp01(c.r / 255), clamp01(c.g / 255), clamp01(c.b / 255)};
}

bool proc_white_balance(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float temp = fx::get(p, "temperature", 4500);
  const float tint = fx::get(p, "tint", 0) / 100.0f;
  const bool keep  = fx::get_check(p, "keep_luma", true);
  const Rgb ref = kelvin_rgb(6500), c = kelvin_rgb(temp);
  Rgb gain{c.r / ref.r, c.g / ref.g * (1.0f - 0.3f * tint), c.b / std::max(ref.b, 1e-3f)};
  if(keep) {
    const float l = std::max(luma(gain), 1e-3f);
    for(int i = 0; i < 3; i++) gain[i] /= l;
  }
  apply_lut(f->img, make_lut([&](float v, int ch) { return v * gain[ch]; }));
  return true;
}

// 輝度の帯域(シャドウ/中間/ハイライト)の重み
void zone_weights(float l, float w[3]) {
  w[0] = 1.0f - smooth(0.0f, 0.55f, l);
  w[2] = smooth(0.45f, 1.0f, l);
  w[1] = clamp01(1.0f - w[0] - w[2]);
}

bool proc_color_balance3(void*, mu::FilterInData* f, const cutil::Prop& p) {
  static const char* names[3][3] = {{"shadow_r", "shadow_g", "shadow_b"}, {"mid_r", "mid_g", "mid_b"}, {"high_r", "high_g", "high_b"}};
  static const float defs[3][3]  = {{-10, 0, 30}, {0, 0, 0}, {30, 5, -20}};
  float v[3][3];
  for(int z = 0; z < 3; z++)
    for(int c = 0; c < 3; c++) v[z][c] = fx::get(p, names[z][c], defs[z][c]) / 100.0f;
  const bool keep = fx::get_check(p, "keep_luma", true);
  map_rgb(f->img, [&](Rgb c, int, int) {
    const float l = luma(c);
    float w[3];
    zone_weights(l, w);
    Rgb o = c;
    for(int i = 0; i < 3; i++) o[i] = clamp01(c[i] + 0.5f * (w[0] * v[0][i] + w[1] * v[1][i] + w[2] * v[2][i]));
    if(keep) {
      const float d = l - luma(o);
      for(int i = 0; i < 3; i++) o[i] += d;
    }
    return o;
  });
  return true;
}

bool proc_lgg(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const Rgb lift  = to_rgb(fx::get_color(p, "lift", {108, 128, 160, 255}));
  const Rgb gamma = to_rgb(fx::get_color(p, "gamma", {128, 128, 128, 255}));
  const Rgb gain  = to_rgb(fx::get_color(p, "gain", {150, 132, 112, 255}));
  const float lm  = fx::get(p, "lift_master", 0) / 100.0f;
  const float gm  = std::max(0.01f, fx::get(p, "gamma_master", 100) / 100.0f);
  const float km  = fx::get(p, "gain_master", 100) / 100.0f;
  const float mid = 128.0f / 255.0f; // 128のグレーが無変化
  apply_lut(f->img, make_lut([&](float v, int c) {
              const float l = (lift[c] - mid) * 0.5f + lm;
              const float g = std::max(0.05f, gm * (1.0f + (gamma[c] - mid) * 1.5f));
              const float k = km * (1.0f + (gain[c] - mid));
              return std::pow(clamp01(v * k + l * (1.0f - v)), 1.0f / g);
            }));
  return true;
}

bool proc_photo_filter(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const Rgb tint      = to_rgb(fx::get_color(p, "color", {236, 138, 0, 255}));
  const float density = fx::get(p, "density", 45) / 100.0f;
  const bool keep     = fx::get_check(p, "keep_luma", true);
  map_rgb(f->img, [&](Rgb c, int, int) {
    Rgb o{c.r * blend(1, tint.r, density), c.g * blend(1, tint.g, density), c.b * blend(1, tint.b, density)};
    if(keep) {
      const float d = luma(c) - luma(o);
      for(int i = 0; i < 3; i++) o[i] += d;
    }
    return o;
  });
  return true;
}

// Lab空間で色の平均(と指定すれば明るさ)を目標色へ寄せる
bool proc_color_transfer(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const fx::Vec4b target = fx::get_color(p, "color", {40, 150, 170, 255});
  const float strength   = fx::get(p, "strength", 80) / 100.0f;
  const float spread     = fx::get(p, "spread", 100) / 100.0f;
  const bool keep        = fx::get_check(p, "keep_luma", true);
  cv::Mat m              = fx::view(f->img), rgb, lab, alpha, tlab;
  cv::cvtColor(m, rgb, cv::COLOR_RGBA2RGB);
  cv::cvtColor(rgb, lab, cv::COLOR_RGB2Lab);
  cv::extractChannel(m, alpha, 3);
  if(cv::countNonZero(alpha) == 0) return true;
  const cv::Scalar mean = cv::mean(lab, alpha);
  cv::cvtColor(cv::Mat(1, 1, CV_8UC3, cv::Scalar(target[0], target[1], target[2])), tlab, cv::COLOR_RGB2Lab);
  const cv::Vec3b t = tlab.at<cv::Vec3b>(0, 0);
  cv::Mat lut(1, 256, CV_8UC3);
  for(int i = 0; i < 256; i++)
    for(int c = 0; c < 3; c++) {
      float v = (float)i;
      if(c > 0 || !keep) v = (float)((i - mean[c]) * (c > 0 ? spread : 1.0f) + blend((float)mean[c], (float)t[c], strength));
      lut.at<cv::Vec3b>(0, i)[c] = cv::saturate_cast<uint8_t>(v);
    }
  cv::LUT(lab, lut, lab);
  cv::cvtColor(lab, rgb, cv::COLOR_Lab2RGB);
  const int from_to[] = {0, 0, 1, 1, 2, 2};
  cv::mixChannels(&rgb, 1, &m, 1, from_to, 3);
  return true;
}

} // namespace

void register_balance(mu::ABIContext* abi) {
  fx::add(abi, 0x20010, "ホワイトバランス", "色温度と色かぶりを補正", {fx::num("temperature", "色温度(K)", 4500, 1500, 20000, 20), fx::num("tint", "色かぶり(緑-/赤紫+)", 0, -100, 100), fx::check("keep_luma", "明るさを保つ", true)}, &proc_white_balance);
  fx::add(abi, 0x20011, "3階調カラーバランス", "シャドウ/中間/ハイライトごとに色を寄せる",
          {fx::num("shadow_r", "シャドウ 赤", -10, -100, 100), fx::num("shadow_g", "シャドウ 緑", 0, -100, 100), fx::num("shadow_b", "シャドウ 青", 30, -100, 100), fx::num("mid_r", "中間 赤", 0, -100, 100), fx::num("mid_g", "中間 緑", 0, -100, 100), fx::num("mid_b", "中間 青", 0, -100, 100),
           fx::num("high_r", "ハイライト 赤", 30, -100, 100), fx::num("high_g", "ハイライト 緑", 5, -100, 100), fx::num("high_b", "ハイライト 青", -20, -100, 100), fx::check("keep_luma", "明るさを保つ", true)},
          &proc_color_balance3);
  fx::add(
    abi, 0x20012, "リフト・ガンマ・ゲイン", "暗部・中間・明部の3ウェイ色補正(灰色が無変化)",
    {fx::color("lift", "リフト色", 108, 128, 160), fx::num("lift_master", "リフト量", 0, -100, 100), fx::color("gamma", "ガンマ色", 128, 128, 128), fx::num("gamma_master", "ガンマ量(%)", 100, 10, 400), fx::color("gain", "ゲイン色", 150, 132, 112), fx::num("gain_master", "ゲイン量(%)", 100, 0, 400)},
    &proc_lgg);
  fx::add(abi, 0x20013, "フォトフィルター", "色付きレンズフィルタを通した色味にする", {fx::color("color", "フィルター色", 236, 138, 0), fx::num("density", "濃度(%)", 45, 0, 100), fx::check("keep_luma", "明るさを保つ", true)}, &proc_photo_filter);
  fx::add(abi, 0x20014, "色調転写", "全体の色味を指定色に寄せる", {fx::color("color", "目標色", 40, 150, 170), fx::num("strength", "強さ(%)", 80, 0, 100), fx::num("spread", "色の幅(%)", 100, 0, 300), fx::check("keep_luma", "明るさを保つ", true)}, &proc_color_transfer);
}
