// ノイズ・流体風の模様
#include "gen_common.hpp"

namespace gen {
namespace {

float evo(const Prop& p, const FilterInData* f, float def_speed) { return get(p, "evolution", 0) + fx::time_sec(f) * get(p, "speed", def_speed); }

bool noise_layer(FilterInData* f, const Prop& p, bool turbulent) {
  const cv::Mat m   = fx::view(f->img);
  const float scale = std::max(2.0f, get(p, "scale", 160)), z = evo(p, f, 1);
  const int oct        = std::max(1, std::min(8, (int)get(p, turbulent ? "octaves" : "complexity", 5)));
  const float contrast = get(p, "contrast", turbulent ? 160 : 180) / 100.0f, bright = get(p, "brightness", 0) / 100.0f;
  const Col c1 = col(p, "color1", 0, 0, 0), c2 = col(p, "color2", 255, 255, 255);
  const int seed = (int)get(p, "seed", 0);
  auto layer     = shade_scaled(m.cols, m.rows, scale > 12 ? 2 : 1, [&](int x, int y) {
    float n = fbm(x / scale, y / scale, z, oct, 0.55f, seed, turbulent);
    if(turbulent) n *= 1.6f;
    return px(mix(c1, c2, clamp01((n - (turbulent ? 0.4f : 0.5f)) * contrast + 0.5f + bright)));
  });
  return finish(f, layer, p, kInside);
}
bool proc_fractal_noise(void*, FilterInData* f, const Prop& p) { return noise_layer(f, p, false); }
bool proc_turbulent(void*, FilterInData* f, const Prop& p) { return noise_layer(f, p, true); }

bool proc_plasma(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m   = fx::view(f->img);
  const float scale = std::max(4.0f, get(p, "scale", 200)), t = fx::time_sec(f) * get(p, "speed", 1) * 2;
  const int palette = fx::get_choice(p, "palette", 0);
  auto color_of     = [&](float v) -> Col { // v: 0..1
    switch(palette) {
      case 1: return {255 * clamp01(v * 3), 255 * clamp01(v * 3 - 1), 255 * clamp01(v * 3 - 2), 1}; // 炎
      case 2: return mix(Col{0, 20, 90, 1}, Col{120, 240, 255, 1}, v);                              // 海
      case 3: return mix(col(p, "color1", 40, 0, 90), col(p, "color2", 255, 120, 60), v);           // 2色
      default: return hsv(v, 0.85f, 1);
    }
  };
  Col lut[256];
  for(int i = 0; i < 256; i++) lut[i] = color_of(i / 255.0f);
  auto layer = shade_scaled(m.cols, m.rows, 2, [&](int x, int y) {
    const float u = (x - m.cols * 0.5f) / scale * 3, v = (y - m.rows * 0.5f) / scale * 3;
    float s = std::sin(u + t) + std::sin(v * 0.8f - t * 0.7f) + std::sin((u + v) * 0.6f + t * 0.5f) + std::sin(std::hypot(u + std::sin(t * 0.3f), v + std::cos(t * 0.4f)) * 1.5f - t);
    return px(lut[(int)(clamp01(s / 8 + 0.5f) * 255)]);
  });
  return finish(f, layer, p, kInside);
}

bool proc_cell(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m  = fx::view(f->img);
  const float size = std::max(4.0f, get(p, "size", 90)), z = evo(p, f, 0.5f), contrast = get(p, "contrast", 100) / 100.0f;
  const int type = fx::get_choice(p, "type", 0), seed = (int)get(p, "seed", 0);
  const Col c1 = col(p, "color1", 10, 20, 50), c2 = col(p, "color2", 200, 240, 255);
  auto layer = shade_scaled(m.cols, m.rows, size > 16 ? 2 : 1, [&](int x, int y) {
    const float u = x / size, v = y / size;
    const int ix = (int)std::floor(u), iy = (int)std::floor(v);
    float d1 = 9, d2 = 9, id = 0;
    for(int j = -1; j <= 1; j++)
      for(int i = -1; i <= 1; i++) {
        const int cx = ix + i, cy = iy + j;
        const float a  = fx::hash01(cx, cy, seed) * 2 * kPi + z * (0.5f + fx::hash01(cx, cy, seed + 1));
        const float dx = cx + 0.5f + 0.4f * std::cos(a) - u, dy = cy + 0.5f + 0.4f * std::sin(a * 1.3f) - v;
        const float d = dx * dx + dy * dy;
        if(d < d1)
          d2 = d1, d1 = d, id = fx::hash01(cx, cy, seed + 2);
        else if(d < d2)
          d2 = d;
      }
    d1 = std::sqrt(d1), d2 = std::sqrt(d2);
    float n = d1;                                       // 泡
    if(type == 1) n = 1 - smooth(0.0f, 0.12f, d2 - d1); // 細胞の境界
    if(type == 2) n = id;                               // 区画
    if(type == 3) n = 1 - d1 * 1.4f;                    // 光の玉
    if(type == 4) n = (d2 - d1);                        // 結晶
    return px(mix(c1, c2, clamp01((n - 0.5f) * contrast + 0.5f)));
  });
  return finish(f, layer, p, kInside);
}

bool proc_clouds(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m   = fx::view(f->img);
  const float scale = std::max(8.0f, get(p, "scale", 260)), t = fx::time_sec(f) * get(p, "speed", 1);
  const float amount = clamp01(get(p, "amount", 55) / 100.0f), soft = std::max(0.02f, get(p, "softness", 25) / 100.0f);
  const Col c = col(p, "color", 255, 255, 255), shadow = col(p, "shadow", 150, 165, 195);
  const float th = mix(0.75f, 0.25f, amount);
  auto layer     = shade_scaled(m.cols, m.rows, 2, [&](int x, int y) {
    const float u = x / scale + t * 0.25f, v = y / scale * 1.6f;
    const float n = fbm(u, v, t * 0.1f, 6, 0.55f, 11);
    const float d = smooth(th - soft * 0.5f, th + soft * 0.5f, n);
    if(d <= 0) return cv::Vec4b(0, 0, 0, 0);
    const float shade_v = smooth(th, th + 0.25f, fbm(u + 0.05f, v - 0.12f, t * 0.1f, 4, 0.55f, 11));
    return px(mix(c, shadow, shade_v * 0.8f), d);
  });
  return finish(f, layer, p, kNormal);
}

bool proc_water(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m   = fx::view(f->img);
  const float scale = std::max(8.0f, get(p, "scale", 120)), t = fx::time_sec(f) * get(p, "speed", 1);
  const float light = get(p, "light", 100) / 100.0f;
  const Col deep = col(p, "color1", 8, 60, 120), bright = col(p, "color2", 190, 245, 255);
  auto layer = shade_scaled(m.cols, m.rows, 2, [&](int x, int y) {
    float u = x / scale, v = y / scale;
    u += 0.9f * (vnoise(u * 0.7f, v * 0.7f, t * 0.6f, 3) - 0.5f);
    v += 0.9f * (vnoise(u * 0.7f, v * 0.7f, t * 0.6f, 4) - 0.5f);
    const float a = 1 - std::fabs(vnoise(u, v, t * 0.8f, 5) * 2 - 1), b = 1 - std::fabs(vnoise(u * 1.7f, v * 1.7f, t * 1.1f, 6) * 2 - 1);
    const float caustic = std::pow(a, 6) * 0.8f + std::pow(b, 8) * 0.5f;
    const float base    = vnoise(u * 0.35f, v * 0.35f, t * 0.3f, 7) * 0.4f;
    return px(mix(deep, bright, clamp01(base + caustic * light)));
  });
  return finish(f, layer, p, kInside);
}

bool proc_aurora(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const float t = fx::time_sec(f) * get(p, "speed", 1), amp = get(p, "amplitude", 100) / 100.0f, bands = std::max(0.2f, get(p, "bands", 2));
  const Col c[3] = {col(p, "color1", 20, 10, 80), col(p, "color2", 20, 220, 170), col(p, "color3", 230, 70, 200)};
  auto layer     = shade_scaled(m.cols, m.rows, 2, [&](int x, int y) {
    const float u = (float)x / m.cols, v = (float)y / m.rows;
    float w       = v + amp * (0.16f * std::sin(u * 5.0f + t) + 0.09f * std::sin(u * 11.0f - t * 1.3f) + 0.05f * std::sin((u + v) * 17 + t * 0.7f));
    const float s = fract(w * bands + t * 0.08f) * 3;
    const int i   = std::min(2, (int)s);
    return px(mix(c[i], c[(i + 1) % 3], smooth(0, 1, s - i)));
  });
  return finish(f, layer, p, kInside);
}

} // namespace

void reg_noise(mu::ABIContext* abi) {
  fx::add(abi, 0x26000, "フラクタルノイズ", "雲や煙の元になる多重ノイズ",
          {fx::num("scale", "大きさ", 160, 2, 2000), fx::num("complexity", "複雑さ", 5, 1, 8, 0.1f), fx::num("evolution", "展開", 0, -1000, 1000, 0.05f), fx::num("speed", "速度", 1, -20, 20, 0.05f), fx::num("contrast", "コントラスト", 180, 0, 600), fx::num("brightness", "明るさ", 0, -100, 100),
           fx::color("color1", "暗部の色", 0, 0, 0), fx::color("color2", "明部の色", 255, 255, 255), fx::num("seed", "乱数の種", 0, 0, 9999), mode_param(kInside), opacity_param()},
          &proc_fractal_noise);
  fx::add(abi, 0x26001, "タービュレントノイズ", "絶対値を重ねた乱流模様",
          {fx::num("scale", "大きさ", 180, 2, 2000), fx::num("octaves", "重ね数", 5, 1, 8, 0.1f), fx::num("evolution", "展開", 0, -1000, 1000, 0.05f), fx::num("speed", "速度", 1, -20, 20, 0.05f), fx::num("contrast", "コントラスト", 160, 0, 600), fx::num("brightness", "明るさ", 0, -100, 100),
           fx::color("color1", "暗部の色", 30, 5, 0), fx::color("color2", "明部の色", 255, 210, 130), fx::num("seed", "乱数の種", 0, 0, 9999), mode_param(kInside), opacity_param()},
          &proc_turbulent);
  fx::add(abi, 0x26002, "プラズマ", "色がうねる干渉模様",
          {fx::num("speed", "速度", 1, -20, 20, 0.05f), fx::num("scale", "大きさ", 200, 4, 2000), fx::choice("palette", "配色", 0, "虹|炎|海|2色"), fx::color("color1", "色1(2色時)", 40, 0, 90), fx::color("color2", "色2(2色時)", 255, 120, 60), mode_param(kInside), opacity_param()}, &proc_plasma);
  fx::add(abi, 0x26003, "セルパターン", "細胞状・泡状の模様",
          {fx::choice("type", "種類", 1, "泡|細胞の境界|区画|光の玉|結晶"), fx::num("size", "大きさ", 90, 4, 1000), fx::num("evolution", "展開", 0, -1000, 1000, 0.05f), fx::num("speed", "速度", 0.5f, -20, 20, 0.05f), fx::num("contrast", "コントラスト", 100, 0, 600),
           fx::color("color1", "色1", 10, 20, 50), fx::color("color2", "色2", 200, 240, 255), fx::num("seed", "乱数の種", 0, 0, 9999), mode_param(kInside), opacity_param()},
          &proc_cell);
  fx::add(abi, 0x26004, "雲", "流れる雲を重ねる",
          {fx::num("amount", "雲の量", 55, 0, 100), fx::num("scale", "大きさ", 260, 8, 2000), fx::num("speed", "速度", 1, -20, 20, 0.05f), fx::num("softness", "柔らかさ", 25, 0, 100), fx::color("color", "雲の色", 255, 255, 255), fx::color("shadow", "影の色", 150, 165, 195), mode_param(kNormal),
           opacity_param()},
          &proc_clouds);
  fx::add(abi, 0x26005, "水面", "流れる水面の反射模様",
          {fx::num("scale", "大きさ", 120, 8, 1000), fx::num("speed", "速度", 1, -20, 20, 0.05f), fx::num("light", "反射の強さ", 100, 0, 300), fx::color("color1", "水の色", 8, 60, 120), fx::color("color2", "光の色", 190, 245, 255), mode_param(kInside), opacity_param()}, &proc_water);
  fx::add(abi, 0x26006, "波打つ色面", "正弦波で歪んだ色の帯",
          {fx::num("speed", "速度", 1, -20, 20, 0.05f), fx::num("amplitude", "波の大きさ", 100, 0, 500), fx::num("bands", "帯の数", 1.5f, 0.2f, 20, 0.05f), fx::color("color1", "色1", 20, 10, 80), fx::color("color2", "色2", 20, 220, 170), fx::color("color3", "色3", 230, 70, 200), mode_param(kInside),
           opacity_param()},
          &proc_aurora);
}

} // namespace gen
