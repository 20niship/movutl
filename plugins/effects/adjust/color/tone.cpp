// 階調(トーン)の調整
#include "color_util.hpp"

namespace {
using namespace color;

bool proc_levels(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float ib = fx::get(p, "in_black", 30) / 255.0f, iw = fx::get(p, "in_white", 220) / 255.0f;
  const float inv_gamma = 1.0f / std::max(0.01f, fx::get(p, "gamma", 1.2f));
  const float ob = fx::get(p, "out_black", 0) / 255.0f, ow = fx::get(p, "out_white", 255) / 255.0f;
  const float range = std::max(iw - ib, 1.0f / 255.0f);
  apply_lut(f->img, make_lut([&](float v, int) { return blend(ob, ow, std::pow(clamp01((v - ib) / range), inv_gamma)); }));
  return true;
}

// 単調性を保つ3次補間(Fritsch-Carlson)。制御点は等間隔
struct Curve {
  static constexpr int N = 5;
  float y[N], m[N];
  explicit Curve(const std::array<float, N>& v) {
    float d[N - 1];
    for(int i = 0; i < N; i++) y[i] = v[i];
    for(int i = 0; i < N - 1; i++) d[i] = (y[i + 1] - y[i]) * (N - 1);
    m[0]     = d[0];
    m[N - 1] = d[N - 2];
    for(int i = 1; i < N - 1; i++) m[i] = d[i - 1] * d[i] <= 0 ? 0 : 2 * d[i - 1] * d[i] / (d[i - 1] + d[i]);
  }
  float operator()(float x) const {
    const float s = clamp01(x) * (N - 1);
    const int i   = std::min((int)s, N - 2);
    const float t = s - i, h = 1.0f / (N - 1), t2 = t * t, t3 = t2 * t;
    return clamp01((2 * t3 - 3 * t2 + 1) * y[i] + (t3 - 2 * t2 + t) * h * m[i] + (-2 * t3 + 3 * t2) * y[i + 1] + (t3 - t2) * h * m[i + 1]);
  }
};

bool proc_curves(void*, mu::FilterInData* f, const cutil::Prop& p) {
  auto pt = [&](const char* name, float def) { return fx::get(p, name, def) / 100.0f; };
  const Curve master({pt("m0", 0), pt("m1", 15), pt("m2", 50), pt("m3", 85), pt("m4", 100)});
  auto channel       = [&](const char* s, const char* mid, const char* h) { return Curve({0.0f, pt(s, 25), pt(mid, 50), pt(h, 75), 1.0f}); };
  const Curve rgb[3] = {channel("r1", "r2", "r3"), channel("g1", "g2", "g3"), channel("b1", "b2", "b3")};
  apply_lut(f->img, make_lut([&](float v, int c) { return rgb[c](master(v)); }));
  return true;
}

bool proc_exposure(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float gain      = std::pow(2.0f, fx::get(p, "ev", 1.0f));
  const float offset    = fx::get(p, "offset", 0) / 100.0f;
  const float inv_gamma = 1.0f / std::max(0.01f, fx::get(p, "gamma", 1.0f));
  apply_lut(f->img, make_lut([&](float v, int) { return linear_to_srgb(std::pow(clamp01(srgb_to_linear(v) * gain + offset), inv_gamma)); }));
  return true;
}

bool proc_gamma(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float all     = fx::get(p, "gamma", 1.6f);
  const float each[3] = {fx::get(p, "gamma_r", 1), fx::get(p, "gamma_g", 1), fx::get(p, "gamma_b", 1)};
  apply_lut(f->img, make_lut([&](float v, int c) { return std::pow(v, 1.0f / std::max(0.01f, all * each[c])); }));
  return true;
}

bool proc_soft_clip(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float knee = fx::get(p, "knee", 55) / 100.0f;
  const float top  = std::max(fx::get(p, "max", 85) / 100.0f, knee);
  const float gain = fx::get(p, "gain", 110) / 100.0f;
  const float room = top - knee;
  apply_lut(f->img, make_lut([&](float v, int) {
              const float x = v * gain;
              if(x <= knee) return x;
              return room > 1e-5f ? knee + room * (1.0f - std::exp(-(x - knee) / room)) : knee;
            }));
  return true;
}

bool proc_sigmoid(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float k   = fx::get(p, "sharpness", 9);
  const float mid = fx::get(p, "midpoint", 50) / 100.0f;
  auto sig        = [&](float x) { return 1.0f / (1.0f + std::exp(-k * (x - mid))); };
  const float lo = sig(0), range = sig(1) - lo;
  apply_lut(f->img, make_lut([&](float v, int) { return std::fabs(range) > 1e-4f ? (sig(v) - lo) / range : v; }));
  return true;
}

float hable(float x) { return (x * (0.15f * x + 0.05f) + 0.004f) / (x * (0.15f * x + 0.5f) + 0.06f) - 0.02f / 0.3f; }

bool proc_tonemap(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int method        = fx::get_choice(p, "method", 2);
  const float gain        = std::pow(2.0f, fx::get(p, "exposure", 1.5f));
  const float white       = std::max(0.1f, fx::get(p, "white", 4.0f));
  const float desat       = fx::get(p, "desat", 30) / 100.0f;
  const float hable_white = hable(white);
  auto curve              = [&](float x) {
    switch(method) {
      case 0: return x / (1.0f + x);                                              // Reinhard
      case 1: return x * (1.0f + x / (white * white)) / (1.0f + x);               // 拡張Reinhard
      case 3: return x * (2.51f * x + 0.03f) / (x * (2.43f * x + 0.59f) + 0.14f); // ACES近似
      default: return hable(x) / std::max(hable_white, 1e-4f);                    // Hable
    }
  };
  std::array<float, 256> lin;
  for(int i = 0; i < 256; i++) lin[i] = srgb_to_linear(i / 255.0f) * gain;
  // 出力は sqrt で引いて暗部の精度を確保する
  std::vector<float> enc(4097);
  for(int i = 0; i <= 4096; i++) enc[i] = linear_to_srgb((i / 4096.0f) * (i / 4096.0f));
  map_rgb(f->img, [&](Rgb c, int, int) {
    Rgb v{lin[to_u8(c.r)], lin[to_u8(c.g)], lin[to_u8(c.b)]};
    const float l = luma(v);
    // 明るいほど彩度を抜く
    const float d = desat * smooth(0.5f, 2.0f, l);
    for(int i = 0; i < 3; i++) v[i] = enc[(int)(std::sqrt(clamp01(curve(blend(v[i], l, d)))) * 4096.0f)];
    return v;
  });
  return true;
}

bool proc_linearize(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int dir       = fx::get_choice(p, "direction", 0);
  const bool use_srgb = fx::get_check(p, "srgb", true);
  const float g       = std::max(0.01f, fx::get(p, "gamma", 2.2f));
  apply_lut(f->img, make_lut([&](float v, int) {
              if(dir == 0) return use_srgb ? srgb_to_linear(v) : std::pow(v, g);
              return use_srgb ? linear_to_srgb(v) : std::pow(v, 1.0f / g);
            }));
  return true;
}

bool proc_shadow_highlight(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float shadow    = fx::get(p, "shadow", 50) / 100.0f;
  const float highlight = fx::get(p, "highlight", 40) / 100.0f;
  const float radius    = std::max(0.0f, fx::get(p, "radius", 100));
  // 周囲の明るさは縮小してぼかした輝度から求める(半径が大きいほど小さくしてから、ぼかす)
  const cv::Mat src = fx::view(f->img);
  const int scale   = std::clamp((int)(radius / 6.0f), 4, 32);
  cv::Mat small, gray, local;
  cv::resize(src, small, {std::max(1, src.cols / scale), std::max(1, src.rows / scale)}, 0, 0, cv::INTER_AREA);
  cv::cvtColor(small, gray, cv::COLOR_RGBA2GRAY);
  if(radius > 0) cv::GaussianBlur(gray, gray, {}, std::max(0.1f, radius / scale));
  cv::resize(gray, local, src.size(), 0, 0, cv::INTER_LINEAR);
  map_rgb(f->img, [&](Rgb c, int x, int y) {
    const float l    = local.at<uint8_t>(y, x) / 255.0f;
    const float up   = shadow * (1.0f - smooth(0.0f, 0.6f, l));
    const float down = highlight * (1.0f - smooth(0.0f, 0.6f, 1.0f - l));
    for(int i = 0; i < 3; i++) {
      c[i] += up * c[i] * (1.0f - c[i]) * 1.5f + up * c[i] * 0.3f;
      c[i] = clamp01(c[i]);
      c[i] -= down * c[i] * (1.0f - c[i]) * 1.5f + down * c[i] * 0.2f;
    }
    return c;
  });
  return true;
}

} // namespace

void register_tone(mu::ABIContext* abi) {
  fx::add(abi, 0x20000, "レベル補正", "入力/出力の黒点・白点とガンマを調整",
          {fx::num("in_black", "入力の黒点", 30, 0, 255), fx::num("in_white", "入力の白点", 220, 0, 255), fx::num("gamma", "ガンマ", 1.2f, 0.1f, 5, 0.01f), fx::num("out_black", "出力の黒点", 0, 0, 255), fx::num("out_white", "出力の白点", 255, 0, 255)}, &proc_levels);
  fx::add(abi, 0x20001, "トーンカーブ", "RGB全体と各色の曲線で階調を変換",
          {fx::num("m0", "全体 0%", 0, 0, 100), fx::num("m1", "全体 25%", 15, 0, 100), fx::num("m2", "全体 50%", 50, 0, 100), fx::num("m3", "全体 75%", 85, 0, 100), fx::num("m4", "全体 100%", 100, 0, 100), fx::num("r1", "赤 25%", 25, 0, 100), fx::num("r2", "赤 50%", 50, 0, 100),
           fx::num("r3", "赤 75%", 75, 0, 100), fx::num("g1", "緑 25%", 25, 0, 100), fx::num("g2", "緑 50%", 50, 0, 100), fx::num("g3", "緑 75%", 75, 0, 100), fx::num("b1", "青 25%", 25, 0, 100), fx::num("b2", "青 50%", 50, 0, 100), fx::num("b3", "青 75%", 75, 0, 100)},
          &proc_curves);
  fx::add(abi, 0x20002, "露出補正", "リニア空間でEV単位の露出とオフセットを調整", {fx::num("ev", "露出(EV)", 1.0f, -8, 8, 0.02f), fx::num("offset", "オフセット(%)", 0, -50, 50, 0.1f), fx::num("gamma", "ガンマ", 1.0f, 0.1f, 5, 0.01f)}, &proc_exposure);
  fx::add(abi, 0x20003, "ガンマ補正", "全体とチャンネル別のガンマ補正", {fx::num("gamma", "全体", 1.6f, 0.1f, 5, 0.01f), fx::num("gamma_r", "赤", 1, 0.1f, 5, 0.01f), fx::num("gamma_g", "緑", 1, 0.1f, 5, 0.01f), fx::num("gamma_b", "青", 1, 0.1f, 5, 0.01f)}, &proc_gamma);
  fx::add(abi, 0x20004, "ハイライトロールオフ", "白飛び付近を滑らかに圧縮", {fx::num("knee", "圧縮開始(%)", 55, 0, 100), fx::num("max", "上限(%)", 85, 0, 100), fx::num("gain", "入力ゲイン(%)", 110, 0, 400)}, &proc_soft_clip);
  fx::add(abi, 0x20005, "S字コントラスト", "シグモイド曲線でコントラストを調整", {fx::num("sharpness", "強さ", 9, -20, 20, 0.1f), fx::num("midpoint", "中心(%)", 50, 0, 100)}, &proc_sigmoid);
  fx::add(abi, 0x20006, "トーンマッピング", "HDR的な輝度を圧縮する", {fx::choice("method", "方式", 2, "Reinhard|拡張Reinhard|Hable|ACES近似"), fx::num("exposure", "露出(EV)", 1.5f, -8, 8, 0.02f), fx::num("white", "白点", 4.0f, 0.1f, 20, 0.05f), fx::num("desat", "ハイライト脱色(%)", 30, 0, 100)},
          &proc_tonemap);
  fx::add(abi, 0x20007, "リニア変換切り替え", "sRGBとリニアを相互変換する", {fx::choice("direction", "方向", 0, "sRGB→リニア|リニア→sRGB"), fx::check("srgb", "sRGBの式を使う", true), fx::num("gamma", "ガンマ値(式を使わない時)", 2.2f, 0.1f, 5, 0.01f)}, &proc_linearize);
  fx::add(abi, 0x20008, "シャドウ・ハイライト", "暗部を持ち上げ明部を抑える", {fx::num("shadow", "シャドウ(%)", 50, 0, 100), fx::num("highlight", "ハイライト(%)", 40, 0, 100), fx::num("radius", "半径", 100, 0, 300)}, &proc_shadow_highlight);
}
