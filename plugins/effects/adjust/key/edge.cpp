// 形の縁を使う効果(縁取り・内側の光・光の回り込み・塗り延ばし)
#include "key_util.hpp"

namespace key {
namespace {

bool proc_distance_stroke(void*, FilterInData* f, const Prop& p) {
  struct Ring {
    float width;
    mu::Vec4b color;
  };
  const Ring rings[3] = {{std::clamp(fx::get(p, "width1", 12), 0.0f, 300.0f), fx::get_color(p, "color1", mu::Vec4b(255, 255, 255, 255))},
                         {std::clamp(fx::get(p, "width2", 10), 0.0f, 300.0f), fx::get_color(p, "color2", mu::Vec4b(30, 30, 60, 255))},
                         {std::clamp(fx::get(p, "width3", 6), 0.0f, 300.0f), fx::get_color(p, "color3", mu::Vec4b(255, 190, 0, 255))}};
  const float gap     = std::clamp(fx::get(p, "gap", 0), 0.0f, 200.0f);
  const float soft    = std::max(1.0f, fx::get(p, "softness", 1));
  float total         = 0;
  for(const auto& r : rings)
    if(r.width > 0) total += r.width + gap;
  Mat m       = padded(f, (int)std::ceil(total + soft));
  const Mat d = distance(alpha_of(m), false);
  each(m, [&](cv::Vec4b& c, int x, int y) {
    if(c[3] == 255) return;
    const float dist = std::max(0.0f, d.ptr<float>(y)[x] - 0.5f);
    float inner      = 0;
    for(const auto& r : rings) {
      if(r.width <= 0) continue;
      inner += gap;
      const float outer = inner + r.width;
      float cover       = clamp01((outer - dist) / soft + 0.5f);
      if(gap > 0) cover *= clamp01((dist - inner) / soft + 0.5f); // すき間があるときは内側も切る
      if(cover > 0) under(c, r.color, cover);                     // 内側のリングを先に敷くので、外側はその下になる
      inner = outer;
    }
  });
  store(f, m);
  return true;
}

// 内側の画素へ色を重ねる(weight(距離)は0..1)
template <typename F> void tint_inside(Mat& m, const Mat& d, const mu::Vec4b& col, F&& weight) {
  each(m, [&](cv::Vec4b& c, int x, int y) {
    if(c[3] == 0) return;
    const float w = weight(std::max(0.0f, d.ptr<float>(y)[x] - 0.5f), x, y) * col[3] / 255.0f;
    for(int i = 0; i < 3; i++) c[i] = u8(c[i] + (col[i] - c[i]) * w);
  });
}

bool proc_inner_stroke(void*, FilterInData* f, const Prop& p) {
  const float width   = std::clamp(fx::get(p, "width", 14), 0.0f, 500.0f);
  const float opacity = clamp01(fx::get(p, "opacity", 100) / 100.0f);
  Mat m               = fx::view(f->img);
  const Mat d         = distance(alpha_of(m), true);
  tint_inside(m, d, fx::get_color(p, "color", mu::Vec4b(255, 255, 255, 255)), [&](float dist, int, int) { return clamp01(width - dist + 0.5f) * opacity; });
  return true;
}

bool proc_inner_glow(void*, FilterInData* f, const Prop& p) {
  const float size    = std::clamp(fx::get(p, "size", 60), 0.0f, 500.0f);
  const float choke   = clamp01(fx::get(p, "choke", 10) / 100.0f);
  const float opacity = clamp01(fx::get(p, "opacity", 100) / 100.0f);
  if(size <= 0) return true;
  Mat m       = fx::view(f->img);
  const Mat d = distance(alpha_of(m), true);
  tint_inside(m, d, fx::get_color(p, "color", mu::Vec4b(255, 250, 180, 255)), [&](float dist, int, int) {
    const float t = clamp01((dist / size - choke) / std::max(0.001f, 1 - choke));
    return (1 - t) * (1 - t) * opacity;
  });
  return true;
}

bool proc_light_wrap(void*, FilterInData* f, const Prop& p) {
  const mu::Vec4b bg = fx::get_color(p, "bg_color", mu::Vec4b(120, 190, 255, 255));
  const float width  = std::clamp(fx::get(p, "width", 40), 0.0f, 500.0f);
  const float amount = std::max(0.0f, fx::get(p, "amount", 120) / 100.0f);
  if(width <= 0) return true;
  Mat m = fx::view(f->img);
  // 形の外側の量をぼかすと、縁に近い内側ほど大きくなる
  Mat out       = 255 - alpha_of(m), big;
  const int pad = (int)width;
  cv::copyMakeBorder(out, big, pad, pad, pad, pad, cv::BORDER_CONSTANT, cv::Scalar(255));
  gauss_fast(big, width / 2);
  const Mat wrap = big(cv::Rect(pad, pad, m.cols, m.rows));
  each(m, [&](cv::Vec4b& c, int x, int y) {
    const float w = clamp01(wrap.ptr<uint8_t>(y)[x] / 255.0f * 2 * amount) * bg[3] / 255.0f;
    for(int i = 0; i < 3; i++) c[i] = u8(c[i] + (255 - (255 - c[i]) * (255 - bg[i]) / 255.0f - c[i]) * w); // スクリーン
  });
  return true;
}

bool proc_color_bleed(void*, FilterInData* f, const Prop& p) {
  const float dist = std::clamp(fx::get(p, "distance", 60), 0.0f, 500.0f);
  const float fade = clamp01(fx::get(p, "fade", 70) / 100.0f);
  if(dist <= 0) return true;
  Mat m       = padded(f, (int)dist);
  const Mat a = alpha_of(m);
  // 色はアンチエイリアスの混ざらない不透明な画素から取る(無ければ半透明も使う)
  const int solid = cv::countNonZero(a >= 250) > 0 ? 250 : 128;
  if(cv::countNonZero(a >= solid) == 0) return true;
  Mat labels;
  const Mat d = distance(a, false, solid, &labels);
  // ラベル(=最寄りの不透明画素の番号)ごとの色を集める
  std::vector<cv::Vec4b> colors(1);
  for(int y = 0; y < m.rows; y++)
    for(int x = 0; x < m.cols; x++)
      if(a.ptr<uint8_t>(y)[x] >= solid) {
        const int l = labels.ptr<int>(y)[x];
        if(l >= (int)colors.size()) colors.resize(l + 1);
        colors[l] = m.ptr<cv::Vec4b>(y)[x];
      }
  each(m, [&](cv::Vec4b& c, int x, int y) {
    if(c[3] >= solid) return;
    const float t = d.ptr<float>(y)[x];
    const int l   = labels.ptr<int>(y)[x];
    if(t > dist || l <= 0 || l >= (int)colors.size()) return;
    const auto& s = colors[l];
    under(c, mu::Vec4b(s[0], s[1], s[2], 255), 1 - fade * t / dist);
  });
  store(f, m);
  return true;
}

} // namespace

void register_edge(mu::ABIContext* abi) {
  fx::add(abi, 0x22300, "距離場の縁取り", "丸く太い多重の縁取り(幅0のリングは無し)",
          {fx::num("width1", "幅1", 12, 0, 300), fx::color("color1", "色1", 255, 255, 255), fx::num("width2", "幅2", 10, 0, 300), fx::color("color2", "色2", 30, 30, 60), fx::num("width3", "幅3", 6, 0, 300), fx::color("color3", "色3", 255, 190, 0), fx::num("gap", "すき間", 0, 0, 200),
           fx::num("softness", "ぼかし", 1, 0, 100)},
          &proc_distance_stroke);
  fx::add(abi, 0x22301, "内側縁取り", "形の内側に線を引く", {fx::num("width", "幅", 14, 0, 500), fx::color("color", "色", 255, 255, 255), fx::num("opacity", "不透明度", 100, 0, 100)}, &proc_inner_stroke);
  fx::add(abi, 0x22302, "内側の光", "縁から内側へ光らせる", {fx::num("size", "大きさ", 60, 0, 500), fx::num("choke", "チョーク", 10, 0, 100), fx::color("color", "色", 255, 250, 180), fx::num("opacity", "不透明度", 100, 0, 100)}, &proc_inner_glow);
  fx::add(abi, 0x22303, "光の回り込み", "背景色を前景の縁ににじませて馴染ませる", {fx::color("bg_color", "背景色", 120, 190, 255), fx::num("width", "幅", 40, 0, 500), fx::num("amount", "適用量", 120, 0, 400)}, &proc_light_wrap);
  fx::add(abi, 0x22304, "色の塗り延ばし", "透明部へ縁の色を引き延ばす", {fx::num("distance", "距離", 60, 0, 500), fx::num("fade", "減衰", 70, 0, 100)}, &proc_color_bleed);
}

} // namespace key
