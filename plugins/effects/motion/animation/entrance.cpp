// 画像全体の登場・退場(飛び込み・拡大・弾み・回転・残像・伸縮)
#include "elements.hpp"

namespace anim {
namespace {

// 画面外に出すのに十分な距離
float outside_distance(const FilterInData* f, const Prop& p, const cv::Size& size) {
  const float d = num(p, "distance", 0);
  if(d > 0) return d;
  const State s = current_state(f);
  const float k = std::max(std::abs(s.scale) / 100, 0.01f);
  return (std::max(compo_w(f), compo_h(f)) / 2 + std::max(std::abs(s.x), std::abs(s.y))) / k + std::max(size.width, size.height) / 2.0f;
}

bool fly_in(void*, FilterInData* f, const Prop& p) {
  Canvas c(f->img);
  const int n      = std::clamp((int)num(p, "count", 1), 1, 16);
  const float dist = outside_distance(f, p, c.size()), angle = num(p, "angle", 180) * PI / 180;
  for(int i = n - 1; i >= 0; i--) { // 後から来る分身が下
    const float e = ease(sel(p, "ease", 2), progress(f, p, i * 0.08f).raw);
    Xf x;
    x.dx = std::cos(angle) * dist * (1 - e);
    x.dy = std::sin(angle) * dist * (1 - e);
    Style s;
    s.alpha = i == 0 ? 1.0f : e >= 1 ? 0.0f : 0.5f * (1 - (float)i / n);
    c.draw(x, s);
  }
  c.commit();
  return true;
}

bool random_dir_in(void*, FilterInData* f, const Prop& p) {
  Canvas c(f->img);
  const auto el    = elements(f, f->img, p);
  const float dist = num(p, "distance", 300), rot = num(p, "rotation", 180);
  const int seed = (int)num(p, "seed", 5);
  for(size_t i = 0; i < el.size(); i++) {
    const float e = ease(sel(p, "ease", 2), progress(f, p, fx::hash01((int)i, 1, seed) * num(p, "stagger", 0.3f)).raw);
    const float a = fx::hash01((int)i, 2, seed) * TAU;
    const float d = dist * (0.5f + fx::hash01((int)i, 3, seed));
    Xf x;
    x.dx = std::cos(a) * d * (1 - e), x.dy = std::sin(a) * d * (1 - e);
    x.rz = (fx::hash01((int)i, 4, seed) * 2 - 1) * rot * (1 - e);
    Style s;
    s.alpha = std::clamp(e * 1.5f, 0.0f, 1.0f);
    c.draw(el[i].r, matrix(cv::Rect2f(el[i].r), c.size(), x), s);
  }
  c.commit();
  return true;
}

bool scale_in(void*, FilterInData* f, const Prop& p) {
  const auto pr = progress(f, p);
  const float e = ease(sel(p, "ease", 3), pr.raw), from = num(p, "start_scale", 300) / 100;
  Xf x;
  x.sx = x.sy = std::max(0.0f, from + (1 - from) * e);
  x.rz        = num(p, "spin", 0) * (1 - e);
  transform(f->img, x, flag(p, "fade", true) ? std::clamp(pr.raw * 2, 0.0f, 1.0f) : pr.raw > 0 ? 1.0f : 0.0f);
  return true;
}

bool drop_in(void*, FilterInData* f, const Prop& p) {
  Canvas c(f->img);
  const auto el  = elements(f, f->img, p);
  const int seed = (int)num(p, "seed", 2);
  for(size_t i = 0; i < el.size(); i++) {
    const float at = fx::hash01((int)i, 0, seed) * num(p, "interval", 0.6f);
    const auto pr  = progress(f, p, at);
    const float e  = ease(sel(p, "ease", 5), pr.raw);
    Xf x;
    x.dy = -num(p, "distance", 200) * (1 - e);
    Style s;
    s.alpha = std::clamp(pr.raw * 4, 0.0f, 1.0f);
    c.draw(el[i].r, matrix(cv::Rect2f(el[i].r), c.size(), x), s);
  }
  c.commit();
  return true;
}

bool bounce_in(void*, FilterInData* f, const Prop& p) {
  const auto pr     = progress(f, p);
  const float count = std::max(num(p, "count", 3), 0.0f);
  const float t     = pr.raw;
  // 減衰しながら|cos|で跳ね、t=1で着地
  const float h  = (1 - t) * (1 - t) * std::abs(std::cos(PI * (count + 0.5f) * t));
  const float sq = t > 0 && t < 1 ? (num(p, "squash", 30) / 100) * (1 - t) * std::max(0.0f, 1 - h / std::max((1 - t) * (1 - t), 0.001f) * 3) : 0;
  Xf x;
  x.pivot = {0, f->img->height / 2.0f};
  x.dy    = -num(p, "height", 250) * h;
  x.sx    = 1 + sq;
  x.sy    = std::max(0.05f, 1 - sq);
  transform(f->img, x, std::clamp(t * 5, 0.0f, 1.0f));
  return true;
}

bool unfold_in(void*, FilterInData* f, const Prop& p) {
  const auto pr = progress(f, p);
  const float e = ease(sel(p, "ease", 3), pr.raw);
  const float a = num(p, "turns", 90) * (1 - e);
  Xf x;
  const int axis = sel(p, "axis", 0);
  if(axis == 0 || axis == 2) x.ry = a;
  if(axis == 1 || axis == 2) x.rx = a;
  x.sx = x.sy = std::clamp(0.3f + 0.7f * e, 0.0f, 2.0f);
  transform(f->img, x, std::clamp(pr.raw * 3, 0.0f, 1.0f));
  return true;
}

bool standup_in(void*, FilterInData* f, const Prop& p) {
  const auto pr = progress(f, p);
  const float t = pr.raw, m = num(p, "momentum", 60) / 100;
  const float e  = ease(1, t) + std::sin(t * PI * 3) * m * 0.3f * (1 - t) * (t > 0.4f ? 1.0f : t / 0.4f);
  const int side = sel(p, "side", 0);
  Xf x;
  const float a = 90 * (1 - e);
  if(side == 0) x.pivot = {0, f->img->height / 2.0f}, x.rx = a;
  if(side == 1) x.pivot = {0, -(float)f->img->height / 2.0f}, x.rx = -a;
  if(side == 2) x.pivot = {-(float)f->img->width / 2.0f, 0}, x.ry = a;
  if(side == 3) x.pivot = {f->img->width / 2.0f, 0}, x.ry = -a;
  transform(f->img, x, std::clamp(t * 5, 0.0f, 1.0f));
  return true;
}

bool zip_in(void*, FilterInData* f, const Prop& p) {
  const auto pr = progress(f, p);
  if(pr.raw >= 1) return true;
  Canvas c(f->img);
  const float angle = num(p, "angle", 180) * PI / 180, dist = num(p, "distance", 600), blur = num(p, "blur", 60) / 100;
  const int n = std::clamp((int)num(p, "samples", 10), 1, 48);
  auto ex     = [](float t) { return t >= 1 ? 1.0f : 1 - std::pow(2.0f, -8 * t); };
  for(int i = 0; i < n; i++) {
    const float t = pr.raw - blur * 0.25f * i / n;
    const float d = dist * (1 - ex(std::max(t, 0.0f)));
    Xf x;
    x.dx = std::cos(angle) * d, x.dy = std::sin(angle) * d;
    Style s;
    s.additive = true;
    s.alpha    = std::clamp(pr.raw * 4, 0.0f, 1.0f) / n;
    c.draw(x, s);
  }
  c.commit();
  return true;
}

bool stretch_in(void*, FilterInData* f, const Prop& p) {
  const auto pr     = progress(f, p);
  const float e     = ease(sel(p, "ease", 3), pr.raw);
  const float k     = std::max(num(p, "amount", 400) / 100, 0.0f);
  const int dir     = sel(p, "direction", 0);
  const float longv = std::max(0.0f, k + (1 - k) * e), shortv = std::max(0.0f, e);
  Xf x;
  x.sx = dir == 0 ? longv : shortv;
  x.sy = dir == 0 ? shortv : longv;
  if(dir == 2) x.sx = x.sy = std::max(0.0f, e), x.sy = longv;
  transform(f->img, x, std::clamp(pr.raw * 2.5f, 0.0f, 1.0f));
  return true;
}

} // namespace

void register_entrance(mu::ABIContext* abi) {
  using fx::check;
  using fx::choice;
  using fx::num;
  add(abi, "画面外から登場", "画面の外から飛んでくる", with_timing({num("angle", "来る方向(度)", 180, -360, 360), num("distance", "距離(0=画面外)", 0, 0, 5000), num("count", "分身の数", 3, 1, 16)}), &fly_in);
  add(abi, "ランダム方向から登場", "各要素が別々の方向から集まる",
      with_timing({fx::choice("unit", "分割", 0, ANIM_UNIT_ITEMS), num("grid", "格子の分割数", 6, 1, 32), num("distance", "距離(px)", 300, 0, 3000), num("rotation", "回転(度)", 180, 0, 1080), num("stagger", "時間差(秒)", 0.3f, 0, 10, 0.01f), num("seed", "乱数の種", 5, 0, 9999)}), &random_dir_in);
  add(abi, "拡大縮小して登場", "大きさを変えながら現れる", with_timing({num("start_scale", "開始の大きさ(%)", 300, 0, 2000), num("spin", "回転(度)", 0, -1080, 1080), check("fade", "フェード", true)}, 1.0f, 3), &scale_in);
  add(abi, "落ちながら登場", "文字などがばらばらに落ちてくる",
      with_timing({choice("unit", "分割", 0, ANIM_UNIT_ITEMS), num("grid", "格子の分割数", 6, 1, 32), num("interval", "ばらつき(秒)", 0.6f, 0, 10, 0.01f), num("distance", "落ちる高さ(px)", 200, 0, 3000), num("seed", "乱数の種", 2, 0, 9999)}, 0.7f, 5), &drop_in);
  add(abi, "弾んで登場", "跳ねながら着地する", with_timing({num("height", "高さ(px)", 250, 0, 3000), num("count", "跳ねる回数", 3, 0, 12), num("squash", "潰れ(%)", 30, 0, 90)}, 1.2f, 0), &bounce_in);
  add(abi, "広がって登場", "くるっと回って開く", with_timing({choice("axis", "回転軸", 0, "縦軸|横軸|両方"), num("turns", "回転角(度)", 90, -720, 720)}, 1.0f, 3), &unfold_in);
  add(abi, "起き上がって登場", "倒れた板が起き上がる", with_timing({choice("side", "支点", 0, "下|上|左|右"), num("momentum", "勢い(%)", 60, 0, 200)}, 1.0f, 0), &standup_in);
  add(abi, "何処からともなく登場", "高速移動の残像とともに現れる", with_timing({num("angle", "来る方向(度)", 180, -360, 360), num("distance", "距離(px)", 600, 0, 4000), num("blur", "残像(%)", 60, 0, 100), num("samples", "残像の滑らかさ", 10, 1, 48)}, 1.0f, 0), &zip_in);
  add(abi, "伸縮して登場", "引き伸ばされながら現れる", with_timing({choice("direction", "方向", 0, "横|縦|縦のみ伸ばす"), num("amount", "伸ばす量(%)", 400, 0, 2000)}, 0.8f, 3), &stretch_in);
}

} // namespace anim
