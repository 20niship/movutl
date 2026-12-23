// 時間をずらす効果(残像・コマ落ち・時間置き換え・フィードバック)。
// 過去の姿は「記録した過去の入力画像」と「キーフレームから計算した過去の位置」から作る
#include "history.hpp"
#include "keys.hpp"

namespace anim {
namespace {

struct Past {
  cv::Mat px; // 乗算済みアルファ
  Xf x;       // 当時の位置へ戻す変形
  float alpha = 1;
};
Past past(const void* key, FilterInData* f, const Canvas& c, int back) {
  Past r;
  const cv::Mat h = back > 0 ? history_get(key, f, f->frame - back) : cv::Mat();
  r.px            = h.empty() ? c.src() : premultiply(h);
  if(back > 0 && f->entt) {
    const State want = state_at(f, (float)(local_frame(f) - back)), now = current_state(f);
    r.x     = delta(f, want, now);
    r.alpha = now.alpha > 0.001f ? std::clamp(want.alpha / now.alpha, 0.0f, 1.0f) : 1.0f;
  }
  return r;
}

void draw_past(Canvas& c, const Past& q, const Style& s) { c.draw_image(q.px, matrix(cv::Rect2f(c.full()), c.size(), q.x), s); }

// 残像共通。tintは古さk(0..1)に応じた色付け
template <typename Tint> void echo_common(const void* key, FilterInData* f, const Prop& p, int count, int step, const Tint& tint) {
  history_push(key, f);
  Canvas c(f->img);
  const float decay = std::clamp(num(p, "decay", 70) / 100, 0.0f, 1.0f);
  const float dx = num(p, "dx", -25), dy = num(p, "dy", 0), sc = num(p, "scale", 100) / 100, rot = num(p, "rotation", 0);
  const int blend = sel(p, "blend", 0);
  auto current    = [&] { c.draw(Xf{}); };
  if(blend != 0) current();
  for(int i = count; i >= 1; i--) {
    Past q = past(key, f, c, i * step);
    q.x.dx += dx * i, q.x.dy += dy * i, q.x.rz += rot * i;
    const float k = std::clamp(std::pow(sc, (float)i), 0.01f, 10.0f);
    q.x.sx *= k, q.x.sy *= k;
    Style s;
    s.alpha    = std::pow(decay, (float)i) * q.alpha;
    s.additive = blend == 2;
    tint(s, count > 1 ? (float)(i - 1) / (count - 1) : 0.0f);
    draw_past(c, q, s);
  }
  if(blend == 0) current();
  c.commit();
}

bool echo(void* fp, FilterInData* f, const Prop& p) {
  echo_common(fp, f, p, std::clamp((int)num(p, "count", 5), 1, 32), std::max((int)num(p, "delay", 3), 0), [](Style&, float) {});
  return true;
}

bool color_echo(void* fp, FilterInData* f, const Prop& p) {
  const auto a = fx::get_color(p, "color1", mu::Vec4b(0, 230, 255, 255)), b = fx::get_color(p, "color2", mu::Vec4b(255, 0, 170, 255));
  const float amount = num(p, "amount", 100) / 100;
  echo_common(fp, f, p, std::clamp((int)num(p, "count", 6), 1, 32), std::max((int)num(p, "interval", 3), 0), [&](Style& s, float k) {
    for(int i = 0; i < 3; i++) s.color[i] = (uint8_t)(a[i] + (b[i] - a[i]) * k);
    s.tint = amount;
  });
  return true;
}

void show_past(const void* key, FilterInData* f, int back) {
  if(back <= 0) return;
  Canvas c(f->img);
  Past q = past(key, f, c, back);
  Style s;
  s.alpha = q.alpha;
  draw_past(c, q, s);
  c.commit();
}

bool posterize_time(void* fp, FilterInData* f, const Prop& p) {
  history_push(fp, f);
  const float step = fps_of(f) / std::clamp(num(p, "fps", 8), 0.1f, 240.0f);
  if(step <= 1) return true;
  const int t = local_frame(f), held = (int)std::ceil(std::floor(t / step) * step - 0.001f);
  show_past(fp, f, t - held);
  return true;
}

bool time_jitter(void* fp, FilterInData* f, const Prop& p) {
  history_push(fp, f);
  const int buffer = std::clamp((int)num(p, "buffer", 12), 1, 60), seed = (int)num(p, "seed", 8);
  const int t = local_frame(f);
  if(fx::hash01(t, 0, seed) * 100 >= num(p, "rate", 60)) return true;
  show_past(fp, f, std::min(t, 1 + (int)(fx::hash01(t, 1, seed) * (buffer - 0.001f))));
  return true;
}

bool time_displace(void* fp, FilterInData* f, const Prop& p) {
  history_push(fp, f);
  const int max_delay = std::clamp((int)num(p, "max_delay", 15), 0, 120);
  if(max_delay == 0) return true;
  const int levels = std::min(max_delay, 12) + 1, map = sel(p, "map", 0);
  const bool inv = flag(p, "invert", false);
  Canvas c(f->img);
  std::vector<Past> q;
  float ex = 0, ey = 0; // 過去の位置がはみ出す量
  const float hw = c.size().width / 2.0f, hh = c.size().height / 2.0f;
  std::vector<cv::Matx33f> ms;
  for(int i = 0; i < levels; i++) {
    q.push_back(past(fp, f, c, std::min(local_frame(f), (int)std::lround((float)max_delay * i / (levels - 1)))));
    ms.push_back(matrix(cv::Rect2f(c.full()), c.size(), q[i].x));
    for(int k = 0; k < 4; k++) {
      const cv::Vec3f v = ms[i] * cv::Vec3f((k & 1) ? hw * 2 : 0.0f, (k & 2) ? hh * 2 : 0.0f, 1.0f);
      ex = std::max(ex, std::abs(v[0]) - hw), ey = std::max(ey, std::abs(v[1]) - hh);
    }
  }
  const int px = (int)std::ceil(std::min(ex, 1500.0f)), py = (int)std::ceil(std::min(ey, 1500.0f));
  const cv::Size size(c.size().width + 2 * px, c.size().height + 2 * py);
  cv::Mat level(size, CV_8UC1), luma;
  if(map == 3) cv::cvtColor(c.src(), luma, cv::COLOR_RGBA2GRAY);
  const float bands = std::max(num(p, "bands", 12), 1.0f);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < size.height; y++) {
    for(int x = 0; x < size.width; x++) {
      const float u = (x + 0.5f) / size.width, v = (y + 0.5f) / size.height;
      float m = v;
      if(map == 1) m = u;
      if(map == 2) m = std::min(1.0f, std::hypot(u - 0.5f, v - 0.5f) * 1.414f);
      if(map == 3) m = luma.at<uint8_t>(std::clamp(y - py, 0, luma.rows - 1), std::clamp(x - px, 0, luma.cols - 1)) / 255.0f;
      if(map == 4) m = fx::hash01((int)(v * bands), 0, 21);
      level.at<uint8_t>(y, x) = (uint8_t)std::min(levels - 1, (int)((inv ? 1 - m : m) * levels));
    }
  }
  cv::Mat out(size, CV_8UC4, cv::Scalar(0, 0, 0, 0)), tmp, mask;
  for(int i = 0; i < levels; i++) {
    cv::compare(level, i, mask, cv::CMP_EQ);
    const cv::Rect roi = cv::boundingRect(mask);
    if(roi.empty()) continue;
    const auto& m = ms[i];
    const cv::Matx23f a(m(0, 0), m(0, 1), m(0, 2) + hw + px - roi.x + 0.5f * (m(0, 0) + m(0, 1)) - 0.5f, m(1, 0), m(1, 1), m(1, 2) + hh + py - roi.y + 0.5f * (m(1, 0) + m(1, 1)) - 0.5f);
    cv::warpAffine(q[i].px, tmp, a, roi.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0, 0));
    if(q[i].alpha < 1) tmp.convertTo(tmp, -1, q[i].alpha);
    tmp.copyTo(out(roi), mask(roi));
  }
  store(f->img, out);
  return true;
}

bool vertigo(void* fp, FilterInData* f, const Prop& p) {
  history_push(fp, f);
  Canvas c(f->img);
  const int count = std::clamp((int)num(p, "count", 5), 1, 24), blend = sel(p, "blend", 0);
  const float zoom = num(p, "zoom", 112) / 100, rot = num(p, "rotate", 6), decay = std::clamp(num(p, "decay", 70) / 100, 0.0f, 1.0f);
  if(blend != 1) c.draw(Xf{});
  for(int n = 1; n <= count; n++) {
    const int i     = blend == 1 ? count + 1 - n : n; // 後ろに敷くときは古い順
    const cv::Mat h = history_get(fp, f, f->frame - i);
    Xf x;
    x.sx = x.sy = std::clamp(std::pow(zoom, (float)i), 0.01f, 8.0f);
    x.rz        = rot * i;
    Style s;
    s.alpha    = std::pow(decay, (float)i) * (blend == 0 ? 0.6f : 1.0f);
    s.additive = blend == 2;
    c.draw_image(h.empty() ? c.src() : premultiply(h), matrix(cv::Rect2f(c.full()), c.size(), x), s);
  }
  if(blend == 1) c.draw(Xf{});
  // 画面全体の画像は画面の外へ広げても見えないので切る
  c.commit(c.size().width < compo_w(f) || c.size().height < compo_h(f));
  return true;
}

} // namespace

void register_time(mu::ABIContext* abi) {
  using fx::check;
  using fx::choice;
  using fx::color;
  using fx::num;
  add(abi, "残像(エコー)", "過去の姿を重ねて尾を引く",
      {num("count", "残像の数", 5, 1, 32), num("delay", "時間差(frame)", 3, 0, 120), num("decay", "減衰(%)", 70, 0, 100), num("dx", "ずれX", -25, -1000, 1000), num("dy", "ずれY", 0, -1000, 1000), num("scale", "拡大(%/個)", 100, 50, 200), num("rotation", "回転(度/個)", 0, -180, 180),
       choice("blend", "重ね方", 0, "後ろ|前|加算")},
      &echo);
  add(abi, "色付き残像", "古い残像ほど色が変わる",
      {num("count", "残像の数", 6, 1, 32), num("interval", "時間差(frame)", 3, 0, 120), num("decay", "減衰(%)", 82, 0, 100), num("dx", "ずれX", -30, -1000, 1000), num("dy", "ずれY", -10, -1000, 1000), color("color1", "新しい色", 0, 230, 255), color("color2", "古い色", 255, 0, 170),
       num("amount", "色の適用(%)", 100, 0, 100), choice("blend", "重ね方", 0, "後ろ|前|加算")},
      &color_echo);
  add(abi, "コマ落ち", "指定fpsに間引いてカクつかせる", {num("fps", "コマ数(fps)", 8, 0.1f, 120, 0.1f)}, &posterize_time);
  add(abi, "時間の乱れ", "過去のフレームをランダムに混ぜて震わせる", {num("buffer", "戻る幅(frame)", 12, 1, 60), num("rate", "頻度(%)", 60, 0, 100), num("seed", "乱数の種", 8, 0, 9999)}, &time_jitter);
  add(abi, "時間置き換え", "場所ごとに違う時刻の姿を出す", {num("max_delay", "最大の遅れ(frame)", 15, 0, 120), choice("map", "分布", 0, "上から下|左から右|中心から外|明るさ|横帯ランダム"), check("invert", "反転", false), num("bands", "帯の数", 12, 1, 200)}, &time_displace);
  add(abi, "フィードバックめまい", "過去の姿を拡大回転しながら重ねる", {num("zoom", "拡大(%/回)", 112, 10, 300), num("rotate", "回転(度/回)", 6, -180, 180), num("decay", "減衰(%)", 70, 0, 100), num("count", "重ねる数", 5, 1, 24), choice("blend", "重ね方", 0, "前|後ろ|加算")}, &vertigo);
}

} // namespace anim
