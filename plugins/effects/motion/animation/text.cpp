// 文字(要素)単位の効果: 文字送り・範囲セレクタ・字間・文字化け・カラオケ・リール・時間差
#include "elements.hpp"
#include <numeric>

namespace anim {
namespace {

void draw_elem(Canvas& c, const Elem& e, const Xf& x, const Style& s = {}) { c.draw(e.r, matrix(cv::Rect2f(e.r), c.size(), x), s); }

// 並び順の番号(0..n-1)。0:前から 1:後ろから 2:中央から 3:ランダム
#define ANIM_ORDER_ITEMS "前から|後ろから|中央から|ランダム"
std::vector<int> order_rank(int n, int order, int seed) {
  std::vector<int> idx(n), rank(n);
  std::iota(idx.begin(), idx.end(), 0);
  if(order == 1) std::reverse(idx.begin(), idx.end());
  if(order == 2) std::stable_sort(idx.begin(), idx.end(), [n](int a, int b) { return std::abs(2 * a - (n - 1)) < std::abs(2 * b - (n - 1)); });
  if(order == 3) std::stable_sort(idx.begin(), idx.end(), [seed](int a, int b) { return fx::hash01(a, 0, seed) < fx::hash01(b, 0, seed); });
  for(int i = 0; i < n; i++) rank[idx[i]] = i;
  return rank;
}

bool typewriter(void*, FilterInData* f, const Prop& p) {
  Canvas c(f->img);
  const auto el = elements(f, f->img, p);
  const int n   = (int)el.size();
  const float t = std::max(fx::time_sec(f) - num(p, "delay", 0), 0.0f);
  int shown     = std::clamp((int)std::floor(t * num(p, "speed", 10) + num(p, "offset", 0)), 0, n);
  if(sel(p, "mode", 0) == 1) shown = n - shown;
  for(int i = 0; i < shown; i++) draw_elem(c, el[i], Xf{});
  const int cur = sel(p, "cursor", 1);
  if(cur != 0 && n > 0 && std::fmod(fx::time_sec(f), 0.8f) < (shown < n ? 1.0f : 0.4f)) {
    const cv::Rect r = el[std::min(shown, n - 1)].r;
    const float x    = shown < n ? (float)r.x : (float)(r.x + r.width);
    const float h    = (float)r.height;
    cv::Rect2f q(x, r.y + h * 0.15f, std::max(2.0f, h * 0.07f), h * 0.7f);
    if(cur == 2) q = {x, r.y + h * 0.82f, h * 0.45f, std::max(2.0f, h * 0.08f)};
    if(cur == 3) q = {x, r.y + h * 0.15f, h * 0.45f, h * 0.7f};
    const mu::Vec4b col = fx::get_color(p, "color", mu::Vec4b(255, 255, 255, 255));
    cv::Mat solid((int)std::ceil(q.height), (int)std::ceil(q.width), CV_8UC4, cv::Scalar(col[0], col[1], col[2], 255));
    Xf xf;
    c.draw_image(solid, matrix(q, c.size(), xf));
  }
  c.commit();
  return true;
}

bool range_selector(void*, FilterInData* f, const Prop& p) {
  Canvas c(f->img);
  const auto el   = elements(f, f->img, p);
  const int n     = (int)el.size();
  const auto rank = order_rank(n, sel(p, "order", 0), 17);
  float s0 = num(p, "start", 0) / 100, s1 = num(p, "end", 30) / 100;
  if(s1 < s0) std::swap(s0, s1);
  const float len = std::max(s1 - s0, 0.001f);
  float off       = num(p, "offset", 0) / 100 + num(p, "speed", 80) / 100 * fx::time_sec(f);
  if(num(p, "speed", 80) != 0) off = std::fmod(off, 1 + len) - len; // 自動送りは端から入って端へ抜ける
  const int shape = sel(p, "shape", 5);
  const float px = num(p, "pos_x", 0), py = num(p, "pos_y", -40), sc = num(p, "scale", 130) / 100, rot = num(p, "rotation", 0), op = num(p, "opacity", 100) / 100, col = num(p, "color_amount", 100) / 100;
  for(int i = 0; i < n; i++) {
    const float u = ((rank[i] + 0.5f) / n - (s0 + off)) / len;
    float w       = 0;
    const bool in = u >= 0 && u <= 1;
    switch(shape) {
      case 0: w = in ? 1.0f : 0.0f; break;
      case 1: w = std::clamp(u, 0.0f, 1.0f); break;
      case 2: w = 1 - std::clamp(u, 0.0f, 1.0f); break;
      case 3: w = in ? 1 - std::abs(2 * u - 1) : 0.0f; break;
      case 4: w = in ? std::sqrt(std::max(0.0f, 1 - (2 * u - 1) * (2 * u - 1))) : 0.0f; break;
      default: w = in ? 0.5f - 0.5f * std::cos(TAU * u) : 0.0f; break;
    }
    Xf x;
    x.dx = px * w, x.dy = py * w, x.rz = rot * w;
    x.sx = x.sy = std::max(0.0f, 1 + (sc - 1) * w);
    Style s;
    s.alpha = 1 + (op - 1) * w;
    s.tint  = col * w;
    s.color = fx::get_color(p, "color", mu::Vec4b(255, 210, 0, 255));
    draw_elem(c, el[i], x, s);
  }
  c.commit();
  return true;
}

bool wiggly_selector(void*, FilterInData* f, const Prop& p) {
  Canvas c(f->img);
  const auto el = elements(f, f->img, p);
  const float t = fx::time_sec(f) * num(p, "freq", 4), corr = std::clamp(num(p, "correlation", 0) / 100, 0.0f, 1.0f);
  const float amt = num(p, "amount", 20), rot = num(p, "rotation", 15), sc = num(p, "scale", 0) / 100;
  const int seed = (int)num(p, "seed", 1);
  auto v         = [&](int i, int ch) { return noise(t, seed + ch * 1009) * corr + noise(t + fx::hash01(i, ch, seed) * 100, seed + i * 7 + ch * 1009 + 13) * (1 - corr); };
  for(size_t i = 0; i < el.size(); i++) {
    Xf x;
    x.dx = v((int)i, 0) * amt, x.dy = v((int)i, 1) * amt, x.rz = v((int)i, 2) * rot;
    x.sx = x.sy = std::max(0.0f, 1 + v((int)i, 3) * sc);
    draw_elem(c, el[i], x);
  }
  c.commit();
  return true;
}

bool tracking_anim(void*, FilterInData* f, const Prop& p) {
  Canvas c(f->img);
  const auto el     = elements(f, f->img, p);
  const auto pr     = progress(f, p);
  const float e     = ease(sel(p, "ease", 2), pr.raw);
  const float track = num(p, "tracking", 30) * (1 - e) + num(p, "tracking_end", 0) * e;
  const int anchor  = sel(p, "anchor", 0);
  for(size_t i = 0, start = 0; i < el.size(); start = i) {
    while(i < el.size() && el[i].line == el[start].line) i++;
    const int n        = (int)(i - start);
    const float center = anchor == 0 ? (n - 1) / 2.0f : anchor == 1 ? 0.0f : n - 1.0f;
    for(int j = 0; j < n; j++) {
      Xf x;
      x.dx = (j - center) * track;
      Style s;
      s.alpha = flag(p, "fade", true) ? std::clamp(pr.raw * 2, 0.0f, 1.0f) : 1.0f;
      draw_elem(c, el[start + j], x, s);
    }
  }
  c.commit();
  return true;
}

std::string random_char(int set, float r) {
  static const char* sets[] = {"ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789", "!#$%&*+-=?@<>[]{}/\\^~", "アイウエオカキクケコサシスセソタチツテトナニヌネノハヒフヘホマミムメモヤユヨラリルレロワン", "01"};
  const std::string s       = sets[std::clamp(set, 0, 3)];
  const int width           = set == 2 ? 3 : 1;
  const int n               = (int)s.size() / width;
  return s.substr(std::min(n - 1, (int)(r * n)) * width, width);
}

bool char_scramble(void*, FilterInData* f, const Prop& p) {
  const auto pr = progress(f, p);
  if(pr.raw >= 1) return true;
  Canvas c(f->img);
  const auto el = elements(f, f->img, UnitChar);
  const int n = (int)el.size(), seed = (int)num(p, "seed", 9), set = sel(p, "charset", 0);
  const auto rank  = order_rank(n, sel(p, "order", 0), seed);
  const int tick   = (int)std::floor(fx::time_sec(f) * num(p, "rate", 15));
  const auto col   = fx::get_color(p, "color", mu::Vec4b(90, 255, 140, 255));
  const auto* text = text_entt(f);
  for(int i = 0; i < n; i++) {
    if((rank[i] + 1.0f) / (n + 1) <= pr.raw) {
      draw_elem(c, el[i], Xf{});
      continue;
    }
    Style s;
    s.color       = col;
    s.tint        = num(p, "color_amount", 80) / 100;
    const float r = fx::hash01(i, tick, seed);
    if(text && !el[i].ch.empty()) {
      const cv::Mat glyph = render_glyph(*text, random_char(set, r));
      if(!glyph.empty()) {
        const cv::Rect2f q(el[i].r.x + (el[i].r.width - glyph.cols) / 2.0f, el[i].r.y + (el[i].r.height - glyph.rows) / 2.0f, (float)glyph.cols, (float)glyph.rows);
        c.draw_image(glyph, matrix(q, c.size(), Xf{}), s);
        continue;
      }
    }
    // テキスト以外は別の要素の絵と入れ替える
    const Elem& o = el[std::min(n - 1, (int)(r * n))];
    const cv::Rect2f q(el[i].r);
    const cv::Matx33f m = matrix(q, c.size(), Xf{}) * cv::Matx33f(q.width / o.r.width, 0, 0, 0, q.height / o.r.height, 0, 0, 0, 1);
    c.draw(o.r, m, s);
  }
  c.commit();
  return true;
}

bool karaoke(void*, FilterInData* f, const Prop& p) {
  const float u = std::clamp((fx::time_sec(f) - num(p, "delay", 0)) / std::max(num(p, "duration", 2), 0.01f) + num(p, "offset", 0) / 100, 0.0f, 1.0f);
  if(u <= 0) return true;
  const auto el = elements(f, f->img, UnitLine); // 行ごとに左から右へ、上の行から順に塗る
  float total   = 0;
  for(const auto& e : el) total += e.r.width;
  const auto col       = fx::get_color(p, "color", mu::Vec4b(255, 60, 120, 255));
  const float feather  = std::max(num(p, "feather", 8), 0.01f);
  const float amount   = num(p, "amount", 100) / 100;
  const bool keep_dark = flag(p, "keep_dark", true); // 暗い縁取りは塗らない
  float remain         = u * (total + feather);
  cv::Mat m            = fx::view(f->img);
  for(const auto& e : el) {
    const float edge = remain - feather / 2;
    remain -= e.r.width;
#pragma omp parallel for schedule(static)
    for(int y = e.r.y; y < e.r.y + e.r.height; y++) {
      auto* row = m.ptr<cv::Vec4b>(y);
      for(int x = e.r.x; x < e.r.x + e.r.width; x++) {
        float w = std::clamp((edge - (x - e.r.x)) / feather + 0.5f, 0.0f, 1.0f) * amount;
        if(keep_dark) w *= std::max({row[x][0], row[x][1], row[x][2]}) / 255.0f;
        for(int i = 0; i < 3; i++) row[x][i] = cv::saturate_cast<uint8_t>(row[x][i] + (col[i] - row[x][i]) * w);
      }
    }
    if(remain <= 0) break;
  }
  return true;
}

bool reel(void*, FilterInData* f, const Prop& p) {
  const float t = fx::time_sec(f) - num(p, "delay", 0), dur = std::max(num(p, "duration", 1.2f), 0.01f), stagger = num(p, "stagger", 0.15f);
  Canvas c(f->img);
  const auto el    = elements(f, f->img, p);
  const int turns  = std::clamp((int)num(p, "turns", 5), 1, 100);
  const bool horiz = sel(p, "axis", 0) == 1;
  for(size_t i = 0; i < el.size(); i++) {
    const cv::Rect r  = el[i].r;
    const float total = dur + i * stagger;
    const float u     = std::clamp(t / total, 0.0f, 1.0f);
    if(u >= 1) {
      draw_elem(c, el[i], Xf{});
      continue;
    }
    const int len     = horiz ? r.width : r.height;
    const float pos   = turns * len * ease(2, u);
    const float speed = turns * len * 3 * (1 - u) * (1 - u) / total / fps_of(f); // 1frameの移動量
    const float blur  = std::min(speed * 0.5f, len * 0.5f) * num(p, "blur", 60) / 100;
    const int n       = blur > 1.5f ? 6 : 1;
    for(int k = 0; k < n; k++) {
      int off = (int)std::lround(pos - turns * len + (n > 1 ? blur * k / (n - 1) : 0));
      off     = ((off % len) + len) % len;
      // 区画の中で回り込ませる: 手前側と回り込み側の2枚に分けて描く
      for(int part = 0; part < 2; part++) {
        const int size = part == 0 ? len - off : off, from = part == 0 ? 0 : len - off, shift = part == 0 ? off : off - len;
        if(size <= 0) continue;
        const cv::Rect s = horiz ? cv::Rect(r.x + from, r.y, size, r.height) : cv::Rect(r.x, r.y + from, r.width, size);
        Xf x;
        (horiz ? x.dx : x.dy) = (float)shift;
        Style st;
        st.additive = n > 1;
        st.alpha    = 1.0f / n;
        c.draw(s, matrix(cv::Rect2f(s), c.size(), x), st);
      }
    }
  }
  c.commit();
  return true;
}

bool alternate_move(void*, FilterInData* f, const Prop& p) {
  Canvas c(f->img);
  const auto el = elements(f, f->img, p);
  const float u = fx::time_sec(f) * num(p, "speed", 1) + num(p, "phase", 25) / 100;
  const float d = num(p, "distance", 25);
  float w       = std::sin(TAU * u);
  if(sel(p, "wave", 0) == 1) w = w >= 0 ? 1.0f : -1.0f;
  for(size_t i = 0; i < el.size(); i++) {
    Xf x;
    (sel(p, "axis", 0) == 0 ? x.dy : x.dx) = (i & 1 ? -d : d) * w;
    draw_elem(c, el[i], x);
  }
  c.commit();
  return true;
}

bool delay_each(void*, FilterInData* f, const Prop& p) {
  Canvas c(f->img);
  const auto el = elements(f, f->img, p);
  const int n = (int)el.size(), style = sel(p, "style", 1);
  const auto rank = order_rank(n, sel(p, "order", 0), (int)num(p, "seed", 4));
  const float gap = num(p, "gap", 0.1f), amt = num(p, "amount", 60);
  for(int i = 0; i < n; i++) {
    const auto pr = progress(f, p, rank[i] * gap);
    const float e = ease(sel(p, "ease", 2), pr.raw);
    Xf x;
    Style s;
    s.alpha = std::clamp(pr.raw * 2, 0.0f, 1.0f);
    switch(style) {
      case 1: x.dy = amt * (1 - e); break;
      case 2: x.sx = x.sy = std::max(0.0f, e); break;
      case 3: x.rz = -180 * (1 - e), x.sx = x.sy = std::max(0.0f, e); break;
      case 4: x.ry = 90 * (1 - e); break;
      default: break;
    }
    draw_elem(c, el[i], x, s);
  }
  c.commit();
  return true;
}

} // namespace

void register_text(mu::ABIContext* abi) {
  using fx::check;
  using fx::choice;
  using fx::color;
  using fx::num;
  const auto unit = choice("unit", "分割", 0, ANIM_UNIT_ITEMS);
  const auto grid = num("grid", "格子の分割数", 6, 1, 32);
  add(abi, "タイプライター", "文字を順に表示する(カーソル付き)",
      {num("speed", "速さ(文字/秒)", 10, 0, 200, 0.5f), num("offset", "先行文字数", 0, -500, 500), num("delay", "開始の遅れ(秒)", 0, 0, 60, 0.01f), choice("mode", "動作", 0, "表示|消去"), choice("cursor", "カーソル", 1, "なし|縦棒|下線|ブロック"), color("color", "カーソル色", 255, 255, 255), unit,
       grid},
      &typewriter);
  add(abi, "テキストアニメーター", "範囲セレクタで選んだ文字に位置・拡大・回転・不透明度を順に適用する",
      {unit, choice("order", "順番", 0, ANIM_ORDER_ITEMS), choice("shape", "形状", 5, "矩形|上り|下り|三角|丸|滑らか"), num("start", "開始(%)", 0, 0, 100), num("end", "終了(%)", 30, 0, 100), num("offset", "オフセット(%)", 0, -100, 100), num("speed", "自動送り(%/秒)", 80, -500, 500),
       num("pos_x", "位置X", 0, -1000, 1000), num("pos_y", "位置Y", -40, -1000, 1000), num("scale", "拡大(%)", 130, 0, 1000), num("rotation", "回転(度)", 0, -720, 720), num("opacity", "不透明度(%)", 100, 0, 100), num("color_amount", "色の適用(%)", 100, 0, 100), color("color", "色", 255, 210, 0)},
      &range_selector);
  add(abi, "ウィグリーセレクタ", "文字ごとにランダムに揺らす",
      {unit, num("freq", "周波数(Hz)", 4, 0, 60, 0.1f), num("amount", "位置(px)", 20, 0, 1000), num("rotation", "回転(度)", 15, 0, 360), num("scale", "拡大(%)", 0, 0, 200), num("correlation", "連動(%)", 0, 0, 100), num("seed", "乱数の種", 1, 0, 9999), grid}, &wiggly_selector);
  add(abi, "字間アニメーション", "文字の間隔を広げる/縮める", with_timing({unit, num("tracking", "開始の字間(px)", 30, -200, 500), num("tracking_end", "終了の字間(px)", 0, -200, 500), choice("anchor", "基準", 0, "中央|左|右"), check("fade", "フェード", true)}), &tracking_anim);
  add(
    abi, "文字化けデコード", "乱数の文字から正しい文字へ順に確定する",
    with_timing({choice("charset", "乱数の文字", 0, "英数|記号|カタカナ|01"), choice("order", "確定の順", 0, ANIM_ORDER_ITEMS), num("rate", "切替(回/秒)", 15, 0, 120), num("color_amount", "色の適用(%)", 80, 0, 100), color("color", "色", 90, 255, 140), num("seed", "乱数の種", 9, 0, 9999)}, 1.5f, 0),
    &char_scramble);
  add(abi, "カラオケ色替え", "読みに合わせて色が左から進む",
      {num("duration", "時間(秒)", 2, 0.01f, 120, 0.05f), num("delay", "開始の遅れ(秒)", 0, 0, 120, 0.01f), num("offset", "進み(%)", 0, -100, 100), num("feather", "境目のぼかし(px)", 8, 0, 200), num("amount", "濃さ(%)", 100, 0, 100), check("keep_dark", "暗い縁は塗らない", true),
       color("color", "色", 255, 60, 120)},
      &karaoke);
  add(abi, "リール回転", "スロットのように回って止まる",
      {unit, num("duration", "時間(秒)", 1.2f, 0.01f, 30, 0.01f), num("delay", "開始の遅れ(秒)", 0, 0, 60, 0.01f), num("stagger", "停止の時間差(秒)", 0.15f, 0, 5, 0.01f), num("turns", "回転数", 5, 1, 100), choice("axis", "方向", 0, "縦|横"), num("blur", "残像(%)", 60, 0, 100), grid}, &reel);
  add(abi, "交互移動", "文字を交互に逆方向へ動かす", {unit, num("distance", "距離(px)", 25, -1000, 1000), num("speed", "速さ(回/秒)", 1, 0, 30, 0.05f), choice("axis", "方向", 0, "縦|横"), choice("wave", "動き", 0, "滑らか|切り替え"), num("phase", "位相(%)", 25, 0, 100), grid}, &alternate_move);
  add(abi, "個別遅延", "分割した要素に時間差を付けて登場させる",
      with_timing({unit, grid, choice("style", "出方", 1, "フェード|下からスライド|拡大|回転|裏返し"), num("gap", "時間差(秒)", 0.1f, 0, 10, 0.01f), choice("order", "順番", 0, ANIM_ORDER_ITEMS), num("amount", "移動量(px)", 60, -2000, 2000), num("seed", "乱数の種", 4, 0, 9999)}, 0.5f), &delay_each);
}

} // namespace anim
