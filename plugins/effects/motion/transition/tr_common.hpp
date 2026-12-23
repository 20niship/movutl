// 切り替え(トランジション)エフェクトの共通部品。
// どのエフェクトも「進行度 t: 0=見えない, 1=元の画像そのまま」で書き、時間制御(イン/アウト/手動)と緩急はここで処理する。
#pragma once
#include <fx_kit.hpp>
#include <vector>

namespace tr {

using cutil::Prop;
using mu::Vec4b;

constexpr float PI = 3.14159265f;

struct Ctx {
  const cv::Mat src; // 入力の複製(RGBA)
  cv::Mat out;       // 出力。初期状態は入力の画素を直接指す。大きさを変えるときは別のMatを代入する
  float t;           // 進行度 0..1
  float sec;         // オブジェクト開始からの秒
  const Prop& p;
  mu::FilterInData* f;

  float num(const char* n, float def) const { return fx::get(p, n, def); }
  int choice(const char* n, int def) const { return fx::get_choice(p, n, def); }
  bool check(const char* n, bool def) const { return fx::get_check(p, n, def); }
  Vec4b color(const char* n, Vec4b def) const { return fx::get_color(p, n, def); }
  int w() const { return src.cols; }
  int h() const { return src.rows; }
};

using Effect = void (*)(Ctx&);

inline float clamp01(float v) { return v > 0.0f ? (v < 1.0f ? v : 1.0f) : 0.0f; }
inline float smooth(float v) {
  v = clamp01(v);
  return v * v * (3.0f - 2.0f * v);
}
inline float fract(float v) { return v - std::floor(v); }

// 時間制御と緩急を反映した進行度。mode: 0=手動, 1=イン, 2=アウト, 3=イン・アウト
inline float progress(const mu::FilterInData* f, const Prop& p) {
  const int mode  = fx::get_choice(p, "mode", 1);
  const float dur = std::max(fx::get(p, "duration", 1.0f), 0.01f);
  float t         = fx::get(p, "progress", 50.0f) / 100.0f;
  if(mode != 0) {
    const float fps = f->compo && f->compo->framerate > 0 ? f->compo->framerate : 30.0f;
    const float in  = fx::time_sec(f) / dur;
    // 終了位置が分からない場合(entt無し)は手動の値を使う
    const bool has_end = f->entt && f->entt->fend_ >= 0;
    const float outv   = has_end ? (f->entt->fend_ - f->frame) / fps / dur : t;
    t                  = mode == 1 ? in : mode == 2 ? outv : std::min(in, has_end ? outv : 1.0f);
  }
  t = clamp01(t);
  switch(fx::get_choice(p, "easing", 1)) {
    case 1: return smooth(t);
    case 2: return t * t;
    case 3: return 1.0f - (1.0f - t) * (1.0f - t);
    default: return t;
  }
}

template <Effect F, bool kEmptyAtZero> bool run(void*, mu::FilterInData* f, const Prop& p) {
  if(!f->img || f->img->width == 0 || f->img->height == 0) return true;
  const float t = progress(f, p);
  if(t >= 1.0f) return true;
  cv::Mat m = fx::view(f->img);
  if(t <= 0.0f && kEmptyAtZero) {
    m.setTo(cv::Scalar::all(0));
    return true;
  }
  Ctx c{m.clone(), m, t, fx::time_sec(f), p, f};
  F(c);
  if(c.out.data != m.data) {
    // Image::set_cv_imgはmucoreのimage.cpp経由でTracyを引き込みプラグインを読み込めなくなるので、インラインのresizeで書き戻す
    f->img->resize(c.out.cols, c.out.rows);
    c.out.copyTo(fx::view(f->img));
  }
  return true;
}

inline mu::ABIContext*& abi() {
  static mu::ABIContext* a = nullptr;
  return a;
}

// 割り当て範囲 0x27000〜0x27fff を登録順に使う
inline uint64_t& next_guid() {
  static uint64_t g = 0x27000;
  return g;
}

// 共通の時間制御パラメータを付けてフィルタを登録する。kEmptyAtZero=falseは t=0 でも何かを描くエフェクト用
template <Effect F, bool kEmptyAtZero = true, class... P> void add(const char* name, const char* info, P... extra) {
  fx::add(abi(), next_guid()++, name, info,
          {fx::choice("mode", "時間制御", 1, "手動|イン(登場)|アウト(退場)|イン・アウト"), fx::num("duration", "時間(秒)", 1.0f, 0.05f, 30.0f, 0.05f), fx::num("progress", "進行度(手動)", 50, 0, 100), fx::choice("easing", "緩急", 1, "一定|なめらか|だんだん速く|だんだん遅く"), extra...},
          &run<F, kEmptyAtZero>);
}

// ---- 画素の処理 ----

inline void premultiply(const cv::Mat& src, cv::Mat& dst) {
  dst.create(src.size(), CV_8UC4);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < src.rows; y++) {
    const Vec4b* s = src.ptr<Vec4b>(y);
    Vec4b* d       = dst.ptr<Vec4b>(y);
    for(int x = 0; x < src.cols; x++) {
      const int a = s[x][3];
      d[x]        = Vec4b(uint8_t((s[x][0] * a + 127) / 255), uint8_t((s[x][1] * a + 127) / 255), uint8_t((s[x][2] * a + 127) / 255), uint8_t(a));
    }
  }
}

inline void unpremultiply(cv::Mat& m) {
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    Vec4b* d = m.ptr<Vec4b>(y);
    for(int x = 0; x < m.cols; x++) {
      const int a = d[x][3];
      if(a == 0 || a == 255) continue;
      for(int i = 0; i < 3; i++) d[x][i] = uint8_t(std::min(255, (d[x][i] * 255 + a / 2) / a));
    }
  }
}

inline void scale_alpha(cv::Mat& m, float k) {
  if(k >= 1.0f) return;
  const int q = int(clamp01(k) * 256);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    Vec4b* d = m.ptr<Vec4b>(y);
    for(int x = 0; x < m.cols; x++) d[x][3] = uint8_t((d[x][3] * q) >> 8);
  }
}

// 順番マップ v(x,y)∈[0,1] の小さい画素から順に現す。soft は境界のぼけ幅(順番の単位)。
// edge(px, k) は境界付近の画素の色を変える(k: 1=境界の直前, 0=十分に現れた)
template <class Order, class Edge> void reveal(Ctx& c, float soft, const Order& order, float edge_width, const Edge& edge) {
  soft           = std::max(soft, 1e-4f);
  const float ew = std::max(edge_width, 0.0f);
  const float th = c.t * (1.0f + soft + ew);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < c.out.rows; y++) {
    Vec4b* d = c.out.ptr<Vec4b>(y);
    for(int x = 0; x < c.out.cols; x++) {
      const float v = order(x, y);
      const float a = clamp01((th - v) / soft);
      if(a < 1.0f) d[x][3] = uint8_t(d[x][3] * a + 0.5f);
      if(ew > 0.0f && a > 0.0f) {
        const float k = 1.0f - clamp01((th - v - soft) / ew);
        if(k > 0.0f) edge(d[x], k);
      }
    }
  }
}
template <class Order> void reveal(Ctx& c, float soft, const Order& order) {
  reveal(c, soft, order, 0.0f, [](Vec4b&, float) {});
}

// 逆写像で変形する。map(x, y) は出力の画素が参照する入力座標を返す
template <class Map> void warp(Ctx& c, const Map& map, int border = cv::BORDER_CONSTANT) {
  cv::Mat mx(c.src.size(), CV_32F), my(c.src.size(), CV_32F), pm;
#pragma omp parallel for schedule(static)
  for(int y = 0; y < mx.rows; y++) {
    float* px = mx.ptr<float>(y);
    float* py = my.ptr<float>(y);
    for(int x = 0; x < mx.cols; x++) {
      const cv::Point2f s = map(x, y);
      px[x]               = s.x;
      py[x]               = s.y;
    }
  }
  premultiply(c.src, pm);
  cv::remap(pm, c.out, mx, my, cv::INTER_LINEAR, border);
  unpremultiply(c.out);
}

// 方向を表す単位ベクトルと、画像全体をその方向に射影したときの範囲
struct Axis {
  float dx, dy, lo, len;
  Axis(float deg, int w, int h) {
    const float r = deg * PI / 180.0f;
    dx            = std::cos(r);
    dy            = std::sin(r);
    lo            = std::min(0.0f, dx * (w - 1)) + std::min(0.0f, dy * (h - 1));
    len           = std::max(std::abs(dx) * (w - 1) + std::abs(dy) * (h - 1), 1.0f);
  }
  float pos(int x, int y) const { return x * dx + y * dy - lo; } // 0..len
  float at(int x, int y) const { return pos(x, y) / len; }       // 0..1
};

// 値ノイズ(0..1)
inline float noise(float x, float y, int seed) {
  const int ix = (int)std::floor(x), iy = (int)std::floor(y);
  const float fx_ = smooth(x - ix), fy_ = smooth(y - iy);
  const float a = fx::hash01(ix, iy, seed), b = fx::hash01(ix + 1, iy, seed), d = fx::hash01(ix, iy + 1, seed), e = fx::hash01(ix + 1, iy + 1, seed);
  return (a + (b - a) * fx_) * (1 - fy_) + (d + (e - d) * fx_) * fy_;
}
inline float fbm(float x, float y, int seed, int octaves = 4) {
  float sum = 0, amp = 0.5f, norm = 0;
  for(int i = 0; i < octaves; i++) {
    sum += noise(x, y, seed + i) * amp;
    norm += amp;
    x *= 2;
    y *= 2;
    amp *= 0.5f;
  }
  // 中央に寄る分布を引き伸ばして 0..1 をほぼ使い切る
  return clamp01((sum / norm - 0.5f) * 1.8f + 0.5f);
}

inline void mix_rgb(Vec4b& d, const Vec4b& c, float k) {
  for(int i = 0; i < 3; i++) d[i] = cv::saturate_cast<uint8_t>(d[i] + (c[i] - d[i]) * k);
}
inline void add_rgb(Vec4b& d, const Vec4b& c, float k) {
  for(int i = 0; i < 3; i++) d[i] = cv::saturate_cast<uint8_t>(d[i] + c[i] * k);
}

// 上下左右に透明の余白を足したキャンバス(中心は変わらない)
inline cv::Mat padded(const cv::Mat& src, int px, int py) {
  cv::Mat m;
  cv::copyMakeBorder(src, m, py, py, px, px, cv::BORDER_CONSTANT, cv::Scalar::all(0));
  return m;
}
inline int pad_px(int size, float percent) { return std::min(int(size * std::max(percent, 0.0f) / 100.0f), 2000); }

// 乗算済みアルファの画像同士の「上に重ねる」合成
inline void over_pm(Vec4b& d, const Vec4b& s, float k = 1.0f) {
  const float inv = 1.0f - s[3] * k / 255.0f;
  for(int i = 0; i < 4; i++) d[i] = cv::saturate_cast<uint8_t>(s[i] * k + d[i] * inv);
}

void register_wipes();
void register_patterns();
void register_optics();
void register_move();
void register_warps();
void register_cards();
void register_pieces();

} // namespace tr
