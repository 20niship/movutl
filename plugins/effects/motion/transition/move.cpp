// 画像そのものが動いて現れる
#include "tr_common.hpp"

namespace tr {
namespace {

// "左から|右から|上から|下から" の向き(出発位置の方向)
cv::Point2f from_dir(int d) { return d == 0 ? cv::Point2f(-1, 0) : d == 1 ? cv::Point2f(1, 0) : d == 2 ? cv::Point2f(0, -1) : cv::Point2f(0, 1); }

// 乗算済みアルファで扱うアフィン変換。結果は通常のアルファに戻す
cv::Mat affine(const cv::Mat& src, const cv::Matx23d& m, cv::Size size) {
  cv::Mat pm, res;
  premultiply(src, pm);
  cv::warpAffine(pm, res, m, size, cv::INTER_LINEAR, cv::BORDER_CONSTANT);
  unpremultiply(res);
  return res;
}

void slide(Ctx& c) {
  const cv::Point2f d = from_dir(c.choice("direction", 0));
  float dist          = c.num("distance", 0);
  if(dist <= 0) dist = std::abs(d.x) * c.w() + std::abs(d.y) * c.h();
  const float off = std::min(dist, 4000.0f) * (1 - c.t);
  const bool out  = c.check("expand", true); // 元の枠の外側も見せる
  const int px = out ? std::min((int)std::ceil(std::abs(d.x) * off), 2000) : 0, py = out ? std::min((int)std::ceil(std::abs(d.y) * off), 2000) : 0;
  cv::Mat res = affine(c.src, cv::Matx23d(1, 0, px + d.x * off, 0, 1, py + d.y * off), cv::Size(c.w() + px * 2, c.h() + py * 2));
  if(c.check("fade", false)) scale_alpha(res, c.t);
  if(res.size() == c.out.size())
    res.copyTo(c.out);
  else
    c.out = res;
}

void push(Ctx& c) {
  const cv::Point2f d = from_dir(c.choice("direction", 0));
  const Vec4b col     = c.color("color", Vec4b(40, 40, 60, 255));
  const int ox = (int)std::lround(d.x * c.w() * (1 - c.t)), oy = (int)std::lround(d.y * c.h() * (1 - c.t));
  // 画像が入ってきた分だけ、色の板が反対側へ押し出される
#pragma omp parallel for schedule(static)
  for(int y = 0; y < c.h(); y++) {
    Vec4b* r     = c.out.ptr<Vec4b>(y);
    const int sy = y - oy;
    for(int x = 0; x < c.w(); x++) {
      const int sx = x - ox;
      r[x]         = sx >= 0 && sx < c.w() && sy >= 0 && sy < c.h() ? c.src.at<Vec4b>(sy, sx) : col;
    }
  }
}

void slice_slide(Ctx& c) {
  const int n         = std::max((int)c.num("count", 8), 1);
  const bool vertical = c.choice("direction", 0) == 1;
  const float stagger = clamp01(c.num("stagger", 30) / 100);
  const int span = vertical ? c.w() : c.h(), len = vertical ? c.h() : c.w();
#pragma omp parallel for schedule(static)
  for(int y = 0; y < c.h(); y++) {
    Vec4b* r = c.out.ptr<Vec4b>(y);
    for(int x = 0; x < c.w(); x++) {
      const int i    = (int)((int64_t)(vertical ? x : y) * n / span);
      const float lt = smooth(clamp01(c.t * (1 + stagger) - stagger * (n > 1 ? float(i) / (n - 1) : 0)));
      const int off  = (int)std::lround(len * (1 - lt)) * (i & 1 ? 1 : -1);
      const int sx = vertical ? x : x - off, sy = vertical ? y - off : y;
      r[x] = sx >= 0 && sx < c.w() && sy >= 0 && sy < c.h() ? c.src.at<Vec4b>(sy, sx) : Vec4b(0, 0, 0, 0);
    }
  }
}

void rotate_scale(Ctx& c) {
  const float start = std::max(c.num("scale", 0) / 100, 0.0f);
  const float s     = std::max(start + (1 - start) * c.t, 0.001f);
  const float ang   = c.num("turns", 1) * 2 * PI * (1 - c.t);
  const float cx = c.w() * c.num("cx", 50) / 100, cy = c.h() * c.num("cy", 50) / 100;
  const float a = s * std::cos(ang), b = s * std::sin(ang);
  affine(c.src, cv::Matx23d(a, -b, cx - a * cx + b * cy, b, a, cy - b * cx - a * cy), c.src.size()).copyTo(c.out);
  scale_alpha(c.out, c.t * 2);
}

void roll(Ctx& c) {
  const bool vertical = c.choice("axis", 0) == 0;
  const int size      = vertical ? c.h() : c.w();
  const float turns   = std::max((float)std::lround(c.num("turns", 3)), 1.0f); // 整数回転で元の位置に戻る
  const float off     = turns * size * (1 - c.t);
  cv::Mat pm, moved(c.src.size(), CV_8UC4);
  premultiply(c.src, pm);
  const int o = ((int)std::lround(off) % size + size) % size;
  for(int i = 0; i < 2; i++) {
    const int len = i == 0 ? size - o : o;
    if(len <= 0) continue;
    const int from = i == 0 ? 0 : size - o, to = i == 0 ? o : 0;
    if(vertical)
      pm.rowRange(from, from + len).copyTo(moved.rowRange(to, to + len));
    else
      pm.colRange(from, from + len).copyTo(moved.colRange(to, to + len));
  }
  // 回転が速いうちは流れる向きにぼかす
  const int k = std::min((int)(c.num("blur", 40) * (1 - c.t)), size) | 1;
  cv::blur(moved, c.out, vertical ? cv::Size(1, k) : cv::Size(k, 1));
  unpremultiply(c.out);
  scale_alpha(c.out, c.t * 4);
}

void melt(Ctx& c) {
  const int bar   = std::max((int)c.num("bar_width", 16), 1);
  const float amp = std::max(c.num("amplitude", 100) / 100, 0.0f);
  const int seed  = (int)c.num("seed", 0);
  const float u   = 1 - c.t;
  std::vector<float> dy(c.w() / bar + 2);
  float r = fx::hash01(0, 0, seed);
  for(size_t i = 0; i < dy.size(); i++) {
    r              = clamp01(r + (fx::hash01((int)i, 1, seed) - 0.5f) * 0.5f); // 隣の列となめらかにずらす
    const float lt = clamp01(u * (1 + amp) - r * amp);
    dy[i]          = lt * lt * c.h();
  }
  warp(c, [&](int x, int y) {
    const float sy = y - dy[x / bar];
    return cv::Point2f((float)x, sy < -0.5f ? -10.0f : sy);
  });
}

void curtain(Ctx& c) {
  const bool rise   = c.choice("style", 0) == 1;
  const float folds = std::max(c.num("folds", 8), 0.0f);
  const float shade = clamp01(c.num("shade", 60) / 100);
  const float open  = 1 - c.t; // 開き具合
  const float cover = std::max(1 - open, 0.001f);
  const int w = c.w(), h = c.h();
  // 布が畳まれて端に寄る: 見えている幅に画像全体(片側)を詰め込む
  warp(c, [&](int x, int y) {
    if(rise) {
      const float limit = h * cover * (1 + 0.08f * open * std::sin(x * folds * 2 * PI / w));
      return cv::Point2f((float)x, y < limit ? y / limit * (h - 1) : -10.0f);
    }
    const bool right  = x >= w / 2;
    const float d     = right ? w - 1 - x : x;
    const float limit = w / 2.0f * cover * (1 + 0.15f * open * y / h); // 裾は少し遅れて開く
    if(d > limit) return cv::Point2f(-10.0f, -10.0f);
    const float sx = std::min(d / limit, 1.0f) * (w / 2.0f);
    return cv::Point2f(right ? w - 1 - sx : sx, (float)y);
  });
#pragma omp parallel for schedule(static)
  for(int y = 0; y < h; y++) {
    Vec4b* d = c.out.ptr<Vec4b>(y);
    for(int x = 0; x < w; x++) {
      const float u = (rise ? float(y) / h : float(std::min(x, w - 1 - x)) / w) / cover;
      const float k = 1 - shade * clamp01(open * 2) * (0.5f + 0.5f * std::sin(u * folds * 2 * PI));
      for(int i = 0; i < 3; i++) d[x][i] = uint8_t(d[x][i] * clamp01(k));
    }
  }
}

} // namespace

void register_move() {
  const auto dir = fx::choice("direction", "どこから", 0, "左から|右から|上から|下から");
  add<slide, false>("スライド切り替え", "枠の外から滑り込む", dir, fx::num("distance", "距離(px, 0=画像の大きさ)", 0, 0, 4000), fx::check("expand", "枠の外も表示", true), fx::check("fade", "同時にフェード", false));
  add<push, false>("押し出し", "色の板を押し出して入れ替わる", dir, fx::color("color", "押し出される板の色", 40, 40, 60));
  add<slice_slide>("スライススライド", "分割した帯が交互に滑り込む", fx::num("count", "分割数", 8, 1, 100), fx::choice("direction", "帯の向き", 0, "横帯|縦帯"), fx::num("stagger", "時間差(%)", 30, 0, 100));
  add<rotate_scale>("回転拡縮", "回りながら拡大/縮小して現れる", fx::num("turns", "回転数", 1, -20, 20, 0.1f), fx::num("scale", "開始の大きさ(%)", 0, 0, 1000), fx::num("cx", "中心X(%)", 50, -50, 150), fx::num("cy", "中心Y(%)", 50, -50, 150));
  add<roll, false>("ロール", "縦横に回り流れて止まる", fx::choice("axis", "向き", 0, "縦|横"), fx::num("turns", "回転数", 3, 1, 30, 0.1f), fx::num("blur", "流れのぼけ(px)", 40, 0, 500));
  add<melt>("溶け落ち", "列ごとに流れ落ちる(アウトで溶けて消える)", fx::num("bar_width", "列の幅(px)", 16, 1, 500), fx::num("amplitude", "ばらつき(%)", 100, 0, 500), fx::num("seed", "乱数の種", 0, 0, 9999));
  add<curtain>("カーテン", "画像の幕が閉じる/下りる(アウトで開く)", fx::choice("style", "動き", 0, "左右の幕|上へ上がる幕"), fx::num("folds", "ひだの数", 8, 0, 60), fx::num("shade", "ひだの陰影(%)", 60, 0, 100));
}

} // namespace tr
