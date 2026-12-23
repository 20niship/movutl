// 色・ぼかし・光を伴う切り替え
#include "tr_common.hpp"

namespace tr {
namespace {

void fade_color(Ctx& c) {
  const Vec4b col = c.color("color", Vec4b(255, 255, 255, 255));
  const float a = clamp01(c.t * 2), k = 1 - clamp01(c.t * 2 - 1);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < c.h(); y++) {
    Vec4b* d = c.out.ptr<Vec4b>(y);
    for(int x = 0; x < c.w(); x++) {
      mix_rgb(d[x], col, k);
      d[x][3] = uint8_t(d[x][3] * a);
    }
  }
}

void pixelize_in(Ctx& c) {
  const int steps = std::max((int)c.num("steps", 12), 1);
  const float u   = std::ceil((1 - c.t) * steps) / steps;
  const int block = std::max((int)(1 + (c.num("max_block", 96) - 1) * u), 1);
  cv::Mat pm, small;
  premultiply(c.src, pm);
  cv::resize(pm, small, cv::Size(std::max(c.w() / block, 1), std::max(c.h() / block, 1)), 0, 0, cv::INTER_AREA);
  cv::resize(small, c.out, c.out.size(), 0, 0, cv::INTER_NEAREST);
  unpremultiply(c.out);
  scale_alpha(c.out, c.t * 3);
}

// 半径 r の平均化ぼかし。大きい半径は縮小してから掛ける
void soft_blur(const cv::Mat& src, cv::Mat& dst, float r) {
  const int down = std::clamp((int)(r / 6), 1, 8);
  cv::Mat small, tmp;
  cv::resize(src, small, cv::Size(std::max(src.cols / down, 1), std::max(src.rows / down, 1)), 0, 0, cv::INTER_AREA);
  const int k = std::max((int)(r / down), 0) * 2 + 1;
  cv::blur(small, tmp, cv::Size(k, k));
  cv::blur(tmp, small, cv::Size(k, k));
  cv::resize(small, dst, src.size(), 0, 0, cv::INTER_LINEAR);
}

void blur_in(Ctx& c) {
  const float r = c.num("max_radius", 60) * (1 - c.t);
  const int pad = std::min((int)r, 500);
  cv::Mat pm;
  premultiply(c.check("expand", true) ? padded(c.src, pad, pad) : c.src, pm);
  cv::Mat res;
  soft_blur(pm, res, r);
  unpremultiply(res);
  scale_alpha(res, c.t * 2);
  if(res.size() == c.out.size())
    res.copyTo(c.out);
  else
    c.out = res;
}

void cross_zoom(Ctx& c) {
  const float strength = c.num("strength", 60) / 100 * (1 - c.t);
  const float cx = c.w() * c.num("cx", 50) / 100, cy = c.h() * c.num("cy", 50) / 100;
  cv::Mat pm, base;
  premultiply(c.src, pm);
  const int down = std::max(c.w(), c.h()) > 640 ? 2 : 1;
  cv::resize(pm, base, cv::Size(std::max(c.w() / down, 1), std::max(c.h() / down, 1)), 0, 0, cv::INTER_AREA);
  // 2回に分けて掛けると、少ないサンプル数でも段差が出ない
  auto zoom_pass = [&](const cv::Mat& in, float step, int n) {
    cv::Mat acc(in.size(), CV_32FC4, cv::Scalar::all(0)), tmp;
    for(int i = 0; i < n; i++) {
      const double s = 1.0 + step * i;
      const cv::Matx23d m(s, 0, cx / down * (1 - s), 0, s, cy / down * (1 - s));
      cv::warpAffine(in, tmp, m, in.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);
      cv::accumulate(tmp, acc);
    }
    cv::Mat out;
    acc.convertTo(out, CV_8U, 1.0 / n);
    return out;
  };
  cv::Mat res = zoom_pass(zoom_pass(base, strength / 6, 6), strength / 36, 6);
  cv::resize(res, c.out, c.out.size(), 0, 0, cv::INTER_LINEAR);
  unpremultiply(c.out);
  scale_alpha(c.out, c.t * 1.6f);
}

void light_wipe(Ctx& c) {
  const int shape   = c.choice("shape", 0);
  const Vec4b col   = c.color("color", Vec4b(255, 220, 140, 255));
  const float power = c.num("intensity", 100) / 100;
  const float width = std::max(c.num("width", 15) / 100, 0.001f);
  const float cx = c.w() / 2.0f, cy = c.h() / 2.0f;
  const float R = std::max(shape == 1 ? std::sqrt(cx * cx + cy * cy) : cx + cy, 1.0f);
  const Axis a(c.num("angle", 0), c.w(), c.h());
  auto order = [&](int x, int y) {
    if(shape == 0) return a.at(x, y);
    if(shape == 1) return std::sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy)) / R;
    return (std::abs(x - cx) + std::abs(y - cy)) / R;
  };
  reveal(c, 0.02f, order, width, [&](Vec4b& d, float k) { add_rgb(d, col, k * k * power * 1.5f); });
}

void burn_through(Ctx& c) {
  const float scale = std::max(c.num("scale", 160), 2.0f);
  const float width = std::max(c.num("width", 14) / 100, 0.001f);
  const Vec4b col   = c.color("edge_color", Vec4b(255, 120, 20, 255));
  const int seed    = (int)c.num("seed", 2);
  // 縁の外側は焦げ茶、境界に近いほど明るく燃える
  reveal(
    c, 0.01f, [&](int x, int y) { return fbm(x / scale, y / scale, seed, 5); }, width,
    [&](Vec4b& d, float k) {
      mix_rgb(d, Vec4b(40, 15, 5, 255), clamp01(k * 2));
      mix_rgb(d, col, clamp01(k * 2.5f - 1.2f));
      add_rgb(d, Vec4b(255, 230, 120, 255), clamp01(k * 5 - 4));
    });
}

void glitch_in(Ctx& c) {
  const float u     = 1 - c.t;
  const int bh      = std::max((int)c.num("block", 36), 1);
  const float amp   = c.num("strength", 60) / 100 * c.w() * u;
  const int seed    = (int)(c.sec * std::max(c.num("speed", 15), 0.0f)) + (int)(u * 7);
  const float split = c.num("split", 24) * u;
#pragma omp parallel for schedule(static)
  for(int y = 0; y < c.h(); y++) {
    const int band    = y / bh;
    const float r     = fx::hash01(band, seed, 11);
    const int shift   = r < 0.6f ? (int)((fx::hash01(band, seed, 12) - 0.5f) * amp) : 0;
    const bool hidden = fx::hash01(band, seed / 2, 13) > c.t * 1.8f;
    const Vec4b* s    = c.src.ptr<Vec4b>(y);
    Vec4b* d          = c.out.ptr<Vec4b>(y);
    for(int x = 0; x < c.w(); x++) {
      const int sx = x - shift, sp = (int)split;
      auto at        = [&](int i) { return i >= 0 && i < c.w() ? s[i] : Vec4b(0, 0, 0, 0); };
      const Vec4b r_ = at(sx - sp), g_ = at(sx), b_ = at(sx + sp);
      const uint8_t a = std::max({r_[3], g_[3], b_[3]});
      d[x]            = Vec4b(r_[3] ? r_[0] : 0, g_[3] ? g_[1] : 0, b_[3] ? b_[2] : 0, hidden ? 0 : a);
    }
  }
}

void tv_off(Ctx& c) {
  const float u    = 1 - c.t;
  const float glow = c.num("glow", 100) / 100;
  // 前半は縦に潰れて横線になり、後半は線が中央へ縮む
  const float sy    = std::max(1 - smooth(u / 0.6f), 3.0f / std::max(c.h(), 3));
  const float sx    = std::max(1 - smooth((u - 0.6f) / 0.4f), 0.002f);
  const float white = clamp01(smooth(u / 0.6f) * glow);
  cv::Mat pm, res;
  premultiply(c.src, pm);
  const cv::Matx23d m(sx, 0, (1 - sx) * (c.w() - 1) / 2.0, 0, sy, (1 - sy) * (c.h() - 1) / 2.0);
  cv::warpAffine(pm, res, m, pm.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT);
  unpremultiply(res);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < res.rows; y++) {
    Vec4b* d = res.ptr<Vec4b>(y);
    for(int x = 0; x < res.cols; x++) mix_rgb(d[x], Vec4b(235, 245, 255, 255), white);
  }
  if(glow > 0) {
    cv::Mat halo;
    premultiply(res, pm);
    soft_blur(pm, halo, 24 * clamp01(u * 2));
#pragma omp parallel for schedule(static)
    for(int y = 0; y < pm.rows; y++) {
      Vec4b* d       = pm.ptr<Vec4b>(y);
      const Vec4b* h = halo.ptr<Vec4b>(y);
      for(int x = 0; x < pm.cols; x++)
        for(int i = 0; i < 4; i++) d[x][i] = cv::saturate_cast<uint8_t>(d[x][i] + h[x][i] * glow * u * 1.5f);
    }
    unpremultiply(pm);
    res = pm;
  }
  res.copyTo(c.out);
  scale_alpha(c.out, c.t * 5);
}

void hidden_box(Ctx& c) {
  const Vec4b col   = c.color("color", Vec4b(255, 80, 60, 255));
  const int dir     = c.choice("direction", 0);
  const float delay = std::clamp(c.num("delay", 20) / 100, 0.0f, 0.9f);
  // 矩形の先端(front)が通り過ぎてから、遅れて後端(tail)が画像を現していく
  const float front = smooth(c.t / (1 - delay));
  const float tail  = smooth((c.t - delay) / (1 - delay));
  const float deg[] = {0, 180, 90, 270};
  const Axis a(deg[std::clamp(dir, 0, 3)], c.w(), c.h());
#pragma omp parallel for schedule(static)
  for(int y = 0; y < c.h(); y++) {
    Vec4b* d = c.out.ptr<Vec4b>(y);
    for(int x = 0; x < c.w(); x++) {
      const float v = a.pos(x, y) / (a.len + 1);
      if(v < tail) continue;
      if(v < front)
        d[x] = col;
      else
        d[x][3] = 0;
    }
  }
}

} // namespace

void register_optics() {
  add<fade_color>("色を経由するフェード", "指定色に染まりながら現れる", fx::color("color", "経由する色", 255, 255, 255));
  add<pixelize_in>("モザイク切り替え", "粗いモザイクから現れる", fx::num("max_block", "最大の粗さ(px)", 96, 1, 1000), fx::num("steps", "段階数", 12, 1, 100));
  add<blur_in>("ぼかし切り替え", "ピンぼけから現れる", fx::num("max_radius", "最大半径(px)", 60, 0, 500), fx::check("expand", "外へ広がる", true));
  add<cross_zoom>("ズームブラー切り替え", "強いズームブラーを伴って現れる", fx::num("strength", "強さ(%)", 60, 0, 300), fx::num("cx", "中心X(%)", 50, -50, 150), fx::num("cy", "中心Y(%)", 50, -50, 150));
  add<light_wipe>("光のワイプ", "光りながら形が開く", fx::choice("shape", "形", 0, "直線|円|ひし形"), fx::color("color", "光の色", 255, 220, 140), fx::num("intensity", "光の強さ(%)", 100, 0, 400), fx::num("width", "光の幅(%)", 15, 0, 100), fx::num("angle", "角度(直線)", 15, -360, 360));
  add<burn_through>("燃え広がり", "焦げ穴が広がる(アウトで燃えて消える)", fx::num("scale", "模様の大きさ(px)", 160, 2, 2000), fx::num("width", "焼ける縁の幅(%)", 14, 0, 100), fx::color("edge_color", "炎の色", 255, 120, 20), fx::num("seed", "乱数の種", 2, 0, 9999));
  add<glitch_in>("グリッチ切り替え", "ブロックずれと色割れで現れる", fx::num("strength", "ずれ(%)", 60, 0, 200), fx::num("block", "帯の高さ(px)", 36, 1, 500), fx::num("split", "色割れ(px)", 24, 0, 300), fx::num("speed", "切り替え速度(回/秒)", 15, 0, 60));
  add<tv_off>("テレビ消灯", "横線に潰れて消える(アウト向き)", fx::num("glow", "発光(%)", 100, 0, 300));
  add<hidden_box, false>("図形に隠れて登場", "走る矩形の後ろから現れる", fx::color("color", "矩形の色", 255, 80, 60), fx::choice("direction", "進む向き", 0, "右へ|左へ|下へ|上へ"), fx::num("delay", "後端の遅れ(%)", 20, 0, 90));
}

} // namespace tr
