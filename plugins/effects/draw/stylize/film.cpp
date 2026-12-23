// フィルム・素材・仕上げ: 古いフィルム、テクニカラー、焼け、アクリル、グランジ、墨にじみ、手描き、美肌、局所トーン、ネオン、インパクト
#include "common.hpp"

namespace st {
namespace {

bool old_film(void*, FilterInData* f, const Prop& p) {
  const float scratch = num(p, "scratch", 50, 0, 100) / 100;
  const float flicker = num(p, "flicker", 30, 0, 100) / 100;
  const float weave_  = num(p, "weave", 4, 0, 100);
  const float sepia   = num(p, "sepia", 80, 0, 100) / 100;
  const int tick      = (int)(fx::time_sec(f) * 18);
  Mat img             = input(f);
  const Mat src       = img.clone();
  const float ox = (fx::hash01(tick, 1) - 0.5f) * 2 * weave_, oy = (fx::hash01(tick, 2) - 0.5f) * 2 * weave_;
  const float gain = 1 + (fx::hash01(tick, 3) - 0.5f) * flicker;
  const float hw = img.cols / 2.0f, hh = img.rows / 2.0f;
  each(img, [&](Px& c, int x, int y) {
    Px s          = sample(src, x + ox, y + oy);
    const float l = lumaf(s) * 255;
    mix_rgb(s, {std::min(255.0f, l * 1.08f + 14), l * 0.95f + 8, l * 0.74f}, sepia);
    const float vx = (x - hw) / hw, vy = (y - hh) / hh;
    const float v     = 1 - 0.28f * std::min(1.5f, vx * vx + vy * vy);
    const float grain = (fx::hash01(x, y, tick + 11) - 0.5f) * 30;
    for(int i = 0; i < 3; i++) c[i] = u8(s[i] * gain * v + grain);
    c[3] = s[3];
  });
  // 縦の傷とゴミ
  const int lines = (int)(scratch * 8);
  for(int i = 0; i < lines; i++) {
    if(fx::hash01(i, tick / 3, 21) > 0.7f) continue;
    const float x = fx::hash01(i, tick / 3, 22) * img.cols + (fx::hash01(i, tick, 23) - 0.5f) * 6;
    const float v = fx::hash01(i, tick / 3, 24) > 0.5f ? 235 : 30;
    for(int y = 0; y < img.rows; y++) {
      const int xi = (int)(x + (noise(y / 90.0f, (float)i, tick) - 0.5f) * 4);
      if(xi >= 0 && xi < img.cols && noise(y / 40.0f, (float)i, tick + 5) > 0.3f) mix_rgb(img.ptr<Px>(y)[xi], {v, v, v}, 0.55f);
    }
  }
  const int dust = (int)(scratch * 60);
  for(int i = 0; i < dust; i++) {
    const cv::Point q((int)(fx::hash01(i, tick, 31) * img.cols), (int)(fx::hash01(i, tick, 32) * img.rows));
    const Px u = at(img, q.x, q.y);
    if(u[3] == 0) continue;
    const float r = fx::hash01(i, tick, 33);
    cv::ellipse(img, q, {1 + (int)(r * r * 5), 1 + (int)(r * 2)}, fx::hash01(i, tick, 34) * 180, 0, 360, cv::Scalar(20, 16, 12, u[3]), -1, cv::LINE_AA);
  }
  return true;
}

bool technicolor(void*, FilterInData* f, const Prop& p) {
  const float amount = num(p, "amount", 100, 0, 100) / 100;
  const int mode     = fx::get_choice(p, "mode", 0);
  Mat img            = input(f);
  each(img, [&](Px& c, int, int) {
    const float r = c[0] / 255.0f, g = c[1] / 255.0f, b = c[2] / 255.0f;
    cv::Vec3f o;
    if(mode == 0) { // 2色法: 赤と青緑の2版
      const float red = r, cyan = (g + b) / 2;
      o = {red * 1.1f - cyan * 0.1f, cyan * 0.9f + red * 0.08f, cyan * 0.82f + red * 0.05f};
    } else { // 3色法: 各版を他の色の明るさで締めて彩度を上げる
      o = {r * (1.6f - 0.6f * (g + b) / 2) - (g + b - 2 * r) * 0.1f, g * (1.45f - 0.45f * (r + b) / 2) - (r + b - 2 * g) * 0.1f, b * (1.45f - 0.45f * (r + g) / 2) - (r + g - 2 * b) * 0.1f};
    }
    for(int i = 0; i < 3; i++) {
      float v = clamp01(o[i]);
      v       = v * 0.6f + v * v * (3 - 2 * v) * 0.4f;
      c[i]    = u8(c[i] + (v * 255 - c[i]) * amount);
    }
  });
  return true;
}

bool film_burn(void*, FilterInData* f, const Prop& p) {
  const float amount = num(p, "amount", 45, 0, 100) / 100;
  const float speed  = num(p, "speed", 10, -200, 200) / 100;
  const int seed     = inum(p, "seed", 3, 0, 100000);
  const auto color   = col(p, "color", 255, 130, 20);
  Mat img            = input(f);
  const float t      = fx::time_sec(f);
  const float level  = clamp01(amount + speed * t);
  Mat heat(std::max(1, img.rows / 4), std::max(1, img.cols / 4), CV_32F);
  const float sc = 5.0f / std::max(heat.cols, heat.rows);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < heat.rows; y++)
    for(int x = 0; x < heat.cols; x++) {
      const float u = (x + 0.5f) / heat.cols * 2 - 1, v = (y + 0.5f) / heat.rows * 2 - 1;
      const float edge     = std::max(std::abs(u), std::abs(v)); // 端ほど焼けやすい
      heat.at<float>(y, x) = fbm(x * sc + t * 0.2f, y * sc, seed, 5) * 1.2f + edge * edge * 0.3f;
    }
  const Mat h    = grow(heat, img.size());
  const float th = 1.45f - level * 1.45f;
  each(img, [&](Px& c, int x, int y) {
    const float d = h.at<float>(y, x) - th + (noise(x / 5.0f, y / 5.0f, seed + 1) - 0.5f) * 0.04f;
    if(d < -0.18f) return;
    if(d < 0) { // 熱で色づく外周
      const float k = (d + 0.18f) / 0.18f;
      for(int i = 0; i < 3; i++) c[i] = u8(c[i] * (1 - k * k * 0.5f) + color[i] * k * k);
    } else if(d < 0.12f) { // 白熱した帯
      const float k = d / 0.12f;
      mix_rgb(c, color + (cv::Vec3f(255, 250, 215) - color) * (1 - std::abs(k - 0.35f) * 1.5f), 1.0f);
    } else { // 焦げて黒くなった中心
      const float k = clamp01((d - 0.12f) / 0.1f);
      mix_rgb(c, color * 0.6f * (1 - k) + cv::Vec3f(18, 6, 2) * k, 1.0f);
    }
  });
  return true;
}

bool acrylic(void*, FilterInData* f, const Prop& p) {
  const float radius  = num(p, "blur", 18, 0, 200);
  const auto tint     = fx::get_color(p, "color", mu::Vec4b(180, 210, 255, 90));
  const float noise_  = num(p, "noise", 12, 0, 100);
  const float opacity = num(p, "opacity", 90, 0, 100) / 100;
  Mat img             = input(f);
  Mat soft            = blur_rgba(img, radius);
  const float ta      = tint[3] / 255.0f;
  each(img, [&](Px& c, int x, int y) {
    Px s = soft.ptr<Px>(y)[x];
    mix_rgb(s, rgb(tint), ta);
    const float n = (fx::hash01(x, y, 5) - 0.5f) * 2 * noise_;
    // 左上が明るい縁の光を入れて板状に見せる
    const float gloss = 22 * clamp01(1 - (x + y * 1.5f) / (img.cols * 0.9f + 1));
    for(int i = 0; i < 3; i++) c[i] = u8(s[i] + n + gloss);
    c[3] = u8(c[3] * opacity);
  });
  return true;
}

bool grunge(void*, FilterInData* f, const Prop& p) {
  const float scale = num(p, "scale", 60, 4, 1000);
  const float rough = num(p, "roughness", 40, 0, 100) / 100;
  const float thres = num(p, "threshold", 40, 0, 100) / 100;
  const bool keep   = fx::get_check(p, "keep_color", false);
  const int seed    = inum(p, "seed", 2, 0, 100000);
  const auto ink = col(p, "ink", 40, 30, 26), paper = col(p, "paper", 214, 198, 165);
  Mat img          = input(f);
  const Mat g      = gray_on_white(img);
  const Mat bigm   = field(img.size(), 4, [&](float x, float y) { return fbm(x / scale, y / scale, seed, 4) - 0.5f; });
  const Mat speckm = field(img.size(), 2, [&](float x, float y) { return fbm(x / (scale * 0.12f + 1), y / (scale * 0.12f + 1), seed + 80, 3); });
  each(img, [&](Px& c, int x, int y) {
    const float big   = bigm.at<float>(y, x);
    const float fine  = noise(x / 2.5f, y / 2.5f, seed + 40) - 0.5f;
    const float speck = speckm.at<float>(y, x);
    const float v     = g.at<uint8_t>(y, x) / 255.0f + (big * 1.1f + fine * 0.7f) * rough;
    float cover       = clamp01((thres - v) * 8 + 0.5f);
    const float wear  = clamp01((speck - (0.78f - rough * 0.22f)) * 10); // かすれ
    cover *= 1 - wear;
    const cv::Vec3f base = paper * (1 + big * 0.35f + fine * 0.12f);
    const cv::Vec3f line = keep ? cv::Vec3f(c[0], c[1], c[2]) * 0.75f : ink;
    const cv::Vec3f o    = base + (line - base) * cover;
    c                    = Px(u8(o[0]), u8(o[1]), u8(o[2]), u8(c[3] * (1 - wear * rough * 0.7f)));
  });
  return true;
}

// ノイズによる変位で画素を読み直す
Mat displace(const Mat& src, float amp, float scale, int seed) {
  const int step = scale >= 12 ? 4 : (scale >= 4 ? 2 : 1);
  const Mat mx   = field(src.size(), step, [&](float x, float y) { return x + (noise(x / scale, y / scale, seed) - 0.5f) * 2 * amp; });
  const Mat my   = field(src.size(), step, [&](float x, float y) { return y + (noise(x / scale, y / scale, seed + 1) - 0.5f) * 2 * amp; });
  Mat r;
  cv::remap(src, r, mx, my, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0, 0));
  return r;
}

bool ink_bleed(void*, FilterInData* f, const Prop& p) {
  const float spread = num(p, "spread", 10, 0, 100);
  const float rough  = num(p, "roughness", 60, 0, 200) / 100;
  const int seed     = inum(p, "seed", 4, 0, 100000);
  Mat img            = pad_for_glow(f, input(f), (int)(spread * 1.5f) + 2);
  if(spread <= 0) return true;
  // 荒い変位と細かい繊維状の変位を重ねる
  Mat a        = displace(img, spread * rough, spread * 1.6f + 2, seed);
  a            = displace(a, spread * rough * 0.5f, 3.0f, seed + 7);
  const int k  = std::max(1, (int)spread) | 1;
  const Mat el = cv::getStructuringElement(cv::MORPH_ELLIPSE, {k, k});
  // にじみは不透明度が広がり、色は暗い方が勝つ
  Mat pm = a.clone();
  each(pm, [](Px& c, int, int) {
    for(int i = 0; i < 3; i++) c[i] = (uint8_t)(255 - (255 - c[i]) * c[3] / 255);
  });
  Mat dark, alpha;
  cv::erode(pm, dark, el);
  cv::dilate(alpha_of(a), alpha, el);
  cv::GaussianBlur(dark, dark, {0, 0}, spread * 0.25 + 0.5);
  cv::GaussianBlur(alpha, alpha, {0, 0}, spread * 0.2 + 0.5);
  each(a, [&](Px& c, int x, int y) {
    const Px& d    = dark.ptr<Px>(y)[x];
    const float al = c[3] / 255.0f, aa = alpha.at<uint8_t>(y, x) / 255.0f;
    const float fiber = 0.7f + 0.6f * noise(x / 4.0f, y / 4.0f, seed + 9);
    const float oa    = clamp01(al + (aa - al) * fiber);
    for(int i = 0; i < 3; i++) c[i] = u8(c[i] * al * 0.45f + d[i] * (1 - al * 0.45f));
    c[3] = u8(oa * 255);
  });
  output(f, a);
  return true;
}

bool squigglevision(void*, FilterInData* f, const Prop& p) {
  const float amp   = num(p, "amplitude", 5, 0, 100);
  const float scale = num(p, "scale", 22, 2, 500);
  const float fps   = num(p, "fps", 8, 0, 60);
  const int tick    = (int)std::floor(fx::time_sec(f) * fps);
  const Mat img     = pad_for_glow(f, input(f), (int)amp + 1);
  output(f, displace(img, amp * 1.6f, scale, 100 + tick * 13));
  return true;
}

bool skin_smooth(void*, FilterInData* f, const Prop& p) {
  const float amount = num(p, "amount", 80, 0, 100) / 100;
  const int radius   = inum(p, "radius", 8, 1, 60);
  const float range  = num(p, "hue_range", 50, 1, 100) / 100;
  const bool show    = fx::get_check(p, "show_mask", false);
  Mat img            = input(f);
  Mat rgb3, ycc;
  cv::cvtColor(img, rgb3, cv::COLOR_RGBA2RGB);
  cv::cvtColor(rgb3, ycc, cv::COLOR_RGB2YCrCb);
  // 肌色はCrCb平面上の一定の範囲に集まる
  Mat mask(img.size(), CV_8U);
  const float rr = 10 + 26 * range;
#pragma omp parallel for schedule(static)
  for(int y = 0; y < img.rows; y++)
    for(int x = 0; x < img.cols; x++) {
      const auto& v          = ycc.at<cv::Vec3b>(y, x);
      const float d          = std::hypot((v[1] - 153) / 1.1f, (float)(v[2] - 108));
      mask.at<uint8_t>(y, x) = u8((rr - d) * 255 / 8 + 128) * (v[0] > 40);
    }
  cv::GaussianBlur(mask, mask, {5, 5}, 0);
  // 縁を残す平滑化(自己ガイドのguided filter)を半分の解像度で行う
  Mat s = shrink(rgb3, 2), sf, mean, sq, var, a, b;
  s.convertTo(sf, CV_32F);
  const cv::Size k((radius / 2) * 2 + 1, (radius / 2) * 2 + 1);
  cv::boxFilter(sf, mean, CV_32F, k);
  cv::boxFilter(sf.mul(sf), sq, CV_32F, k);
  var = sq - mean.mul(mean);
  cv::divide(var, var + cv::Scalar::all(350), a);
  b = mean - a.mul(mean);
  cv::boxFilter(a, a, CV_32F, k);
  cv::boxFilter(b, b, CV_32F, k);
  const Mat ab = grow(a, img.size()), bb = grow(b, img.size());
  each(img, [&](Px& c, int x, int y) {
    const float m = mask.at<uint8_t>(y, x) / 255.0f;
    if(show) {
      mix_rgb(c, {255, 0, 255}, m * 0.7f);
      return;
    }
    if(m <= 0) return;
    const auto &va = ab.at<cv::Vec3f>(y, x), &vb = bb.at<cv::Vec3f>(y, x);
    for(int i = 0; i < 3; i++) c[i] = u8(c[i] + (va[i] * c[i] + vb[i] - c[i]) * m * amount);
  });
  return true;
}

bool clarity(void*, FilterInData* f, const Prop& p) {
  const float amount = num(p, "amount", 80, -100, 300) / 100;
  const float radius = num(p, "radius", 30, 1, 300);
  Mat img            = input(f);
  const Mat g = gray(img), mean = blur(g, radius);
  each(img, [&](Px& c, int x, int y) {
    const float v = g.at<uint8_t>(y, x), m = mean.at<uint8_t>(y, x);
    const float t   = v / 127.5f - 1;
    const float mid = 1 - t * t * t * t; // 白飛びと黒つぶれは避ける
    const float d   = (v - m) * amount * mid;
    for(int i = 0; i < 3; i++) c[i] = u8(c[i] + d);
  });
  return true;
}

bool neon_edge(void*, FilterInData* f, const Prop& p) {
  const float edge  = num(p, "edge", 100, 0, 500) / 100;
  const float glow  = num(p, "glow", 10, 0, 200);
  const float dim   = num(p, "bg_dim", 85, 0, 100) / 100;
  const auto color  = col(p, "color", 0, 240, 255);
  const bool source = fx::get_check(p, "source_color", false);
  Mat img           = pad_for_glow(f, input(f), (int)(glow * 2) + 2);
  Mat g = blur(gray(img), 0.8), a = blur(alpha_of(img), 0.8), gx, gy, mag, amag;
  cv::Scharr(g, gx, CV_32F, 1, 0);
  cv::Scharr(g, gy, CV_32F, 0, 1);
  cv::magnitude(gx, gy, mag);
  cv::Scharr(a, gx, CV_32F, 1, 0);
  cv::Scharr(a, gy, CV_32F, 0, 1);
  cv::magnitude(gx, gy, amag);
  cv::max(mag, amag, mag);
  Mat line;
  mag.convertTo(line, CV_8U, edge * 0.22, -12);
  const Mat halo = blur(line, glow * 0.6);
  const Mat src  = img.clone();
  each(img, [&](Px& c, int x, int y) {
    for(int i = 0; i < 3; i++) c[i] = u8(c[i] * (1 - dim));
    const float l = line.at<uint8_t>(y, x) / 255.0f, h = halo.at<uint8_t>(y, x) / 255.0f;
    cv::Vec3f tone = color;
    if(source) {
      const Px& s   = src.ptr<Px>(y)[x];
      const float m = std::max(1.0f, (float)std::max(s[0], std::max(s[1], s[2])));
      tone          = cv::Vec3f(s[0], s[1], s[2]) * (255 / m);
    }
    const cv::Vec3f hot = tone + (cv::Vec3f(255, 255, 255) - tone) * (l * l * 0.6f);
    screen(c, hot * (l / 255) + tone * (std::min(1.0f, h * 3.0f) / 255));
  });
  output(f, img);
  return true;
}

bool impact_frame(void*, FilterInData* f, const Prop& p) {
  const float strength = num(p, "strength", 100, 0, 100) / 100;
  const float thres    = num(p, "threshold", 50, 0, 100) / 100;
  const float lines    = num(p, "lines", 60, 0, 100) / 100;
  const float interval = num(p, "interval", 2, 0, 120);
  const float cxr = num(p, "center_x", 50, -500, 600) / 100, cyr = num(p, "center_y", 50, -500, 600) / 100;
  Mat img         = input(f);
  const float fps = f->compo && f->compo->framerate > 0 ? (float)f->compo->framerate : 30.0f;
  const int step  = interval >= 1 ? (int)(fx::time_sec(f) * fps / interval + 1e-3f) : 0;
  const bool flip = step & 1;
  const float cx = cxr * img.cols, cy = cyr * img.rows, maxr = std::max(1.0f, std::hypot((float)img.cols, (float)img.rows) / 2);
  const Mat g = gray(img);
  each(img, [&](Px& c, int x, int y) {
    const float dx = x - cx, dy = y - cy, r = std::hypot(dx, dy) / maxr;
    const float ang = std::atan2(dy, dx) * 180 / (float)CV_PI + 180;
    bool white      = g.at<uint8_t>(y, x) / 255.0f > thres;
    if(flip) white = !white;
    float v = white ? 255.0f : 0.0f;
    if(lines > 0) { // 外周から中心へ向かう集中線
      const int seg      = (int)(ang / 2);
      const float inner  = 0.35f + 0.6f * fx::hash01(seg, step, 3);
      const float center = 1 - std::abs(ang / 2 - seg - 0.5f) * 2;
      if(fx::hash01(seg, step, 4) < lines && r > inner && center > 1 - (r - inner) * 2.5f) v = flip ? 0.0f : 255.0f;
    }
    mix_rgb(c, {v, v, v}, strength);
    if(c[3] == 0 && lines > 0 && v == (flip ? 0.0f : 255.0f) && r > 0.35f) c = Px(u8(v), u8(v), u8(v), u8(255 * strength));
  });
  return true;
}

} // namespace

void register_film(mu::ABIContext* abi) {
  uint64_t id = 0x25500;
  fx::add(abi, id++, "古いフィルム", "傷・ちらつき・揺れをまとめた映画風", {fx::num("scratch", "傷とゴミ", 50, 0, 100), fx::num("flicker", "ちらつき", 30, 0, 100), fx::num("weave", "揺れ", 4, 0, 100, 0.2f), fx::num("sepia", "セピア", 80, 0, 100)}, &old_film);
  fx::add(abi, id++, "テクニカラー風", "2色/3色分解の古典映画の発色", {fx::choice("mode", "方式", 0, "2色法|3色法"), fx::num("amount", "適用量", 100, 0, 100)}, &technicolor);
  fx::add(abi, id++, "フィルムの焼け", "熱でフィルムが焦げて溶ける表現", {fx::num("amount", "焼け具合", 45, 0, 100), fx::num("speed", "進行速度(%/秒)", 10, -200, 200), fx::num("seed", "乱数の種", 3, 0, 100000), fx::color("color", "炎の色", 255, 130, 20)}, &film_burn);
  fx::add(abi, id++, "アクリル素材風", "ぼかし・着色・粒子で半透明素材にする", {fx::num("blur", "ぼかし", 18, 0, 200, 0.3f), fx::color("color", "着色", 180, 210, 255, 90), fx::num("noise", "粒子", 12, 0, 100), fx::num("opacity", "不透明度", 90, 0, 100)}, &acrylic);
  fx::add(abi, id++, "グランジ化", "かすれ・汚れた版画風の素材にする",
          {fx::num("scale", "汚れの大きさ", 60, 4, 1000), fx::num("roughness", "荒さ", 40, 0, 100), fx::num("threshold", "しきい値", 40, 0, 100), fx::check("keep_color", "元の色を使う", false), fx::color("ink", "インク", 40, 30, 26), fx::color("paper", "紙", 214, 198, 165),
           fx::num("seed", "乱数の種", 2, 0, 100000)},
          &grunge);
  fx::add(abi, id++, "墨にじみ", "墨がにじむような縁の広がり", {fx::num("spread", "にじみ幅", 10, 0, 100, 0.2f), fx::num("roughness", "荒さ", 60, 0, 200), fx::num("seed", "乱数の種", 4, 0, 100000)}, &ink_bleed);
  fx::add(abi, id++, "手描きぶるぶる", "手描きアニメの線の震えを再現", {fx::num("amplitude", "震え幅", 5, 0, 100, 0.2f), fx::num("scale", "波の大きさ", 22, 2, 500, 0.3f), fx::num("fps", "コマ数/秒", 8, 0, 60, 0.2f)}, &squigglevision);
  fx::add(abi, id++, "美肌", "肌色域だけを平滑化", {fx::num("amount", "適用量", 80, 0, 100), fx::num("radius", "半径", 8, 1, 60, 0.2f), fx::num("hue_range", "肌色の範囲", 50, 1, 100), fx::check("show_mask", "範囲を表示", false)}, &skin_smooth);
  fx::add(abi, id++, "局所トーン補正", "局所コントラストを持ち上げて立体感を出す", {fx::num("amount", "適用量", 80, -100, 300), fx::num("radius", "半径", 30, 1, 300, 0.5f)}, &clarity);
  fx::add(abi, id++, "ネオン輪郭", "輪郭を発光する線にする", {fx::num("edge", "線の強さ", 100, 0, 500), fx::num("glow", "発光の広がり", 10, 0, 200, 0.3f), fx::num("bg_dim", "背景を暗く", 85, 0, 100), fx::color("color", "色", 0, 240, 255), fx::check("source_color", "元の色で光らせる", false)},
          &neon_edge);
  fx::add(
    abi, id++, "インパクトフレーム", "白黒反転の点滅と集中線の演出",
    {fx::num("strength", "適用量", 100, 0, 100), fx::num("threshold", "白黒の境目", 50, 0, 100), fx::num("lines", "集中線の量", 60, 0, 100), fx::num("interval", "反転間隔(フレーム)", 2, 0, 120, 0.1f), fx::num("center_x", "中心X(%)", 50, -500, 600), fx::num("center_y", "中心Y(%)", 50, -500, 600)},
    &impact_frame);
}

} // namespace st
