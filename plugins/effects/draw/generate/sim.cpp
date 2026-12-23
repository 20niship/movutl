// 反復計算の模様と塗りつぶし
#include "gen_common.hpp"
#include <mutex>

namespace gen {
namespace {

// ---- 反復シミュレーション ----
// 同じ条件なら前回の続きから計算する(条件が変わるか巻き戻したら最初から)。結果はフレームだけで決まる
template <class State> struct SimCache {
  std::mutex mtx;
  std::vector<float> key;
  State state;
  int done = 0;
  template <class Init, class Step> State run(const std::vector<float>& k, int target, Init&& init, Step&& step) {
    std::lock_guard<std::mutex> lock(mtx);
    if(k != key || target < done) key = k, state = init(), done = 0;
    for(; done < target; done++) step(state);
    return state;
  }
};

struct Field {
  cv::Mat u, v; // CV_32F
};

bool proc_reaction(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m                  = fx::view(f->img);
  static const float kPreset[4][2] = {{0.0545f, 0.062f}, {0.0367f, 0.0649f}, {0.029f, 0.057f}, {0.025f, 0.056f}}; // 珊瑚・斑点・迷路・波
  const int preset = std::max(0, std::min(3, fx::get_choice(p, "preset", 0))), seed = (int)get(p, "seed", 0);
  const float scale = std::max(1.0f, get(p, "scale", 7));
  const int iter    = std::max(0, std::min(8000, (int)(get(p, "evolution", 1500) + fx::time_sec(f) * get(p, "speed", 200))));
  const int w = std::max(8, std::min(192, (int)(m.cols / scale))), h = std::max(8, std::min(192, (int)(m.rows / scale)));
  static SimCache<Field> cache;
  Field st = cache.run(
    {(float)w, (float)h, (float)preset, (float)seed}, iter,
    [&] {
      Field s{cv::Mat(h, w, CV_32F, cv::Scalar(1)), cv::Mat(h, w, CV_32F, cv::Scalar(0))};
      const int spots = std::max(4, w * h / 700);
      for(int i = 0; i < spots; i++) {
        const cv::Point c((int)(fx::hash01(i, 1, seed) * w), (int)(fx::hash01(i, 2, seed) * h));
        cv::circle(s.v, c, 2, cv::Scalar(0.5), cv::FILLED);
        cv::circle(s.u, c, 2, cv::Scalar(0.5), cv::FILLED);
      }
      return s;
    },
    [&](Field& s) { // Gray-Scott
      const float feed = kPreset[preset][0], kill = kPreset[preset][1];
      cv::Mat nu(h, w, CV_32F), nv(h, w, CV_32F);
      for(int y = 0; y < h; y++) {
        const int ym = (y + h - 1) % h, yp = (y + 1) % h;
        const float *u0 = s.u.ptr<float>(ym), *u1 = s.u.ptr<float>(y), *u2 = s.u.ptr<float>(yp);
        const float *v0 = s.v.ptr<float>(ym), *v1 = s.v.ptr<float>(y), *v2 = s.v.ptr<float>(yp);
        float *ou = nu.ptr<float>(y), *ov = nv.ptr<float>(y);
        auto cell = [&](int x, int l, int r) {
          const float u = u1[x], v = v1[x], uvv = u * v * v;
          const float lu = 0.2f * (u1[l] + u1[r] + u0[x] + u2[x]) + 0.05f * (u0[l] + u0[r] + u2[l] + u2[r]) - u;
          const float lv = 0.2f * (v1[l] + v1[r] + v0[x] + v2[x]) + 0.05f * (v0[l] + v0[r] + v2[l] + v2[r]) - v;
          ou[x]          = u + lu - uvv + feed * (1 - u);
          ov[x]          = v + 0.5f * lv + uvv - (feed + kill) * v;
        };
        cell(0, w - 1, 1);
#pragma omp simd
        for(int x = 1; x < w - 1; x++) cell(x, x - 1, x + 1);
        cell(w - 1, w - 2, 0);
      }
      s.u = nu, s.v = nv;
    });
  cv::Mat big;
  cv::resize(st.v, big, m.size(), 0, 0, cv::INTER_CUBIC);
  const Col c1 = col(p, "color1", 20, 30, 50), c2 = col(p, "color2", 240, 220, 170);
  return finish(f, shade(m.cols, m.rows, [&](int x, int y) { return px(mix(c1, c2, smooth(0.12f, 0.28f, big.at<float>(y, x)))); }), p, kInside);
}

struct Cells {
  cv::Mat alive, age; // CV_8U
  int generation = 0;
};

bool proc_life(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m  = fx::view(f->img);
  const float cell = std::max(2.0f, get(p, "cell", 14)), density = clamp01(get(p, "density", 35) / 100.0f);
  const int rule = fx::get_choice(p, "rule", 0), seed = (int)get(p, "seed", 1);
  const int w = std::max(1, std::min(640, (int)std::ceil(m.cols / cell))), h = std::max(1, std::min(360, (int)std::ceil(m.rows / cell)));
  const int target = std::max(0, std::min(3000, (int)(get(p, "start", 10) + fx::time_sec(f) * get(p, "speed", 10))));
  // 誕生・生存の隣接数をビットで表す: Life(B3/S23), HighLife(B36/S23), Day&Night(B3678/S34678), Seeds(B2/S), 迷路(B3/S12345)
  static const int kBirth[5] = {1 << 3, (1 << 3) | (1 << 6), 0x1c8, 1 << 2, 1 << 3}, kSurvive[5] = {0x0c, 0x0c, 0x1d8, 0, 0x3e};
  const int r = std::max(0, std::min(4, rule));
  static SimCache<Cells> cache;
  Cells st = cache.run(
    {(float)w, (float)h, (float)r, (float)seed, density}, target,
    [&] {
      Cells s{cv::Mat(h, w, CV_8U), cv::Mat(h, w, CV_8U, cv::Scalar(0))};
      for(int y = 0; y < h; y++)
        for(int x = 0; x < w; x++) s.alive.at<uint8_t>(y, x) = fx::hash01(x, y, seed) < density;
      return s;
    },
    [&](Cells& s) {
      cv::Mat wrapped, sum;
      cv::copyMakeBorder(s.alive, wrapped, 1, 1, 1, 1, cv::BORDER_REPLICATE);
      for(int y = 0; y < h + 2; y++) wrapped.at<uint8_t>(y, 0) = wrapped.at<uint8_t>(y, w), wrapped.at<uint8_t>(y, w + 1) = wrapped.at<uint8_t>(y, 1);
      wrapped.row(h).copyTo(wrapped.row(0));
      wrapped.row(1).copyTo(wrapped.row(h + 1));
      cv::boxFilter(wrapped, sum, CV_8U, {3, 3}, {-1, -1}, false);
      for(int y = 0; y < h; y++) {
        auto *a = s.alive.ptr<uint8_t>(y), *g = s.age.ptr<uint8_t>(y);
        const auto* n = sum.ptr<uint8_t>(y + 1) + 1;
        for(int x = 0; x < w; x++) {
          const int count = n[x] - a[x];
          a[x]            = ((a[x] ? kSurvive[r] : kBirth[r]) >> count) & 1;
          g[x]            = a[x] ? 255 : (uint8_t)(g[x] * 3 / 5); // 死んだセルは残像を残す
        }
      }
    });
  if(target == 0) st.age = st.alive * 255;
  const Col c = col(p, "color", 110, 255, 160), bg = col(p, "bg", 8, 16, 20);
  const float gap = cell > 5 ? 1.0f : 0.0f;
  return finish(f,
                shade(m.cols, m.rows,
                      [&](int x, int y) {
                        const int ix = std::min(w - 1, (int)(x / cell)), iy = std::min(h - 1, (int)(y / cell));
                        const float lx = x - ix * cell, ly = y - iy * cell;
                        const float v = st.alive.at<uint8_t>(iy, ix) ? 1.0f : st.age.at<uint8_t>(iy, ix) / 255.0f * 0.6f;
                        return px((lx < gap || ly < gap) ? bg : mix(bg, c, v));
                      }),
                p, kInside);
}

bool proc_fractal(void*, FilterInData* f, const Prop& p) {
  const cv::Mat m = fx::view(f->img);
  const int type = fx::get_choice(p, "type", 0), iters = std::max(1, std::min(1000, (int)get(p, "iterations", 90)));
  const float zoom = std::max(0.01f, get(p, "zoom", 1) * std::exp(fx::time_sec(f) * get(p, "zoom_speed", 0)));
  const double cx = get(p, "center_x", -0.6f), cy = get(p, "center_y", 0), jr = get(p, "julia_x", -0.8f), ji = get(p, "julia_y", 0.156f);
  const double unit = 2.6 / zoom / std::max(1, std::min(m.cols, m.rows));
  const float shift = get(p, "hue", 0) / 360.0f + fx::time_sec(f) * get(p, "speed", 0.05f);
  Col lut[256];
  for(int i = 0; i < 256; i++) {
    const float t = i / 256.0f * 2 * kPi;
    lut[i]        = {127 + 127 * std::cos(t + 3.6f), 127 + 127 * std::cos(t + 4.3f), 127 + 127 * std::cos(t + 5.2f), 1};
  }
  const Col inside = col(p, "inside", 0, 0, 10);
  const int down   = m.cols * m.rows > 500000 ? 2 : 1;
  return finish(f,
                shade_scaled(m.cols, m.rows, down,
                             [&](int x, int y) {
                               double a = (x - m.cols * 0.5) * unit, b = (y - m.rows * 0.5) * unit, ca = jr, cb = ji;
                               double zr, zi;
                               if(type == 1) // ジュリア集合
                                 zr = a + (cx + 0.6), zi = b + cy;
                               else
                                 ca = a + cx, cb = b + cy, zr = 0, zi = 0;
                               int i     = 0;
                               double r2 = 0;
                               for(; i < iters; i++) {
                                 if(type == 2) zr = std::fabs(zr), zi = std::fabs(zi); // バーニングシップ
                                 const double nr = zr * zr - zi * zi + ca;
                                 zi = 2 * zr * zi + cb, zr = nr;
                                 r2 = zr * zr + zi * zi;
                                 if(r2 > 64) break;
                               }
                               if(i >= iters) return px(inside);
                               const float sm = i + 1 - std::log2(std::max(1e-6f, 0.5f * std::log2((float)r2)));
                               return px(lut[(int)(fract(std::sqrt(std::max(0.0f, sm)) * 0.22f + shift) * 255)]);
                             }),
                p, kInside);
}

bool proc_paint_bucket(void*, FilterInData* f, const Prop& p) {
  cv::Mat m = fx::view(f->img);
  const cv::Point seed(std::max(0, std::min(m.cols - 1, (int)(m.cols * get(p, "x", 50) / 100))), std::max(0, std::min(m.rows - 1, (int)(m.rows * get(p, "y", 50) / 100))));
  const int tol     = std::max(0, std::min(255, (int)get(p, "tolerance", 32)));
  const cv::Vec4b s = m.at<cv::Vec4b>(seed);
  cv::Mat similar; // 始点と近い色の画素
  if(s[3] <= tol)
    cv::inRange(m, cv::Scalar(0, 0, 0, 0), cv::Scalar(255, 255, 255, tol), similar);
  else
    cv::inRange(m, cv::Scalar(s[0] - tol, s[1] - tol, s[2] - tol, s[3] - tol), cv::Scalar(s[0] + tol, s[1] + tol, s[2] + tol, s[3] + tol), similar);
  cv::floodFill(similar, seed, cv::Scalar(128), nullptr, cv::Scalar(0), cv::Scalar(0), 4);
  cv::Mat region = similar == 128;
  const int grow = std::max(0, std::min(50, (int)get(p, "grow", 1)));
  if(grow > 0) cv::dilate(region, region, cv::Mat(), {-1, -1}, grow);
  const Col c   = col(p, "color", 255, 80, 160);
  cv::Mat layer = colorize(region, c);
  return finish(f, layer, p, kNormal);
}

bool proc_background_fill(void*, FilterInData* f, const Prop& p) {
  cv::Mat m    = fx::view(f->img);
  const Col c1 = col(p, "color", 40, 70, 140), c2 = col(p, "color2", 160, 80, 150);
  const bool grad = fx::get_check(p, "gradient", false);
  const float a = get(p, "angle", 90) * kPi / 180, cs = std::cos(a), sn = std::sin(a);
  const float half    = std::max(1.0f, 0.5f * (std::fabs(cs) * m.cols + std::fabs(sn) * m.rows));
  const cv::Mat layer = shade(m.cols, m.rows, [&](int x, int y) {
    if(!grad) return px(c1);
    return px(mix(c1, c2, clamp01(((x - m.cols * 0.5f) * cs + (y - m.rows * 0.5f) * sn) / half * 0.5f + 0.5f)));
  });
  composite(m, layer, kBehind, get(p, "opacity", 100) / 100.0f);
  return true;
}

} // namespace

void reg_sim(mu::ABIContext* abi) {
  fx::add(abi, 0x26600, "反応拡散", "生物の模様のような斑点や縞",
          {fx::choice("preset", "模様", 0, "珊瑚|斑点|迷路|波"), fx::num("scale", "大きさ", 7, 1, 100, 0.1f), fx::num("evolution", "展開(反復回数)", 1500, 0, 8000, 5), fx::num("speed", "1秒の反復回数", 200, 0, 3000, 5), fx::color("color1", "地の色", 20, 30, 50),
           fx::color("color2", "模様の色", 240, 220, 170), fx::num("seed", "乱数の種", 0, 0, 9999), mode_param(kInside), opacity_param()},
          &proc_reaction);
  fx::add(abi, 0x26601, "ライフゲーム", "セルオートマトンの模様",
          {fx::choice("rule", "規則", 0, "ライフ|ハイライフ|昼と夜|Seeds|迷路"), fx::num("cell", "セルの大きさ", 14, 2, 200), fx::num("density", "初期密度(%)", 35, 0, 100), fx::num("start", "開始世代", 10, 0, 3000), fx::num("speed", "世代/秒", 10, 0, 120, 0.1f),
           fx::color("color", "セルの色", 110, 255, 160), fx::color("bg", "背景の色", 8, 16, 20), fx::num("seed", "乱数の種", 1, 0, 9999), mode_param(kInside), opacity_param()},
          &proc_life);
  fx::add(abi, 0x26602, "フラクタル図形", "マンデルブロ集合などを描く",
          {fx::choice("type", "種類", 0, "マンデルブロ|ジュリア|バーニングシップ"), fx::num("center_x", "中心X", -0.6f, -3, 3, 0.002f), fx::num("center_y", "中心Y", 0, -3, 3, 0.002f), fx::num("zoom", "拡大率", 1, 0.01f, 100000, 0.05f), fx::num("zoom_speed", "拡大の速度", 0, -3, 3, 0.01f),
           fx::num("iterations", "反復回数", 90, 1, 1000), fx::num("julia_x", "ジュリア定数X", -0.8f, -2, 2, 0.002f), fx::num("julia_y", "ジュリア定数Y", 0.156f, -2, 2, 0.002f), fx::num("hue", "色のずれ", 0, -360, 360), fx::num("speed", "色の流れる速度", 0.05f, -5, 5, 0.01f),
           fx::color("inside", "内側の色", 0, 0, 10), mode_param(kInside), opacity_param()},
          &proc_fractal);
  fx::add(abi, 0x26603, "塗りつぶし", "指定した点からつながる近い色の領域を塗る",
          {fx::num("x", "位置X(%)", 26, 0, 100), fx::num("y", "位置Y(%)", 50, 0, 100), fx::num("tolerance", "許容値", 32, 0, 255), fx::num("grow", "広げる量", 1, 0, 50, 0.2f), fx::color("color", "色", 255, 80, 160), mode_param(kNormal), opacity_param()}, &proc_paint_bucket);
  fx::add(abi, 0x26604, "背景塗りつぶし", "透明な部分を色で埋める", {fx::color("color", "色", 40, 70, 140), fx::check("gradient", "グラデーション", false), fx::color("color2", "色2", 160, 80, 150), fx::num("angle", "グラデーションの角度", 90, -360, 360), opacity_param()}, &proc_background_fill);
}

} // namespace gen
