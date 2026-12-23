// 映像の乱れ: スライスグリッチ、ブロック崩壊、ピクセルソート、壊れたテレビ、コンポジット信号、ホログラム
#include "common.hpp"

namespace st {
namespace {

// 行をdxだけずらし、色ごとにsplitずらして読む(端は折り返す)
inline Px shifted(const Mat& src, int x, int y, int dx, int split) {
  auto wrap     = [&](int v) { return ((v % src.cols) + src.cols) % src.cols; };
  const Px* row = src.ptr<Px>(std::min(std::max(y, 0), src.rows - 1));
  const Px &r = row[wrap(x - dx - split)], &g = row[wrap(x - dx)], &b = row[wrap(x - dx + split)];
  return Px(r[0], g[1], b[2], std::max(g[3], std::max(r[3], b[3])));
}

bool glitch_slice(void*, FilterInData* f, const Prop& p) {
  const float intensity = num(p, "intensity", 50, 0, 100) / 100;
  const int slice_h     = inum(p, "slice_h", 40, 1, 1000);
  const float split     = num(p, "rgb", 12, -500, 500);
  const float speed     = num(p, "speed", 8, 0, 120);
  const int seed        = inum(p, "seed", 1, 0, 100000);
  const int tick        = (int)std::floor(fx::time_sec(f) * speed) + seed * 101;
  Mat img               = input(f);
  const Mat src         = img.clone();
  // 高さがまちまちの帯に分ける
  std::vector<int> dx(img.rows, 0), sp(img.rows, 0);
  for(int y = 0, i = 0; y < img.rows; i++) {
    const int h    = std::max(1, (int)(slice_h * (0.2f + 1.6f * fx::hash01(i, tick, 1))));
    const bool hit = fx::hash01(i, tick, 2) < intensity * 0.6f;
    const int d    = hit ? (int)((fx::hash01(i, tick, 3) - 0.5f) * img.cols * 0.3f * intensity) : 0;
    const int s    = (int)(hit ? split * (1 + fx::hash01(i, tick, 4)) : split * 0.3f);
    for(int k = 0; k < h && y < img.rows; k++, y++) dx[y] = d, sp[y] = s;
  }
  each(img, [&](Px& c, int x, int y) { c = shifted(src, x, y, dx[y], sp[y]); });
  // ブロック単位の飛び
  const int blocks = (int)(intensity * 14);
  for(int i = 0; i < blocks; i++) {
    const int w = 1 + (int)(fx::hash01(i, tick, 11) * img.cols * 0.2f), h = 1 + (int)(fx::hash01(i, tick, 12) * slice_h);
    const cv::Rect to = cv::Rect((int)(fx::hash01(i, tick, 13) * img.cols), (int)(fx::hash01(i, tick, 14) * img.rows), w, h) & cv::Rect(0, 0, img.cols, img.rows);
    const cv::Rect from((int)(fx::hash01(i, tick, 15) * (img.cols - to.width)), (int)(fx::hash01(i, tick, 16) * (img.rows - to.height)), to.width, to.height);
    if(to.width > 0 && to.height > 0) src(from).copyTo(img(to));
  }
  return true;
}

bool datamosh(void*, FilterInData* f, const Prop& p) {
  const int block    = inum(p, "block", 32, 4, 512);
  const float amount = num(p, "amount", 35, 0, 100) / 100;
  const float hold   = num(p, "hold", 6, 1, 300);
  const int seed     = inum(p, "seed", 1, 0, 100000);
  const float fps    = f->compo && f->compo->framerate > 0 ? (float)f->compo->framerate : 30.0f;
  const int tick     = (int)std::floor(fx::time_sec(f) * fps / hold + 1e-3f) + seed * 977;
  Mat img            = input(f);
  const Mat src      = img.clone();
  const int nx = (img.cols + block - 1) / block, ny = (img.rows + block - 1) / block;
  for(int by = 0; by < ny; by++) {
    int run = 0, mx = 0, my = 0, kind = 0;
    for(int bx = 0; bx < nx; bx++) {
      if(run == 0 && fx::hash01(bx, by, tick) < amount * 0.35f) {
        run  = 1 + (int)(fx::hash01(bx, by, tick + 1) * 7); // 横に連なって壊れる
        mx   = (int)((fx::hash01(bx, by, tick + 2) - 0.5f) * block * 5);
        my   = (int)((fx::hash01(bx, by, tick + 3) - 0.5f) * block * 2);
        kind = (int)(fx::hash01(bx, by, tick + 4) * 3.999f);
      }
      if(run == 0) continue;
      run--;
      const cv::Rect r = cv::Rect(bx * block, by * block, block, block) & cv::Rect(0, 0, img.cols, img.rows);
      for(int y = r.y; y < r.y + r.height; y++)
        for(int x = r.x; x < r.x + r.width; x++) {
          Px s;
          if(kind == 1) { // 1行の色が引き延ばされる
            s = at(src, x + mx, r.y);
          } else if(kind == 2) { // 低画質のブロック
            s = at(src, r.x + mx + ((x - r.x) / 8) * 8, r.y + my + ((y - r.y) / 8) * 8);
            for(int i = 0; i < 3; i++) s[i] = (uint8_t)(s[i] / 40 * 40 + 20);
          } else {
            s = at(src, x + mx, y + my);
            if(kind == 3) s = Px(s[1], u8(s[0] * 0.8f + 30), s[2], s[3]);
          }
          img.ptr<Px>(y)[x] = s;
        }
    }
  }
  return true;
}

bool pixel_sort(void*, FilterInData* f, const Prop& p) {
  const int direction = fx::get_choice(p, "direction", 0);
  const int low       = (int)(num(p, "low", 25, 0, 100) * 2.55f);
  const int high      = (int)(num(p, "high", 80, 0, 100) * 2.55f);
  const bool reverse  = fx::get_check(p, "reverse", false);
  Mat img             = input(f);
  Mat m               = img;
  if(direction == 1) cv::transpose(img, m);
#pragma omp parallel for schedule(dynamic, 4)
  for(int y = 0; y < m.rows; y++) {
    Px* row = m.ptr<Px>(y);
    std::vector<std::pair<int, uint32_t>> run;
    auto flush = [&](int end) {
      if(run.size() > 1) {
        std::stable_sort(run.begin(), run.end(), [&](const auto& a, const auto& b) { return reverse ? a.first > b.first : a.first < b.first; });
        for(size_t i = 0; i < run.size(); i++) std::memcpy(&row[end - run.size() + i], &run[i].second, 4);
      }
      run.clear();
    };
    for(int x = 0; x < m.cols; x++) {
      const Px& c = row[x];
      const int l = (c[0] * 77 + c[1] * 150 + c[2] * 29) >> 8;
      if(c[3] > 0 && l >= low && l <= high) {
        uint32_t v;
        std::memcpy(&v, &c, 4);
        run.push_back({l, v});
      } else {
        flush(x);
      }
    }
    flush(m.cols);
  }
  if(direction == 1) {
    Mat r;
    cv::transpose(m, r);
    output(f, r);
  }
  return true;
}

bool bad_tv(void*, FilterInData* f, const Prop& p) {
  const float roll    = num(p, "roll", 25, -500, 500) / 100;
  const float jitter  = num(p, "jitter", 8, 0, 200);
  const float tear    = num(p, "tear", 60, 0, 500);
  const float t       = fx::time_sec(f);
  const int tick      = (int)std::floor(t * 30);
  Mat img             = input(f);
  const Mat src       = img.clone();
  const float shift_y = (t * roll + roll * 0.5f) * img.rows;
  const int oy        = ((int)shift_y % img.rows + img.rows) % img.rows;
  const float band    = std::fmod(t * 0.37f + 0.3f, 1.0f);
  std::vector<int> dx(img.rows);
  for(int y = 0; y < img.rows; y++) {
    const float v = (float)y / img.rows;
    const float d = (v - band) / 0.07f;
    float o       = (fx::hash01(y / 2, tick, 1) - 0.5f) * jitter + std::sin(y * 0.02f + t * 9) * jitter * 0.4f;
    o += tear * std::exp(-d * d) * (0.7f + 0.6f * noise(y / 5.0f, t * 7, 2)); // 同期が外れて斜めに裂ける帯
    dx[y] = (int)o;
  }
  each(img, [&](Px& c, int x, int y) {
    const int sy = (y + oy) % img.rows;
    c            = shifted(src, x, sy, dx[y], 2);
    float k      = (y & 1) ? 0.9f : 1.0f;
    if(oy > 0 && sy < img.rows * 0.05f) k *= 0.15f; // 垂直帰線の黒帯
    const float n = (fx::hash01(x / 2, y, tick + 9) - 0.5f) * 24;
    for(int i = 0; i < 3; i++) c[i] = u8(c[i] * k + n);
  });
  return true;
}

bool ntsc(void*, FilterInData* f, const Prop& p) {
  const float sharp  = num(p, "sharpness", 50, 0, 100) / 100;
  const float noise_ = num(p, "noise", 10, 0, 100) / 100;
  const float hue    = num(p, "hue", 0, -180, 180) * (float)CV_PI / 180;
  const float sat    = num(p, "saturation", 120, 0, 300) / 100;
  const float cross  = num(p, "crosstalk", 60, 0, 100) / 100;
  const int tick     = (int)std::floor(fx::time_sec(f) * 30);
  Mat img            = input(f);
  const int w = img.cols, h = img.rows;
  const float cs = std::cos(hue) * sat, sn = std::sin(hue) * sat;
  // 4画素で色副搬送波が1周する
  static const float cosv[4] = {1, 0, -1, 0}, sinv[4] = {0, 1, 0, -1};
#pragma omp parallel for schedule(static)
  for(int y = 0; y < h; y++) {
    Px* row = img.ptr<Px>(y);
    std::vector<float> sig(w), ys(w), is(w), qs(w);
    const int ph = (y * 2 + tick) & 3;
    for(int x = 0; x < w; x++) {
      const Px& c   = row[x];
      const float l = 0.299f * c[0] + 0.587f * c[1] + 0.114f * c[2];
      const float i = 0.596f * c[0] - 0.274f * c[1] - 0.322f * c[2];
      const float q = 0.211f * c[0] - 0.523f * c[1] + 0.312f * c[2];
      const int k   = (x + ph) & 3;
      sig[x]        = l + (i * cosv[k] + q * sinv[k]) * cross + (fx::hash01(x, y, tick + 3) - 0.5f) * 90 * noise_;
    }
    auto s = [&](int x) { return sig[std::min(std::max(x, 0), w - 1)]; };
    for(int x = 0; x < w; x++) {
      const float low = (s(x - 2) + 2 * (s(x - 1) + s(x) + s(x + 1)) + s(x + 2)) / 8; // 搬送波を除いた輝度
      ys[x]           = low + (s(x) - low) * sharp;                                   // 残すとドット妨害になる
      float i = 0, q = 0;
      for(int d = -6; d <= 6; d++) {
        const float v  = s(x + d) - low;
        const int k    = (x + d + ph + 64) & 3;
        const float wd = 7 - std::abs(d);
        i += v * cosv[k] * wd;
        q += v * sinv[k] * wd;
      }
      const float gain = cross > 0 ? 2.0f / 49 / cross : 0;
      is[x]            = i * gain;
      qs[x]            = q * gain;
    }
    for(int x = 0; x < w; x++) {
      float i = is[x], q = qs[x];
      if(cross <= 0) { // 混信なしでは色を直接ぼかす
        const Px& c = row[x];
        i           = 0.596f * c[0] - 0.274f * c[1] - 0.322f * c[2];
        q           = 0.211f * c[0] - 0.523f * c[1] + 0.312f * c[2];
      }
      const float ri = i * cs - q * sn, rq = i * sn + q * cs;
      row[x] = Px(u8(ys[x] + 0.956f * ri + 0.621f * rq), u8(ys[x] - 0.272f * ri - 0.647f * rq), u8(ys[x] - 1.106f * ri + 1.703f * rq), row[x][3]);
    }
  }
  return true;
}

bool hologram(void*, FilterInData* f, const Prop& p) {
  const auto tint     = col(p, "tint", 60, 230, 255);
  const float flicker = num(p, "flicker", 30, 0, 100) / 100;
  const float line    = num(p, "line", 4, 2, 100);
  const float offset  = num(p, "offset", 6, 0, 200);
  const float opacity = num(p, "opacity", 85, 0, 100) / 100;
  const float t       = fx::time_sec(f);
  const int tick      = (int)std::floor(t * 24);
  Mat img             = pad_for_glow(f, input(f), (int)offset + 8);
  const Mat src       = img.clone();
  const Mat halo      = blur(alpha_of(src), 6);
  const float level   = 1 - flicker * fx::hash01(tick, 7);
  each(img, [&](Px& c, int x, int y) {
    const int band = (y + tick * 3) / 12;
    const int dx   = fx::hash01(band, tick, 1) > 0.92f ? (int)((fx::hash01(band, tick, 2) - 0.5f) * offset * 4) : 0;
    const Px &s = at(src, x - dx, y), &l = at(src, x - dx - (int)offset, y), &r = at(src, x - dx + (int)offset, y);
    const float scan  = 0.55f + 0.45f * (0.5f + 0.5f * std::cos((y - t * 30) * 2 * (float)CV_PI / line));
    const float sweep = 1 + 0.6f * std::exp(-std::pow((std::fmod((float)y / img.rows - t * 0.4f + 100.0f, 1.0f) - 0.5f) / 0.04f, 2.0f));
    const float lum   = 0.25f + 0.9f * lumaf(s);
    const float a     = s[3] / 255.0f;
    cv::Vec3f o       = tint * (lum * sweep);
    o[0] += l[0] * l[3] / 255.0f * 0.35f; // 左右の色ずれ
    o[2] += r[2] * r[3] / 255.0f * 0.35f;
    const float side = std::max(l[3], r[3]) / 255.0f * 0.35f;
    const float oa   = clamp01(std::max(a, std::max(side, halo.at<uint8_t>(y, x) / 255.0f * 0.4f))) * scan * level * opacity;
    c                = Px(u8(o[0]), u8(o[1]), u8(o[2]), u8(oa * 255));
  });
  output(f, img);
  return true;
}

} // namespace

void register_glitch(mu::ABIContext* abi) {
  uint64_t id = 0x25600;
  fx::add(abi, id++, "スライスグリッチ", "横帯とブロックを崩して色をずらす",
          {fx::num("intensity", "強さ", 50, 0, 100), fx::num("slice_h", "帯の高さ", 40, 1, 1000, 0.5f), fx::num("rgb", "色ずれ", 12, -500, 500, 0.3f), fx::num("speed", "切り替え回数/秒", 8, 0, 120, 0.2f), fx::num("seed", "乱数の種", 1, 0, 100000)}, &glitch_slice);
  fx::add(abi, id++, "ブロック崩壊", "圧縮破損風のブロックずれ", {fx::num("block", "ブロックの大きさ", 32, 4, 512, 0.3f), fx::num("amount", "壊れる量", 35, 0, 100), fx::num("hold", "保持フレーム", 6, 1, 300, 0.2f), fx::num("seed", "乱数の種", 1, 0, 100000)}, &datamosh);
  fx::add(abi, id++, "ピクセルソート", "明るさ順に画素を並べ替えて流す", {fx::choice("direction", "方向", 0, "横|縦"), fx::num("low", "下限の明るさ", 25, 0, 100), fx::num("high", "上限の明るさ", 80, 0, 100), fx::check("reverse", "逆順", false)}, &pixel_sort);
  fx::add(abi, id++, "壊れたテレビ", "縦流れや同期ずれの受信不良", {fx::num("roll", "縦流れ(画面/秒%)", 25, -500, 500), fx::num("jitter", "横揺れ", 8, 0, 200, 0.3f), fx::num("tear", "裂け", 60, 0, 500)}, &bad_tv);
  fx::add(abi, id++, "コンポジット信号風", "色にじみやドット妨害を信号レベルで再現", {fx::num("sharpness", "輪郭の鋭さ", 50, 0, 100), fx::num("noise", "ノイズ", 10, 0, 100), fx::num("hue", "色相", 0, -180, 180), fx::num("saturation", "彩度", 120, 0, 300), fx::num("crosstalk", "混信", 60, 0, 100)},
          &ntsc);
  fx::add(abi, id++, "ホログラム", "青緑の走査とちらつきの立体映像風", {fx::color("tint", "色", 60, 230, 255), fx::num("flicker", "ちらつき", 30, 0, 100), fx::num("line", "走査線の間隔", 4, 2, 100, 0.1f), fx::num("offset", "色ずれ", 6, 0, 200, 0.2f), fx::num("opacity", "不透明度", 85, 0, 100)},
          &hologram);
}

} // namespace st
