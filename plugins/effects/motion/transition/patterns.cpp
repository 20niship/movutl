// 模様の順番で現れる(ディゾルブ系)
#include "tr_common.hpp"

namespace tr {
namespace {

void noise_dissolve(Ctx& c) {
  const int g = std::max((int)c.num("grain", 3), 1), seed = (int)c.num("seed", 0);
  reveal(c, c.num("softness", 10) / 100, [&](int x, int y) { return fx::hash01(x / g, y / g, seed); });
}

void block_dissolve(Ctx& c) {
  const int bw = std::max((int)c.num("block_w", 48), 1), bh = std::max((int)c.num("block_h", 48), 1), seed = (int)c.num("seed", 1);
  reveal(c, c.num("softness", 0) / 100, [&](int x, int y) { return fx::hash01(x / bw, y / bh, seed); });
}

void checker_wipe(Ctx& c) {
  const int s = std::max((int)c.num("size", 80), 1);
  const Axis a(c.num("angle", 0), c.w(), c.h());
  // 市松の片方が先に、横から波のように進む。マス内は左から開く
  reveal(c, 0.01f, [&](int x, int y) {
    const int ix = x / s, iy = y / s;
    return a.at(ix * s, iy * s) * 0.5f + ((ix + iy) & 1) * 0.3f + float(x % s) / s * 0.2f;
  });
}

void spiral_wipe(Ctx& c) {
  const float turns = std::max(c.num("turns", 4), 1.0f);
  const int s       = std::max((int)c.num("size", 1), 1);
  const float cx = c.w() / 2.0f, cy = c.h() / 2.0f, R = std::max(std::sqrt(cx * cx + cy * cy), 1.0f);
  const bool inward = c.choice("direction", 0) == 1;
  reveal(c, c.num("feather", 1) / 100, [&](int x, int y) {
    const float dx = (x / s + 0.5f) * s - cx, dy = (y / s + 0.5f) * s - cy;
    const float ang = std::atan2(dy, dx) / (2 * PI) + 0.5f;
    const float v   = clamp01((std::floor(std::sqrt(dx * dx + dy * dy) / R * turns - ang) + 1 + ang) / (turns + 1));
    return inward ? 1 - v : v;
  });
}

void random_line(Ctx& c) {
  const float width = std::max(c.num("width", 12), 1.0f);
  const int seed    = (int)c.num("seed", 0);
  const Axis a(c.num("angle", 90), c.w(), c.h());
  reveal(c, c.num("softness", 5) / 100, [&](int x, int y) { return fx::hash01((int)(a.pos(x, y) / width), 0, seed); });
}

void dither_fade(Ctx& c) {
  static const int bayer[4][4] = {{0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};
  const int pattern = c.choice("pattern", 0), s = std::max((int)c.num("scale", 6), 1);
  const float grad = clamp01(c.num("gradient", 50) / 100);
  const Axis a(c.num("angle", 0), c.w(), c.h());
  reveal(c, 1e-3f, [&](int x, int y) {
    float v;
    if(pattern == 0) {
      v = (bayer[(y / s) & 3][(x / s) & 3] + 0.5f) / 16.0f;
    } else if(pattern == 1) { // 網点
      const float cell = s * 4.0f, dx = fract(x / cell) - 0.5f, dy = fract(y / cell) - 0.5f;
      v = (dx * dx + dy * dy) * 2;
    } else {
      v = fx::hash01(x / s, y / s, 7);
    }
    return v * (1 - grad) + a.at(x, y) * grad;
  });
}

// ヒルベルト曲線上の順番(n は2の冪)
uint64_t hilbert(uint32_t n, uint32_t x, uint32_t y) {
  uint64_t d = 0;
  for(uint32_t s = n / 2; s > 0; s /= 2) {
    const uint32_t rx = (x & s) > 0, ry = (y & s) > 0;
    d += (uint64_t)s * s * ((3 * rx) ^ ry);
    if(ry == 0) {
      if(rx == 1) {
        x = n - 1 - x;
        y = n - 1 - y;
      }
      std::swap(x, y);
    }
  }
  return d;
}

void scan_reveal(Ctx& c) {
  const int order = c.choice("order", 0), s = std::max((int)c.num("cell", 24), 2);
  const int cols = (c.w() + s - 1) / s, rows = (c.h() + s - 1) / s;
  uint32_t n = 1;
  while((int)n < std::max(cols, rows)) n *= 2;
  std::vector<float> v((size_t)cols * rows);
  if(order == 2) {
    // 画像外のマスを飛ばすため、曲線上の順位に詰め直す
    std::vector<std::pair<uint64_t, int>> k;
    k.reserve(v.size());
    for(int i = 0; i < (int)v.size(); i++) k.emplace_back(hilbert(n, i % cols, i / cols), i);
    std::sort(k.begin(), k.end());
    for(size_t i = 0; i < k.size(); i++) v[k[i].second] = float(i) / v.size();
  } else {
    for(int i = 0; i < (int)v.size(); i++) {
      const int x = i % cols, y = i / cols;
      const int idx = order == 0 ? y * cols + x : order == 1 ? y * cols + (y & 1 ? cols - 1 - x : x) : x * rows + y;
      v[i]          = float(idx) / v.size();
    }
  }
  reveal(c, 1.0f / v.size(), [&](int x, int y) { return v[(size_t)(y / s) * cols + x / s]; });
}

void perlin_dissolve(Ctx& c) {
  const float scale = std::max(c.num("scale", 180), 2.0f);
  const int seed    = (int)c.num("seed", 0);
  const Vec4b edge  = c.color("edge_color", Vec4b(120, 200, 255, 255));
  reveal(c, c.num("softness", 4) / 100, [&](int x, int y) { return fbm(x / scale, y / scale, seed); }, c.num("edge", 6) / 100, [&](Vec4b& d, float k) { mix_rgb(d, edge, k * edge[3] / 255.0f); });
}

void luma_wipe(Ctx& c) {
  const int map     = c.choice("map", 0);
  const bool invert = c.check("invert", false);
  const float cx = c.w() / 2.0f, cy = c.h() / 2.0f, R = std::max(std::sqrt(cx * cx + cy * cy), 1.0f);
  const Axis a(c.num("angle", 0), c.w(), c.h());
  reveal(c, c.num("softness", 20) / 100, [&](int x, int y) {
    float v;
    if(map == 0) {
      const Vec4b s = c.src.at<Vec4b>(y, x);
      v             = 1 - (0.299f * s[0] + 0.587f * s[1] + 0.114f * s[2]) / 255.0f; // 明るい所から
    } else if(map == 1) {
      v = a.at(x, y);
    } else if(map == 2) {
      v = std::sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy)) / R;
    } else {
      v = fbm(x / 120.0f, y / 120.0f, 3);
    }
    return invert ? 1 - v : v;
  });
}

void shape_shutter(Ctx& c) {
  const int shape = c.choice("shape", 0), dir = c.choice("direction", 1);
  const float s      = std::max(c.num("size", 90), 4.0f);
  const float spread = clamp01(c.num("spread", 50) / 100);
  const float cx = c.w() / 2.0f, cy = c.h() / 2.0f, R = std::max(std::sqrt(cx * cx + cy * cy), 1.0f);
  reveal(c, 1.5f / s, [&](int x, int y) {
    const float u = (fract(x / s) - 0.5f) * 2, w = (fract(y / s) - 0.5f) * 2;
    float d; // マスの中心からの距離。四隅で1
    switch(shape) {
      case 0: d = std::sqrt((u * u + w * w) / 2); break;
      case 1: d = std::max(std::abs(u), std::abs(w)); break;
      case 2: d = (std::abs(u) + std::abs(w)) / 2; break;
      default: d = std::max(std::abs(u) * 0.866f + w * 0.5f, -w) / 2; break;
    }
    const float px = (std::floor(x / s) + 0.5f) * s, py = (std::floor(y / s) + 0.5f) * s;
    const float g = dir == 0 ? 0.0f : dir == 1 ? px / c.w() : dir == 2 ? py / c.h() : std::sqrt((px - cx) * (px - cx) + (py - cy) * (py - cy)) / R;
    return d * (1 - spread) + clamp01(g) * spread;
  });
}

} // namespace

void register_patterns() {
  const auto seed = fx::num("seed", "乱数の種", 0, 0, 9999);
  add<noise_dissolve>("ノイズディゾルブ", "画素単位の乱数で現れる", fx::num("grain", "粒の大きさ(px)", 3, 1, 200), fx::num("softness", "なめらかさ(%)", 10, 0, 100), seed);
  add<block_dissolve>("ブロックディゾルブ", "ブロック単位でランダムに現れる", fx::num("block_w", "ブロック幅(px)", 48, 1, 1000), fx::num("block_h", "ブロック高さ(px)", 48, 1, 1000), fx::num("softness", "なめらかさ(%)", 0, 0, 100), seed);
  add<checker_wipe>("市松ワイプ", "市松状に順に現れる", fx::num("size", "マスの大きさ(px)", 80, 1, 1000), fx::num("angle", "進む角度", 0, -360, 360));
  add<spiral_wipe>("渦巻きワイプ", "渦状の順で現れる", fx::num("turns", "巻き数", 4, 1, 30, 0.1f), fx::num("size", "ブロック(px)", 1, 1, 300), fx::choice("direction", "向き", 0, "中心から|外から"), fx::num("feather", "ぼかし(%)", 1, 0, 50));
  add<random_line>("ランダムライン", "線単位で不規則に現れる", fx::num("width", "線の幅(px)", 12, 1, 500), fx::num("angle", "並ぶ角度", 90, -360, 360), fx::num("softness", "なめらかさ(%)", 5, 0, 100), seed);
  add<dither_fade>("ディザフェード", "網点パターンで現れる", fx::choice("pattern", "模様", 0, "ベイヤー|網点|砂目"), fx::num("scale", "模様の大きさ(px)", 6, 1, 100), fx::num("gradient", "方向の強さ(%)", 50, 0, 100), fx::num("angle", "角度", 0, -360, 360));
  add<scan_reveal>("走査開示", "走査順にマスが現れる", fx::choice("order", "順番", 2, "行|往復|ヒルベルト曲線|列"), fx::num("cell", "マスの大きさ(px)", 24, 2, 500));
  add<perlin_dissolve>("雲状ディゾルブ", "ノイズの形で現れる", fx::num("scale", "模様の大きさ(px)", 180, 2, 2000), fx::num("softness", "なめらかさ(%)", 4, 0, 100), fx::num("edge", "縁の幅(%)", 6, 0, 100), fx::color("edge_color", "縁の色", 120, 200, 255), seed);
  add<luma_wipe>("グラデーションワイプ", "輝度マップの順に現れる", fx::choice("map", "順番の元", 0, "画像の輝度|直線|円形|雲"), fx::check("invert", "反転", false), fx::num("softness", "なめらかさ(%)", 20, 0, 100), fx::num("angle", "角度(直線)", 0, -360, 360));
  add<shape_shutter>("図形シャッター", "並んだ図形が拡大して現れる", fx::choice("shape", "図形", 0, "円|四角|ひし形|三角"), fx::num("size", "間隔(px)", 90, 4, 1000), fx::choice("direction", "順番", 1, "一斉|左から|上から|中心から"), fx::num("spread", "時間差(%)", 50, 0, 100));
}

} // namespace tr
