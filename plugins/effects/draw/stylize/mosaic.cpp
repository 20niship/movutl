// タイル・素材化: 六角、三角、ローポリ、結晶化、ステンドグラス、四分木、ボール、LED、ブロック玩具、織物
#include "common.hpp"

namespace st {
namespace {

// 元画像のタイル代表色(中心付近を平均化した画像から取る)
Mat averaged(const Mat& img, int size) {
  Mat r = img.clone();
  if(size > 2) cv::blur(img, r, {size / 2 * 2 + 1, size / 2 * 2 + 1});
  return r;
}

bool hex_mosaic(void*, FilterInData* f, const Prop& p) {
  const float size   = num(p, "size", 20, 2, 500);
  const float border = num(p, "border", 2, 0, 100);
  const auto bc      = col(p, "border_color", 20, 20, 30);
  Mat img            = input(f);
  const Mat src      = averaged(img, (int)size);
  const float w = size * 1.7320508f, h = size * 3.0f;
  each(img, [&](Px& c, int x, int y) {
    // 2枚の長方形格子のうち近い方の中心が六角形の中心
    const float ax = (std::floor(x / w) + 0.5f) * w, ay = (std::floor(y / h) + 0.5f) * h;
    const float bx = std::floor(x / w + 0.5f) * w, by = std::floor(y / h + 0.5f) * h;
    const bool a   = (x - ax) * (x - ax) + (y - ay) * (y - ay) < (x - bx) * (x - bx) + (y - by) * (y - by);
    const float cx = a ? ax : bx, cy = a ? ay : by;
    const float dx = std::abs(x - cx), dy = std::abs(y - cy);
    const float edge = w / 2 - std::max(dx, dx * 0.5f + dy * 0.8660254f);
    Px s             = at(src, (int)cx, (int)cy);
    if(border > 0) mix_rgb(s, bc, clamp01(border / 2 - edge + 0.5f));
    c = s;
  });
  return true;
}

bool triangle_mosaic(void*, FilterInData* f, const Prop& p) {
  const float size   = num(p, "size", 36, 3, 500);
  const float offset = num(p, "offset", 0, -10000, 10000);
  const float shade  = num(p, "shade", 8, 0, 100) / 100;
  Mat img            = input(f);
  const Mat src      = averaged(img, (int)(size / 2));
  const float h      = size * 0.8660254f;
  each(img, [&](Px& c, int x, int y) {
    const float v  = (y + offset) / h;
    const int row  = (int)std::floor(v);
    const float u  = (x + offset) / size - v * 0.5f;
    const int col_ = (int)std::floor(u);
    const bool up  = (u - col_) + (v - row) > 1;
    const float tu = col_ + (up ? 2.0f : 1.0f) / 3, tv = row + (up ? 2.0f : 1.0f) / 3;
    Px s          = at(src, (int)((tu + tv * 0.5f) * size - offset), (int)(tv * h - offset));
    const float k = 1 + (fx::hash01(col_ * 2 + up, row, 3) - 0.5f) * 2 * shade;
    for(int i = 0; i < 3; i++) s[i] = u8(s[i] * k);
    c = s;
  });
  return true;
}

bool low_poly(void*, FilterInData* f, const Prop& p) {
  const float cell = num(p, "cell", 60, 8, 500);
  const float bias = num(p, "edge_bias", 60, 0, 100) / 100;
  const float wire = num(p, "wire", 0, 0, 20);
  const int seed   = inum(p, "seed", 1, 0, 100000);
  Mat img          = input(f);
  const int w = img.cols, h = img.rows;
  std::vector<cv::Point2f> pts = {{0, 0}, {w - 0.5f, 0}, {0, h - 0.5f}, {w - 0.5f, h - 0.5f}};
  auto put                     = [&](float x, float y) { pts.push_back({std::min(std::max(x, 0.0f), w - 0.5f), std::min(std::max(y, 0.0f), h - 0.5f)}); };
  const int nx = std::max(1, (int)(w / cell)), ny = std::max(1, (int)(h / cell));
  for(int j = 0; j <= ny; j++)
    for(int i = 0; i <= nx; i++) {
      const bool bx = i == 0 || i == nx, by = j == 0 || j == ny;
      put((i + (bx ? 0 : fx::hash01(i, j, seed) - 0.5f)) * w / nx, (j + (by ? 0 : fx::hash01(i, j, seed + 1) - 0.5f)) * h / ny);
    }
  if(bias > 0) { // 輪郭上の点を足す
    std::vector<cv::Point2f> corners;
    Mat g = gray(img), a = alpha_of(img), edge, ea;
    cv::Canny(g, edge, 40, 100);
    cv::Canny(a, ea, 40, 100);
    edge |= ea;
    std::vector<cv::Point> on;
    cv::findNonZero(edge, on);
    const float gap = std::max(4.0f, cell * (1.0f - bias * 0.75f));
    Mat used((int)(h / gap) + 1, (int)(w / gap) + 1, CV_8U, cv::Scalar(0));
    for(const auto& q : on) {
      uint8_t& u = used.at<uint8_t>((int)(q.y / gap), (int)(q.x / gap));
      if(!u) u = 1, put((float)q.x, (float)q.y);
    }
  }
  if(pts.size() > 20000) pts.resize(20000);
  cv::Subdiv2D sub(cv::Rect(0, 0, w + 1, h + 1));
  for(const auto& q : pts) sub.insert(q);
  std::vector<cv::Vec6f> tris;
  sub.getTriangleList(tris);
  const Mat src = img.clone();
  for(const auto& t : tris) {
    bool inside = true;
    cv::Point v[3];
    for(int i = 0; i < 3; i++) {
      inside = inside && t[i * 2] >= 0 && t[i * 2] <= w && t[i * 2 + 1] >= 0 && t[i * 2 + 1] <= h;
      v[i]   = {cvRound(t[i * 2] * 16), cvRound(t[i * 2 + 1] * 16)};
    }
    if(!inside) continue;
    const float cx = (t[0] + t[2] + t[4]) / 3, cy = (t[1] + t[3] + t[5]) / 3;
    const Px s = at(src, (int)cx, (int)cy);
    cv::fillConvexPoly(img, v, 3, cv::Scalar(s[0], s[1], s[2], s[3]), cv::LINE_8, 4);
    if(wire > 0 && s[3] > 0) {
      for(int i = 0; i < 3; i++) cv::line(img, v[i], v[(i + 1) % 3], cv::Scalar(255, 255, 255, s[3]), std::max(1, (int)wire), cv::LINE_AA, 4);
    }
  }
  return true;
}

struct Cell {
  float x, y; // 中心
  float edge; // 境界までのおよその距離
  int gx, gy; // セル番号
};
// 揺らした格子点によるボロノイ領域
inline Cell voronoi(float x, float y, float size, float jitter, int seed) {
  const int gx = (int)std::floor(x / size), gy = (int)std::floor(y / size);
  float d1 = 1e30f, d2 = 1e30f;
  Cell c{0, 0, 0, 0, 0};
  cv::Point2f second(0, 0);
  for(int j = gy - 1; j <= gy + 1; j++)
    for(int i = gx - 1; i <= gx + 1; i++) {
      const float cx = (i + 0.5f + (fx::hash01(i, j, seed) - 0.5f) * jitter) * size;
      const float cy = (j + 0.5f + (fx::hash01(i, j, seed + 1) - 0.5f) * jitter) * size;
      const float d  = (x - cx) * (x - cx) + (y - cy) * (y - cy);
      if(d < d1) {
        d2     = d1;
        second = {c.x, c.y};
        d1     = d;
        c      = {cx, cy, 0, i, j};
      } else if(d < d2) {
        d2     = d;
        second = {cx, cy};
      }
    }
  const float sep = std::hypot(second.x - c.x, second.y - c.y);
  c.edge          = sep > 0 ? (d2 - d1) / (2 * sep) : size;
  return c;
}

bool crystallize(void*, FilterInData* f, const Prop& p) {
  const float size   = num(p, "cell_size", 28, 3, 500);
  const float jitter = num(p, "jitter", 100, 0, 100) / 100;
  const float border = num(p, "border", 0, 0, 100);
  const int seed     = inum(p, "seed", 1, 0, 100000);
  const auto bc      = col(p, "border_color", 255, 255, 255);
  Mat img            = input(f);
  const Mat src      = averaged(img, (int)(size / 2));
  each(img, [&](Px& c, int x, int y) {
    const Cell v = voronoi((float)x, (float)y, size, jitter, seed);
    Px s         = at(src, (int)v.x, (int)v.y);
    if(border > 0) mix_rgb(s, bc, clamp01(border / 2 - v.edge + 0.5f));
    c = s;
  });
  return true;
}

bool stained_glass(void*, FilterInData* f, const Prop& p) {
  const float size = num(p, "cell", 46, 6, 500);
  const float line = num(p, "line_width", 5, 0, 100);
  const float sat  = num(p, "saturation", 150, 0, 300) / 100;
  const auto lc    = col(p, "line_color", 22, 20, 24);
  Mat img          = input(f);
  const Mat src    = averaged(img, (int)(size / 2));
  // 境界を少しうねらせて手作りの鉛線にする
  const Mat ox = field(img.size(), 4, [](float x, float y) { return noise(x / 24.0f, y / 24.0f, 11) - 0.5f; });
  const Mat oy = field(img.size(), 4, [](float x, float y) { return noise(x / 24.0f, y / 24.0f, 12) - 0.5f; });
  each(img, [&](Px& c, int x, int y) {
    const float wx = x + ox.at<float>(y, x) * size * 0.25f, wy = y + oy.at<float>(y, x) * size * 0.25f;
    const Cell v      = voronoi(wx, wy, size, 0.9f, 5);
    Px s              = at(src, (int)v.x, (int)v.y);
    const float l     = lumaf(s) * 255;
    const float glass = 0.85f + 0.3f * noise(x / 7.0f, y / 7.0f, v.gx * 31 + v.gy) + 0.3f * clamp01(1 - std::hypot(wx - v.x + size * 0.15f, wy - v.y + size * 0.15f) / (size * 0.6f)) - 0.05f;
    for(int i = 0; i < 3; i++) s[i] = u8((l + (s[i] - l) * sat) * glass);
    if(line > 0) {
      const float bevel = clamp01(1 - (v.edge - line / 2) / 3);
      for(int i = 0; i < 3; i++) s[i] = u8(s[i] * (1 - 0.35f * bevel));
      mix_rgb(s, lc, clamp01(line / 2 - v.edge + 0.5f));
    }
    c = Px(s[0], s[1], s[2], c[3]);
  });
  return true;
}

bool quadtree(void*, FilterInData* f, const Prop& p) {
  const int min_size = inum(p, "min_size", 6, 1, 500);
  const int max_size = std::max(min_size, inum(p, "max_size", 128, 2, 1024));
  const float thres  = num(p, "threshold", 12, 0, 128);
  const int border   = inum(p, "border", 1, 0, 50);
  const auto bc      = col(p, "border_color", 20, 20, 30);
  Mat img            = input(f);
  const Mat g        = gray_on_white(img);
  Mat sum, sq;
  cv::integral(g, sum, sq, CV_64F, CV_64F);
  auto box      = [](const Mat& m, const cv::Rect& r) { return m.at<double>(r.y + r.height, r.x + r.width) - m.at<double>(r.y, r.x + r.width) - m.at<double>(r.y + r.height, r.x) + m.at<double>(r.y, r.x); };
  const Mat src = img.clone();
  std::vector<cv::Rect> stack;
  for(int y = 0; y < img.rows; y += max_size)
    for(int x = 0; x < img.cols; x += max_size) stack.push_back(cv::Rect(x, y, max_size, max_size));
  while(!stack.empty()) {
    const cv::Rect full = stack.back();
    stack.pop_back();
    const cv::Rect r = full & cv::Rect(0, 0, img.cols, img.rows);
    if(r.empty()) continue;
    const double n = r.area(), m = box(sum, r) / n;
    if(full.width / 2 >= min_size && std::sqrt(std::max(0.0, box(sq, r) / n - m * m)) > thres) {
      const int w = full.width / 2, h = full.height / 2;
      stack.push_back({full.x, full.y, w, h});
      stack.push_back({full.x + w, full.y, full.width - w, h});
      stack.push_back({full.x, full.y + h, w, full.height - h});
      stack.push_back({full.x + w, full.y + h, full.width - w, full.height - h});
      continue;
    }
    const cv::Scalar avg = cv::mean(src(r));
    img(r).setTo(avg);
    if(border > 0 && avg[3] > 0) {
      img(cv::Rect(r.x, r.y, r.width, std::min(border, r.height))).setTo(cv::Scalar(bc[0], bc[1], bc[2], avg[3]));
      img(cv::Rect(r.x, r.y, std::min(border, r.width), r.height)).setTo(cv::Scalar(bc[0], bc[1], bc[2], avg[3]));
    }
  }
  return true;
}

bool ball_action(void*, FilterInData* f, const Prop& p) {
  const float grid    = num(p, "grid", 20, 3, 500);
  const float size    = num(p, "ball_size", 100, 5, 300) / 100;
  const float scatter = num(p, "scatter", 0, 0, 2000);
  const float twist   = num(p, "twist", 0, -720, 720);
  Mat img             = input(f);
  const Mat src       = averaged(img, (int)grid);
  img.setTo(cv::Scalar(0, 0, 0, 0));
  const float cx = img.cols / 2.0f, cy = img.rows / 2.0f, maxr = std::max(1.0f, std::hypot(cx, cy));
  const float radius = grid * size / 2;
  // 左上の格子点から順に描くので手前の球が後ろの球に重なる
  for(float y0 = grid / 2; y0 < src.rows + grid / 2; y0 += grid)
    for(float x0 = grid / 2; x0 < src.cols + grid / 2; x0 += grid) {
      const Px s = at(src, (int)x0, (int)y0);
      if(s[3] < 8) continue;
      const int ix = (int)(x0 / grid), iy = (int)(y0 / grid);
      float x = x0 + (fx::hash01(ix, iy, 1) - 0.5f) * 2 * scatter, y = y0 + (fx::hash01(ix, iy, 2) - 0.5f) * 2 * scatter;
      if(twist != 0) {
        const float t  = twist * (float)CV_PI / 180 * (1 - std::hypot(x - cx, y - cy) / maxr);
        const float dx = x - cx, dy = y - cy;
        x = cx + dx * std::cos(t) - dy * std::sin(t);
        y = cy + dx * std::sin(t) + dy * std::cos(t);
      }
      const int bx0 = std::max(0, (int)(x - radius - 1)), bx1 = std::min(img.cols, (int)(x + radius + 2));
      const int by0 = std::max(0, (int)(y - radius - 1)), by1 = std::min(img.rows, (int)(y + radius + 2));
      for(int py = by0; py < by1; py++)
        for(int px = bx0; px < bx1; px++) {
          const float nx = (px - x) / radius, ny = (py - y) / radius, r2 = nx * nx + ny * ny;
          const float cover = clamp01((1 - std::sqrt(r2)) * radius + 0.5f);
          if(cover <= 0) continue;
          const float nz   = std::sqrt(std::max(0.0f, 1 - r2));
          const float diff = 0.25f + 0.85f * std::max(0.0f, -nx * 0.45f - ny * 0.55f + nz * 0.7f);
          const float hl   = std::max(0.0f, -nx * 0.3f - ny * 0.37f + nz * 0.88f);
          const float h2 = hl * hl, h4 = h2 * h2, h8 = h4 * h4, spec = h8 * h8 * h4 * 190;
          over(img.ptr<Px>(py)[px], {std::min(255.0f, s[0] * diff + spec), std::min(255.0f, s[1] * diff + spec), std::min(255.0f, s[2] * diff + spec)}, cover * s[3] / 255.0f);
        }
    }
  return true;
}

bool led_wall(void*, FilterInData* f, const Prop& p) {
  const float pitch = num(p, "pitch", 12, 3, 500);
  const float dot   = num(p, "dot_size", 70, 10, 100) / 100;
  const float glow  = num(p, "glow", 60, 0, 300) / 100;
  Mat img           = input(f);
  const Mat src     = averaged(img, (int)pitch);
  Mat panel(img.size(), CV_8UC4);
  each(panel, [&](Px& c, int x, int y) {
    const float cx = (std::floor(x / pitch) + 0.5f) * pitch, cy = (std::floor(y / pitch) + 0.5f) * pitch;
    const Px s        = at(src, (int)cx, (int)cy);
    const float cover = clamp01(pitch * dot / 2 - std::hypot(x + 0.5f - cx, y + 0.5f - cy) + 0.5f);
    const float hot   = 1.15f;
    c                 = Px(u8(8 + (s[0] * hot + 14) * cover), u8(8 + (s[1] * hot + 14) * cover), u8(10 + (s[2] * hot + 16) * cover), img.ptr<Px>(y)[x][3]);
  });
  if(glow > 0) {
    const Mat soft = blur(panel, pitch * 0.5);
    each(panel, [&](Px& c, int x, int y) {
      const Px& s = soft.ptr<Px>(y)[x];
      for(int i = 0; i < 3; i++) c[i] = u8(c[i] + s[i] * glow);
    });
  }
  output(f, panel);
  return true;
}

bool toy_block(void*, FilterInData* f, const Prop& p) {
  const int size    = inum(p, "size", 28, 4, 500);
  const float stud  = num(p, "stud", 60, 0, 90) / 100;
  const float bevel = num(p, "bevel", 60, 0, 200) / 100;
  const int levels  = inum(p, "levels", 6, 2, 64);
  Mat img           = input(f);
  // 1ブロック分の陰影(明るさの加算値)を先に作る
  Mat tile(size, size, CV_32F);
  const float r = size * stud / 2, c0 = size / 2.0f, e = std::max(1.0f, size * 0.08f);
  for(int y = 0; y < size; y++)
    for(int x = 0; x < size; x++) {
      float v = 0;
      if(x < e || y < e) v += 45;
      if(x >= size - e || y >= size - e) v -= 55;
      if(x == 0 || y == 0) v -= 40;
      const float dx = x + 0.5f - c0, dy = y + 0.5f - c0, d = std::hypot(dx, dy);
      if(r > 0) {
        const float side = d > 0 ? -(dx + dy) / (d * 1.414f) : 0;
        if(d < r)
          v += d > r - e ? side * 65 : 8;
        else if(std::hypot(dx - size * 0.09f, dy - size * 0.09f) < r)
          v -= 40; // 突起の落ち影
      }
      tile.at<float>(y, x) = v * bevel;
    }
  const float step = 255.0f / (levels - 1);
  Mat s;
  cv::resize(img, s, {(img.cols + size - 1) / size, (img.rows + size - 1) / size}, 0, 0, cv::INTER_AREA);
  each(img, [&](Px& c, int x, int y) {
    const Px& v    = s.ptr<Px>(y / size)[x / size];
    const float sh = tile.at<float>(y % size, x % size);
    for(int i = 0; i < 3; i++) c[i] = u8(std::floor(v[i] / step + 0.5f) * step + sh);
    c[3] = v[3] > 127 ? 255 : 0;
  });
  return true;
}

bool weave(void*, FilterInData* f, const Prop& p) {
  const float tw   = num(p, "width", 14, 3, 500);
  const float gap  = num(p, "height", 2, 0, 100);
  const int kind   = fx::get_choice(p, "direction", 0);
  const auto bg    = col(p, "gap_color", 30, 24, 22);
  Mat img          = input(f);
  const Mat src    = averaged(img, (int)tw);
  const float half = std::max(0.5f, (tw - gap) / 2);
  each(img, [&](Px& c, int x, int y) {
    const int ix = (int)std::floor(x / tw), iy = (int)std::floor(y / tw);
    const float cx = (ix + 0.5f) * tw, cy = (iy + 0.5f) * tw;
    const bool vert = kind == 2 || (kind == 0 && ((ix + iy) & 1));
    // 上に来る糸(vertなら縦糸)。そのすき間からは下の糸が見える
    auto thread = [&](bool v, float shade_k) -> bool {
      const float across = v ? x - cx : y - cy;
      if(std::abs(across) > half) return false;
      const float along = v ? (y - cy) / tw : (x - cx) / tw;
      const Px s        = v ? at(src, (int)cx, y) : at(src, x, (int)cy);
      const float round = std::sqrt(std::max(0.0f, 1 - (across * across) / (half * half)));
      const float fiber = 0.9f + 0.2f * noise((v ? x : y) / 1.3f, (v ? y : x) / 9.0f, v ? 1 : 2);
      const float k     = (0.45f + 0.7f * round) * (1 - 0.7f * along * along) * fiber * shade_k;
      c                 = Px(u8(s[0] * k), u8(s[1] * k), u8(s[2] * k), c[3]);
      return true;
    };
    if(thread(vert, 1.0f)) return;
    if(kind == 0 && thread(!vert, 0.6f)) return;
    c = Px(u8(bg[0]), u8(bg[1]), u8(bg[2]), c[3]);
  });
  return true;
}

} // namespace

void register_mosaic(mu::ABIContext* abi) {
  uint64_t id = 0x25200;
  fx::add(abi, id++, "六角タイル化", "六角形のモザイク", {fx::num("size", "大きさ", 20, 2, 500, 0.3f), fx::num("border", "境界線の太さ", 2, 0, 100, 0.2f), fx::color("border_color", "境界線の色", 20, 20, 30)}, &hex_mosaic);
  fx::add(abi, id++, "三角モザイク", "三角形の単位で塗り分ける", {fx::num("size", "大きさ", 36, 3, 500, 0.3f), fx::num("offset", "ずらし", 0, -10000, 10000), fx::num("shade", "明暗のばらつき", 8, 0, 100)}, &triangle_mosaic);
  fx::add(abi, id++, "ローポリ化", "輪郭に合わせた三角形分割で塗る", {fx::num("cell", "粗さ", 60, 8, 500), fx::num("edge_bias", "輪郭への追従", 60, 0, 100), fx::num("wire", "線の太さ", 0, 0, 20, 0.1f), fx::num("seed", "乱数の種", 1, 0, 100000)}, &low_poly);
  fx::add(abi, id++, "結晶化", "ボロノイ領域ごとに単色化",
          {fx::num("cell_size", "大きさ", 28, 3, 500, 0.3f), fx::num("jitter", "不規則さ", 100, 0, 100), fx::num("border", "境界線の太さ", 0, 0, 100, 0.2f), fx::color("border_color", "境界線の色", 255, 255, 255), fx::num("seed", "乱数の種", 1, 0, 100000)}, &crystallize);
  fx::add(abi, id++, "ステンドグラス", "区画と縁線で工芸風にする", {fx::num("cell", "区画の大きさ", 46, 6, 500, 0.5f), fx::num("line_width", "縁の太さ", 5, 0, 100, 0.2f), fx::num("saturation", "彩度", 150, 0, 300), fx::color("line_color", "縁の色", 22, 20, 24)}, &stained_glass);
  fx::add(abi, id++, "四分木モザイク", "変化の大きい所ほど細かくするモザイク",
          {fx::num("min_size", "最小の大きさ", 6, 1, 500, 0.2f), fx::num("max_size", "最大の大きさ", 128, 2, 1024), fx::num("threshold", "分割のしきい値", 12, 0, 128, 0.2f), fx::num("border", "境界線の太さ", 1, 0, 50, 0.1f), fx::color("border_color", "境界線の色", 20, 20, 30)}, &quadtree);
  fx::add(abi, id++, "ボール化", "陰影付きの球の集合にする", {fx::num("grid", "格子の間隔", 20, 3, 500, 0.3f), fx::num("ball_size", "球の大きさ", 100, 5, 300), fx::num("scatter", "散らばり", 0, 0, 2000), fx::num("twist", "ねじり", 0, -720, 720)}, &ball_action);
  fx::add(abi, id++, "LEDパネル風", "電光掲示板の点光源配列", {fx::num("pitch", "間隔", 12, 3, 500, 0.3f), fx::num("dot_size", "点の大きさ", 70, 10, 100), fx::num("glow", "発光", 60, 0, 300)}, &led_wall);
  fx::add(abi, id++, "ブロック玩具風", "ブロック状の低解像度と突起", {fx::num("size", "ブロックの大きさ", 28, 4, 500, 0.3f), fx::num("stud", "突起の大きさ", 60, 0, 90), fx::num("bevel", "立体感", 60, 0, 200), fx::num("levels", "色の階調", 6, 2, 64, 0.2f)}, &toy_block);
  fx::add(abi, id++, "糸・編み目", "織物のように糸で描く", {fx::num("width", "糸の太さ", 14, 3, 500, 0.3f), fx::num("height", "糸のすき間", 2, 0, 100, 0.2f), fx::choice("direction", "織り方", 0, "平織り|横糸のみ|縦糸のみ"), fx::color("gap_color", "すき間の色", 30, 24, 22)}, &weave);
}

} // namespace st
