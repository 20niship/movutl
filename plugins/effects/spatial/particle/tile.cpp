// 画像を敷き詰める・映す: ループ、モーションタイル、領域拡張、ミラー、床面反射、分割画面
#include "particle.hpp"
#include <map>
#include <mutex>

namespace particle {
namespace {

bool image_loop(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int nx = std::clamp((int)fx::get(p, "count_x", 3), 1, 100), ny = std::clamp((int)fx::get(p, "count_y", 3), 1, 100);
  const float gap = std::max(0.0f, fx::get(p, "gap", 20)), t = fx::time_sec(f);
  const float sx = fx::get(p, "speed_x", 200) * t, sy = fx::get(p, "speed_y", 0) * t;
  const cv::Mat src = source(f);
  // 全体が元の大きさになるように1枚を縮めて並べる
  const cv::Mat one = sprite(src, std::max(src.cols, src.rows) / (float)std::max(nx, ny));
  const float pw = one.cols + gap, ph = one.rows + gap;
  cv::Mat dst = blank((int)(pw * nx), (int)(ph * ny));
  fx::warp(dst, one, [=](float x, float y, float& u, float& v) {
    u = fx::fold(x - sx - gap / 2, pw, fx::Edge::Repeat), v = fx::fold(y - sy - gap / 2, ph, fx::Edge::Repeat);
    return u < one.cols && v < one.rows;
  });
  return fx::output(f, dst);
}

bool motion_tile(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float tw = std::max(1.0f, w * fx::get(p, "tile_w", 40) / 100), th = std::max(1.0f, h * fx::get(p, "tile_h", 40) / 100);
  const float cx = w * (0.5f + fx::get(p, "cx", 0) / 100), cy = h * (0.5f + fx::get(p, "cy", 0) / 100);
  const bool mirror = fx::get_check(p, "mirror_edges", true);
  const float phase = (fx::get(p, "phase", 0) + fx::get(p, "speed", 0) * fx::time_sec(f)) / 360;
  const cv::Mat src = source(f), one = [&] {
    cv::Mat m;
    cv::resize(src, m, cv::Size(std::clamp((int)tw, 1, 4096), std::clamp((int)th, 1, 4096)), 0, 0, cv::INTER_AREA);
    return m;
  }();
  cv::Mat dst    = blank((int)(w * fx::get(p, "out_w", 100) / 100), (int)(h * fx::get(p, "out_h", 100) / 100));
  const float ox = (w - dst.cols) / 2, oy = (h - dst.rows) / 2;
  fx::warp(
    dst, one,
    [=](float x, float y, float& u, float& v) {
      float tx = (x + ox - cx) / one.cols + 0.5f, ty = (y + oy - cy) / one.rows + 0.5f;
      ty += phase * (((int)std::floor(tx)) & 1); // 列ごとに上下へずらす
      const int ix = (int)std::floor(tx), iy = (int)std::floor(ty);
      float a = tx - ix, b = ty - iy;
      if(mirror && (ix & 1)) a = 1 - a;
      if(mirror && (iy & 1)) b = 1 - b;
      u = a * one.cols, v = b * one.rows;
      return true;
    },
    fx::Edge::Clamp);
  return fx::output(f, dst);
}

bool repe_tile(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int l = std::clamp((int)fx::get(p, "left", 200), 0, 2000), r = std::clamp((int)fx::get(p, "right", 200), 0, 2000);
  const int t = std::clamp((int)fx::get(p, "top", 120), 0, 2000), b = std::clamp((int)fx::get(p, "bottom", 120), 0, 2000);
  const int mode    = fx::get_choice(p, "mode", 1);
  const cv::Mat src = source(f);
  cv::Mat out;
  const int border = mode == 0 ? cv::BORDER_WRAP : mode == 1 ? cv::BORDER_REFLECT : cv::BORDER_REPLICATE;
  cv::copyMakeBorder(src, out, std::min(t, 4096), b, l, r, border);
  return fx::output(f, out);
}

bool mirror(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float a = rad(fx::get(p, "angle", 0)), nx = std::cos(a), ny = std::sin(a);
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float cx = w * (0.5f + fx::get(p, "cx", 0) / 100), cy = h * (0.5f + fx::get(p, "cy", 0) / 100);
  const float side = fx::get_choice(p, "side", 0) == 0 ? 1.0f : -1.0f, gap = std::max(0.0f, fx::get(p, "gap", 0));
  const float fade  = std::max(0.0f, fx::get(p, "fade", 0) / 100);
  const cv::Mat src = source(f);
  cv::Mat dst       = fx::view(f->img);
#pragma omp parallel for
  for(int y = 0; y < dst.rows; y++)
    for(int x = 0; x < dst.cols; x++) {
      const float d = ((x + 0.5f - cx) * nx + (y + 0.5f - cy) * ny) * side; // 正の側が鏡像
      cv::Vec4f c(0, 0, 0, 0);
      if(d <= -gap / 2)
        c = fx::sample(src, x + 0.5f, y + 0.5f);
      else if(d >= gap / 2) {
        c             = fx::sample(src, x + 0.5f - 2 * d * nx * side, y + 0.5f - 2 * d * ny * side);
        const float k = fx::clamp01(1 - fade * d / std::max(w, h) * 4);
        for(int i = 0; i < 4; i++) c[i] *= k;
      }
      dst.at<cv::Vec4b>(y, x) = fx::unpremul(c);
    }
  f->img->has_alpha = true;
  return true;
}

bool reflection(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int offset    = std::clamp((int)fx::get(p, "offset", 6), 0, 1000);
  const float opacity = fx::clamp01(fx::get(p, "opacity", 60) / 100), fade = std::max(0.01f, fx::get(p, "fade", 60) / 100), blur = std::clamp(fx::get(p, "blur", 2), 0.0f, 50.0f);
  const cv::Mat src = source(f);
  const int rh      = std::min((int)std::ceil(src.rows * fade), src.rows);
  // 中心を保つため上にも同じだけ余白を足す
  cv::Mat dst   = fx::padded(src, 0, (float)(rh + offset));
  const int top = (dst.rows - src.rows) / 2;
  if(rh > 0 && top + src.rows + offset < dst.rows) {
    cv::Mat mir;
    cv::flip(src.rowRange(src.rows - rh, src.rows), mir, 0);
    if(blur > 0.1f) cv::GaussianBlur(mir, mir, cv::Size(), blur);
    const int y0 = top + src.rows + offset;
    for(int y = 0; y < mir.rows && y0 + y < dst.rows; y++) {
      const float a = opacity * (1 - (float)y / rh);
      for(int x = 0; x < mir.cols; x++) {
        cv::Vec4b c                                              = mir.at<cv::Vec4b>(y, x);
        c[3]                                                     = (uint8_t)(c[3] * a);
        dst.at<cv::Vec4b>(y0 + y, x + (dst.cols - mir.cols) / 2) = c;
      }
    }
  }
  return fx::output(f, dst);
}

// 時間差は過去フレームの入力を覚えて実現する(順に再生/書き出ししたときに効果が出る)
bool multi_frame(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int cols = std::clamp((int)fx::get(p, "cols", 3), 1, 8), rows = std::clamp((int)fx::get(p, "rows", 3), 1, 8);
  const int delay = std::clamp((int)fx::get(p, "delay", 3), 0, 30);
  const float gap = std::clamp(fx::get(p, "gap", 2) / 100, 0.0f, 0.9f);
  static std::map<const void*, std::map<int, cv::Mat>> history;
  static std::mutex mtx;
  std::lock_guard lock(mtx);
  if(history.size() > 8) history.clear();
  const cv::Mat src = source(f);
  cv::Mat cell;
  cv::resize(src, cell, cv::Size(std::max(1, (int)(src.cols * (1 - gap) / cols)), std::max(1, (int)(src.rows * (1 - gap) / rows))), 0, 0, cv::INTER_AREA);
  auto& h = history[f->entt];
  if(!h.empty() && h.begin()->second.size() != cell.size()) h.clear();
  h[f->frame]    = cell;
  const int keep = std::min(delay * (cols * rows - 1), 240);
  for(auto it = h.begin(); it != h.end();) it = (it->first < f->frame - keep || it->first > f->frame) ? h.erase(it) : std::next(it);
  cv::Mat dst = blank(src.cols, src.rows);
  for(int j = 0; j < rows; j++)
    for(int i = 0; i < cols; i++) {
      auto it = h.upper_bound(f->frame - delay * (j * cols + i));
      if(it != h.begin()) --it;
      stamp(dst, it == h.end() ? cell : it->second, (i + 0.5f) * src.cols / cols, (j + 0.5f) * src.rows / rows);
    }
  return fx::output(f, dst);
}

} // namespace

void add_tile(mu::ABIContext* abi, uint64_t g) {
  auto center = [](const char* n, const char* l) { return fx::num(n, l, 0, -100, 100, 0.5f); };
  fx::add(abi, g++, "画像ループ", "指定の数だけ並べてスクロールする", {fx::num("count_x", "横の数", 3, 1, 100, 0.1f), fx::num("count_y", "縦の数", 3, 1, 100, 0.1f), fx::num("speed_x", "横の速度", 200, -3000, 3000), fx::num("speed_y", "縦の速度", 0, -3000, 3000), fx::num("gap", "隙間", 20, 0, 500)},
          &image_loop);
  fx::add(abi, g++, "モーションタイル", "反転や繰り返しで画面を敷き詰める",
          {fx::num("tile_w", "タイル幅(%)", 40, 1, 400), fx::num("tile_h", "タイル高さ(%)", 40, 1, 400), center("cx", "中心X"), center("cy", "中心Y"), fx::num("out_w", "出力幅(%)", 100, 1, 400), fx::num("out_h", "出力高さ(%)", 100, 1, 400), fx::check("mirror_edges", "端を反転してつなぐ", true),
           fx::num("phase", "位相", 0, -3600, 3600), fx::num("speed", "位相の速度(度/秒)", 0, -3600, 3600)},
          &motion_tile);
  auto ext = [](const char* n, const char* l, float d) { return fx::num(n, l, d, 0, 2000); };
  fx::add(abi, g++, "領域拡張タイル", "外側へ繰り返しや反射で広げる", {ext("left", "左", 200), ext("right", "右", 200), ext("top", "上", 120), ext("bottom", "下", 120), fx::choice("mode", "埋め方", 1, "繰り返し|反射|端を延長")}, &repe_tile);
  fx::add(abi, g++, "ミラー", "軸で反転した像をつなげる", {fx::num("angle", "軸の角度", 0, -360, 360), center("cx", "中心X"), center("cy", "中心Y"), fx::choice("side", "鏡像を置く側", 0, "右(下)側|左(上)側"), fx::num("fade", "鏡像の減衰", 0, 0, 100), fx::num("gap", "隙間", 0, 0, 500)}, &mirror);
  fx::add(abi, g++, "床面反射", "下に減衰する鏡像を置く", {fx::num("offset", "間隔", 6, 0, 1000), fx::num("opacity", "不透明度", 60, 0, 100), fx::num("fade", "反射の長さ(%)", 60, 1, 100), fx::num("blur", "ぼかし", 2, 0, 50, 0.1f)}, &reflection);
  fx::add(abi, g++, "分割画面複製", "縦横に分割し時間差で並べる(順に再生すると差が出る)", {fx::num("cols", "横の数", 3, 1, 8, 0.05f), fx::num("rows", "縦の数", 3, 1, 8, 0.05f), fx::num("delay", "時間差(フレーム)", 3, 0, 30, 0.1f), fx::num("gap", "隙間(%)", 2, 0, 90)}, &multi_frame);
}

} // namespace particle
