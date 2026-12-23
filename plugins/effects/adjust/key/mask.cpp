// 図形で切り抜くマスクと帯
#include "key_util.hpp"

namespace key {
namespace {

// 多角形(小数座標)を塗ったマスク
Mat polygon_mask(cv::Size size, const std::vector<cv::Point2f>& pts) {
  Mat mask = Mat::zeros(size, CV_8U);
  if(pts.size() < 3) return mask;
  std::vector<cv::Point> ip;
  for(const auto& q : pts) ip.emplace_back((int)std::lround(std::clamp(q.x, -1e5f, 1e5f) * 16), (int)std::lround(std::clamp(q.y, -1e5f, 1e5f) * 16));
  cv::fillPoly(mask, std::vector<std::vector<cv::Point>>{ip}, cv::Scalar(255), cv::LINE_AA, 4);
  return mask;
}

void apply_mask(Mat& m, Mat& mask, float feather, bool invert) {
  blur_mask(mask, feather);
  mul_alpha(m, mask, invert);
}

bool proc_shape_mask(void*, FilterInData* f, const Prop& p) {
  const int shape = fx::get_choice(p, "shape", 0); // 円|四角|三角|星|六角
  const float px = fx::get(p, "pos_x", 0), py = fx::get(p, "pos_y", 0);
  const float w = std::max(0.0f, fx::get(p, "width", 500)), h = std::max(0.0f, fx::get(p, "height", 500));
  const float rot   = fx::get(p, "rotation", 0) * PI / 180.0f;
  Mat m             = fx::view(f->img);
  const int n       = shape == 0 ? 180 : shape == 1 ? 4 : shape == 2 ? 3 : shape == 3 ? 10 : 6;
  const float start = shape == 1 ? -3 * PI / 4 : -PI / 2;
  std::vector<cv::Point2f> pts;
  for(int i = 0; i < n; i++) {
    const float a = start + 2 * PI * i / n;
    float r       = shape == 1 ? std::sqrt(2.0f) : 1.0f;
    if(shape == 3 && i % 2) r = 0.45f;
    const float x = std::cos(a) * r * w / 2, y = std::sin(a) * r * h / 2;
    pts.emplace_back(m.cols / 2.0f + px + x * std::cos(rot) - y * std::sin(rot), m.rows / 2.0f + py + x * std::sin(rot) + y * std::cos(rot));
  }
  Mat mask = polygon_mask(m.size(), pts);
  apply_mask(m, mask, std::clamp(fx::get(p, "feather", 0), 0.0f, 500.0f), fx::get_check(p, "invert", false));
  return true;
}

bool proc_poly_mask(void*, FilterInData* f, const Prop& p) {
  const int count = std::clamp((int)fx::get(p, "points", 5), 3, 8);
  Mat m           = fx::view(f->img);
  // 頂点は画像サイズに対する%(既定は五角形)
  const float dx[8] = {50, 90, 75, 25, 10, 10, 30, 70}, dy[8] = {5, 40, 92, 92, 40, 60, 5, 5};
  std::vector<cv::Point2f> pts;
  for(int i = 0; i < count; i++) {
    char xn[8], yn[8];
    snprintf(xn, sizeof(xn), "x%d", i + 1);
    snprintf(yn, sizeof(yn), "y%d", i + 1);
    pts.emplace_back(fx::get(p, xn, dx[i]) / 100.0f * m.cols, fx::get(p, yn, dy[i]) / 100.0f * m.rows);
  }
  Mat mask = polygon_mask(m.size(), pts);
  apply_mask(m, mask, std::clamp(fx::get(p, "feather", 0), 0.0f, 500.0f), fx::get_check(p, "invert", false));
  return true;
}

bool proc_hole_clip(void*, FilterInData* f, const Prop& p) {
  const float top = fx::get(p, "top", 150), bottom = fx::get(p, "bottom", 150), left = fx::get(p, "left", 250), right = fx::get(p, "right", 250);
  const int shape = fx::get_choice(p, "shape", 0); // 四角|楕円
  Mat m           = fx::view(f->img);
  const float x0 = left, x1 = m.cols - right, y0 = top, y1 = m.rows - bottom;
  if(x1 <= x0 || y1 <= y0) return true;
  std::vector<cv::Point2f> pts;
  if(shape == 1)
    for(int i = 0; i < 180; i++) pts.emplace_back((x0 + x1) / 2 + std::cos(i * PI / 90) * (x1 - x0) / 2, (y0 + y1) / 2 + std::sin(i * PI / 90) * (y1 - y0) / 2);
  else
    pts = {{x0, y0}, {x1 - 1, y0}, {x1 - 1, y1 - 1}, {x0, y1 - 1}};
  Mat mask = polygon_mask(m.size(), pts);
  apply_mask(m, mask, std::clamp(fx::get(p, "feather", 0), 0.0f, 500.0f), true);
  return true;
}

bool proc_fan_clip(void*, FilterInData* f, const Prop& p) {
  const float start = fx::get(p, "start", 0), sweep = std::clamp(fx::get(p, "sweep", 270), 0.0f, 360.0f);
  const float feather = std::max(0.0f, fx::get(p, "feather", 0));
  Mat m               = fx::view(f->img);
  const float cx = m.cols / 2.0f + fx::get(p, "center_x", 0), cy = m.rows / 2.0f + fx::get(p, "center_y", 0);
  if(sweep >= 360) return true;
  each(m, [&](cv::Vec4b& c, int x, int y) {
    const float dx = x + 0.5f - cx, dy = y + 0.5f - cy;
    // 12時方向を0として時計回り
    float a = std::atan2(dx, -dy) * 180 / PI - start;
    a -= std::floor(a / 360) * 360;
    const float inside = a <= sweep ? std::min(a, sweep - a) : -std::min(a - sweep, 360 - a); // 縁までの角度(内側が正)
    const float dist   = std::sin(std::clamp(inside, -90.0f, 90.0f) * PI / 180) * std::hypot(dx, dy);
    const float cover  = sweep <= 0 ? 0.0f : clamp01(dist / std::max(1.0f, feather) + 0.5f);
    c[3]               = u8(c[3] * cover);
  });
  return true;
}

bool proc_round_corner(void*, FilterInData* f, const Prop& p) {
  const float r[4]  = {fx::get(p, "radius_tl", 120), fx::get(p, "radius_tr", 120), fx::get(p, "radius_br", 120), fx::get(p, "radius_bl", 120)};
  Mat m             = fx::view(f->img);
  const float limit = std::min(m.cols, m.rows) / 2.0f;
  each(m, [&](cv::Vec4b& c, int x, int y) {
    const bool right = x * 2 >= m.cols, low = y * 2 >= m.rows;
    const float rad = std::clamp(r[low ? (right ? 2 : 3) : (right ? 1 : 0)], 0.0f, limit);
    const float qx = rad - (right ? m.cols - (x + 0.5f) : x + 0.5f), qy = rad - (low ? m.rows - (y + 0.5f) : y + 0.5f);
    if(qx > 0 && qy > 0) c[3] = u8(c[3] * clamp01(rad - std::hypot(qx, qy) + 0.5f));
  });
  return true;
}

bool proc_letterbox(void*, FilterInData* f, const Prop& p) {
  const float aspect  = std::clamp(fx::get(p, "aspect", 2.39f), 0.1f, 10.0f);
  const float soft    = std::max(0.0f, fx::get(p, "softness", 0));
  const mu::Vec4b col = fx::get_color(p, "color", mu::Vec4b(0, 0, 0, 255));
  Mat m               = fx::view(f->img);
  const bool vertical = aspect > (float)m.cols / m.rows; // 横長にするなら上下に帯
  const float bar     = vertical ? (m.rows - m.cols / aspect) / 2 : (m.cols - m.rows * aspect) / 2;
  each(m, [&](cv::Vec4b& c, int x, int y) {
    const float pos = (vertical ? y : x) + 0.5f, len = vertical ? m.rows : m.cols;
    const float d     = bar - std::min(pos, len - pos); // 帯の内側が正
    const float cover = clamp01(d / std::max(1.0f, soft) + 0.5f) * col[3] / 255.0f;
    if(cover <= 0) return;
    for(int i = 0; i < 3; i++) c[i] = u8(c[i] + (col[i] - c[i]) * cover);
    c[3] = u8(c[3] + (255 - c[3]) * cover);
  });
  return true;
}

} // namespace

void register_mask(mu::ABIContext* abi) {
  fx::add(abi, 0x22200, "図形マスク", "図形で切り抜く",
          {fx::choice("shape", "図形", 0, "円|四角|三角|星|六角"), fx::num("pos_x", "位置X", 0, -4000, 4000), fx::num("pos_y", "位置Y", 0, -4000, 4000), fx::num("width", "幅", 500, 0, 8000), fx::num("height", "高さ", 500, 0, 8000), fx::num("rotation", "回転", 0, -360, 360),
           fx::num("feather", "ぼかし", 0, 0, 500), fx::check("invert", "反転", false)},
          &proc_shape_mask);
  fx::add(abi, 0x22201, "多角形マスク(ロト)", "頂点で指定した領域を切り抜く(座標は画像に対する%)",
          {fx::num("points", "頂点数", 5, 3, 8, 0.05f), fx::num("x1", "X1", 50, -100, 200), fx::num("y1", "Y1", 5, -100, 200), fx::num("x2", "X2", 90, -100, 200), fx::num("y2", "Y2", 40, -100, 200), fx::num("x3", "X3", 75, -100, 200), fx::num("y3", "Y3", 92, -100, 200),
           fx::num("x4", "X4", 25, -100, 200), fx::num("y4", "Y4", 92, -100, 200), fx::num("x5", "X5", 10, -100, 200), fx::num("y5", "Y5", 40, -100, 200), fx::num("x6", "X6", 10, -100, 200), fx::num("y6", "Y6", 60, -100, 200), fx::num("x7", "X7", 30, -100, 200), fx::num("y7", "Y7", 5, -100, 200),
           fx::num("x8", "X8", 70, -100, 200), fx::num("y8", "Y8", 5, -100, 200), fx::num("feather", "ぼかし", 0, 0, 500), fx::check("invert", "反転", false)},
          &proc_poly_mask);
  fx::add(abi, 0x22202, "中抜きクリッピング", "内側をくり抜く",
          {fx::num("top", "上の残し", 150, 0, 4000), fx::num("bottom", "下の残し", 150, 0, 4000), fx::num("left", "左の残し", 250, 0, 4000), fx::num("right", "右の残し", 250, 0, 4000), fx::choice("shape", "穴の形", 0, "四角|楕円"), fx::num("feather", "ぼかし", 0, 0, 500)}, &proc_hole_clip);
  fx::add(abi, 0x22203, "扇クリッピング", "扇形の範囲だけを残す", {fx::num("start", "開始角", 0, -3600, 3600), fx::num("sweep", "開き", 270, 0, 360), fx::num("feather", "ぼかし", 0, 0, 500), fx::num("center_x", "中心X", 0, -4000, 4000), fx::num("center_y", "中心Y", 0, -4000, 4000)}, &proc_fan_clip);
  fx::add(abi, 0x22204, "角丸め", "画像の四隅を丸く切る", {fx::num("radius_tl", "左上", 120, 0, 4000), fx::num("radius_tr", "右上", 120, 0, 4000), fx::num("radius_br", "右下", 120, 0, 4000), fx::num("radius_bl", "左下", 120, 0, 4000)}, &proc_round_corner);
  fx::add(abi, 0x22205, "レターボックス", "帯を入れて画角を作る", {fx::num("aspect", "画角(横/縦)", 2.39f, 0.1f, 10, 0.01f), fx::num("softness", "ぼかし", 0, 0, 1000), fx::color("color", "帯の色", 0, 0, 0)}, &proc_letterbox);
}

} // namespace key
