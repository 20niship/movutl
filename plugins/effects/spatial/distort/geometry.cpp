// 形を変える変形: コーナーピン、ベジェ/メッシュワープ、パペット、曲げ、傾斜、軸変形、3D回転
#include "distort.hpp"

namespace distort {
namespace {

// 画像の四隅をquad(左上,右上,右下,左下)へ射影する。はみ出す分はキャンバスを広げる
bool perspective(mu::FilterInData* f, const cv::Point2f quad[4]) {
  const cv::Mat src = fx::view(f->img).clone();
  const float w = (float)src.cols, h = (float)src.rows;
  float ex = 0, ey = 0;
  for(int i = 0; i < 4; i++) {
    ex = std::max({ex, -quad[i].x, quad[i].x - w});
    ey = std::max({ey, -quad[i].y, quad[i].y - h});
  }
  ex = std::min(ex, w), ey = std::min(ey, h);
  cv::Mat dst = fx::padded(cv::Mat(src.rows, src.cols, CV_8UC4, cv::Scalar(0, 0, 0, 0)), ex, ey);
  const cv::Point2f o((dst.cols - w) * 0.5f, (dst.rows - h) * 0.5f);
  const cv::Point2f from[4] = {{0, 0}, {w, 0}, {w, h}, {0, h}};
  cv::Point2f to[4];
  for(int i = 0; i < 4; i++) to[i] = quad[i] + o;
  // 面積がほぼ0の四角形は描かない
  if(std::abs(cv::contourArea(std::vector<cv::Point2f>(to, to + 4))) < 1.0) return fx::output(f, dst);
  const cv::Matx33d m = cv::Matx33d(cv::getPerspectiveTransform(from, to)).inv();
  fx::warp(dst, src, [&](float x, float y, float& sx, float& sy) {
    const double z = m(2, 0) * x + m(2, 1) * y + m(2, 2);
    if(std::abs(z) < 1e-9) return false;
    sx = (float)((m(0, 0) * x + m(0, 1) * y + m(0, 2)) / z);
    sy = (float)((m(1, 0) * x + m(1, 1) * y + m(1, 2)) / z);
    return true;
  });
  return fx::output(f, dst);
}

bool corner_pin(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  auto g                 = [&](const char* n, float def, float s) { return fx::get(p, n, def) / 100 * s; };
  const cv::Point2f q[4] = {{g("tlx", 10, w), g("tly", 15, h)}, {w + g("trx", -5, w), g("try", 0, h)}, {w + g("brx", 0, w), h + g("bry", 5, h)}, {g("blx", 20, w), h + g("bly", -10, h)}};
  return perspective(f, q);
}

bool flip3d(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float spin = fx::get(p, "speed", 0) * fx::time_sec(f);
  const float ax = rad(fx::get(p, "rot_x", 20)), ay = rad(fx::get(p, "rot_y", 40) + spin), az = rad(fx::get(p, "rot_z", 0));
  const float fov  = std::clamp(fx::get(p, "fov", 45), 1.0f, 150.0f);
  const float dist = std::hypot(w, h) * 0.5f / std::tan(rad(fov) / 2);
  cv::Point2f q[4];
  for(int i = 0; i < 4; i++) {
    float x = (i == 1 || i == 2 ? w : -w) / 2, y = (i >= 2 ? h : -h) / 2, z = 0;
    float t = x * std::cos(az) - y * std::sin(az);
    y = x * std::sin(az) + y * std::cos(az), x = t;
    t = y * std::cos(ax) - z * std::sin(ax);
    z = y * std::sin(ax) + z * std::cos(ax), y = t;
    t = x * std::cos(ay) + z * std::sin(ay);
    z = -x * std::sin(ay) + z * std::cos(ay), x = t;
    const float k = dist / std::max(dist * 0.1f, dist + z);
    q[i]          = {w / 2 + x * k, h / 2 + y * k};
  }
  return perspective(f, q);
}

bool bezier_warp(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  auto g         = [&](const char* n, float def) { return fx::get(p, n, def) / 100; };
  const float t1 = g("top1", -20) * h, t2 = g("top2", 10) * h, b1 = g("bottom1", -10) * h, b2 = g("bottom2", 20) * h;
  const float l1 = g("left1", 0) * w, l2 = g("left2", 0) * w, r1 = g("right1", 10) * w, r2 = g("right2", -10) * w;
  // 端点を固定した3次ベジェの膨らみ
  auto bulge = [](float t, float c1, float c2) { return 3 * (1 - t) * (1 - t) * t * c1 + 3 * (1 - t) * t * t * c2; };
  return mesh(f, 32, 32, [&](float u, float v) {
    const float dx = fx::mix(bulge(v, l1, l2), bulge(v, r1, r2), u);
    const float dy = fx::mix(bulge(u, t1, t2), bulge(u, b1, b2), v);
    return cv::Point2f(u * w + dx, v * h + dy);
  });
}

bool mesh_warp(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const int cols = std::clamp((int)fx::get(p, "cols", 4), 1, 12), rows = std::clamp((int)fx::get(p, "rows", 3), 1, 12);
  const int px = (int)fx::get(p, "px", 1), py = (int)fx::get(p, "py", 1), seed = (int)fx::get(p, "seed", 0);
  const float mx = fx::get(p, "move_x", 10) / 100 * w, my = fx::get(p, "move_y", 10) / 100 * h;
  const float amount = fx::get(p, "random", 25) / 100, t = fx::time_sec(f) * fx::get(p, "speed", 1);
  std::vector<cv::Point2f> off((cols + 1) * (rows + 1));
  for(int j = 0; j <= rows; j++)
    for(int i = 0; i <= cols; i++) {
      cv::Point2f o(0, 0);
      if(i > 0 && i < cols) o.x = std::sin(t + 6.28f * fx::hash01(i, j, seed)) * amount * w / cols;
      if(j > 0 && j < rows) o.y = std::cos(t * 1.3f + 6.28f * fx::hash01(i, j, seed + 1)) * amount * h / rows;
      if(i == px && j == py) o += cv::Point2f(mx, my);
      off[j * (cols + 1) + i] = o;
    }
  return mesh(f, cols * 8, rows * 8, [&](float u, float v) {
    const float gx = u * cols, gy = v * rows;
    const int i = std::min((int)gx, cols - 1), j = std::min((int)gy, rows - 1);
    const float a = fx::smooth(0, 1, gx - i), b = fx::smooth(0, 1, gy - j);
    auto at             = [&](int x, int y) { return off[y * (cols + 1) + x]; };
    const cv::Point2f o = (at(i, j) * (1 - a) + at(i + 1, j) * a) * (1 - b) + (at(i, j + 1) * (1 - a) + at(i + 1, j + 1) * a) * b;
    return cv::Point2f(u * w, v * h) + o;
  });
}

bool puppet(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float stiff      = std::clamp(fx::get(p, "stiffness", 2), 0.5f, 8.0f);
  auto g                 = [&](const std::string& n, float def) { return fx::get(p, n.c_str(), def) / 100; };
  const float defs[3][4] = {{20, 50, 0, 0}, {50, 50, 0, -30}, {80, 50, 0, 0}};
  cv::Point2f pin[3], move[3];
  for(int k = 0; k < 3; k++) {
    const std::string n = "p" + std::to_string(k + 1);
    pin[k]              = {g(n + "x", defs[k][0]) * w, g(n + "y", defs[k][1]) * h};
    move[k]             = {g(n + "dx", defs[k][2]) * w, g(n + "dy", defs[k][3]) * h};
  }
  return mesh(f, 40, 30, [&](float u, float v) {
    const cv::Point2f q(u * w, v * h);
    cv::Point2f sum(0, 0);
    float total = 0;
    for(int k = 0; k < 3; k++) {
      const float d  = std::hypot(q.x - pin[k].x, q.y - pin[k].y) / std::max(w, h);
      const float wk = 1.0f / (std::pow(d, stiff) + 1e-5f);
      sum += move[k] * wk;
      total += wk;
    }
    return q + sum * (1.0f / total);
  });
}

bool bend(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float ang     = rad(std::clamp(fx::get(p, "angle", 120), -360.0f, 360.0f));
  const bool vertical = fx::get_choice(p, "direction", 0) == 1;
  if(std::abs(ang) < 1e-3f) return true;
  const float len = vertical ? h : w, thick = vertical ? w : h;
  const float R     = len / ang * std::max(0.05f, fx::get(p, "radius", 100) / 100);
  const float mid   = len / std::abs(R) > 2 * PI ? 2 * PI * R : len / 1.0f * (R < 0 ? -1 : 1);
  const float sweep = mid / R; // 曲げ角(1周まで)
  // 全体が画面中央に来るように寄せる
  const float shift = R * (1 - std::cos(sweep / 2)) / 2;
  return mesh(f, vertical ? 8 : 64, vertical ? 64 : 8, [&](float u, float v) {
    const float along = vertical ? v : u, across = ((vertical ? u : v) - 0.5f) * thick;
    const float th = (along - 0.5f) * sweep;
    const float rr = R - (vertical ? -across : across);
    const float a = rr * std::sin(th), b = R - rr * std::cos(th) - shift;
    return vertical ? cv::Point2f(w / 2 - b, h / 2 + a) : cv::Point2f(w / 2 + a, h / 2 + b);
  });
}

bool skew(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float tx         = std::tan(rad(std::clamp(fx::get(p, "skew_x", 20), -80.0f, 80.0f))) * h / 2;
  const float ty         = std::tan(rad(std::clamp(fx::get(p, "skew_y", 0), -80.0f, 80.0f))) * w / 2;
  const cv::Point2f q[4] = {{tx, -ty}, {w + tx, ty}, {w - tx, h + ty}, {-tx, h - ty}};
  return perspective(f, q);
}

bool xy_deform(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float w = (float)f->img->width, h = (float)f->img->height;
  const float a = rad(fx::get(p, "angle", 30)), c = std::cos(a), s = std::sin(a);
  const float along = fx::get(p, "along", 140) / 100, cross = fx::get(p, "cross", 70) / 100;
  cv::Point2f q[4];
  for(int i = 0; i < 4; i++) {
    const float x = (i == 1 || i == 2 ? w : -w) / 2, y = (i >= 2 ? h : -h) / 2;
    const float u = (x * c + y * s) * along, v = (-x * s + y * c) * cross;
    q[i] = {w / 2 + u * c - v * s, h / 2 + u * s + v * c};
  }
  return perspective(f, q);
}

} // namespace

void add_geometry(mu::ABIContext* abi, uint64_t g) {
  auto pc = [](const char* n, const char* l, float d) { return fx::num(n, l, d, -200, 200, 0.5f); };
  fx::add(abi, g++, "コーナーピン", "四隅を動かして透視変形(値は画像サイズに対する%)", {pc("tlx", "左上X", 10), pc("tly", "左上Y", 15), pc("trx", "右上X", -5), pc("try", "右上Y", 0), pc("brx", "右下X", 0), pc("bry", "右下Y", 5), pc("blx", "左下X", 20), pc("bly", "左下Y", -10)}, &corner_pin);
  fx::add(abi, g++, "ベジェワープ", "4辺をベジェ曲線で曲げる",
          {pc("top1", "上辺 制御点1", -20), pc("top2", "上辺 制御点2", 10), pc("right1", "右辺 制御点1", 10), pc("right2", "右辺 制御点2", -10), pc("bottom1", "下辺 制御点1", -10), pc("bottom2", "下辺 制御点2", 20), pc("left1", "左辺 制御点1", 0), pc("left2", "左辺 制御点2", 0)}, &bezier_warp);
  fx::add(abi, g++, "メッシュワープ", "格子点を動かして局所的に変形",
          {fx::num("cols", "横分割", 4, 1, 12, 0.1f), fx::num("rows", "縦分割", 3, 1, 12, 0.1f), fx::num("px", "点の列", 1, 0, 12, 0.1f), fx::num("py", "点の行", 1, 0, 12, 0.1f), pc("move_x", "点の移動X", 10), pc("move_y", "点の移動Y", 10), fx::num("random", "ゆらぎ量", 25, 0, 100),
           fx::num("speed", "ゆらぎ速度", 1, 0, 20, 0.1f), fx::num("seed", "シード", 0, 0, 9999)},
          &mesh_warp);
  fx::add(abi, g++, "パペット変形", "3本のピンを動かして絵を曲げる",
          {pc("p1x", "ピン1 X", 20), pc("p1y", "ピン1 Y", 50), pc("p1dx", "ピン1 移動X", 0), pc("p1dy", "ピン1 移動Y", 0), pc("p2x", "ピン2 X", 50), pc("p2y", "ピン2 Y", 50), pc("p2dx", "ピン2 移動X", 0), pc("p2dy", "ピン2 移動Y", -30), pc("p3x", "ピン3 X", 80), pc("p3y", "ピン3 Y", 50),
           pc("p3dx", "ピン3 移動X", 0), pc("p3dy", "ピン3 移動Y", 0), fx::num("stiffness", "硬さ", 2, 0.5f, 8, 0.1f)},
          &puppet);
  fx::add(abi, g++, "曲げ", "画像を円弧に沿って曲げる", {fx::num("angle", "曲げ角", 120, -360, 360), fx::num("radius", "半径", 100, 10, 500), fx::choice("direction", "方向", 0, "横|縦")}, &bend);
  fx::add(abi, g++, "傾斜変形", "平行四辺形に傾ける", {fx::num("skew_x", "横の傾き", 20, -80, 80), fx::num("skew_y", "縦の傾き", 0, -80, 80)}, &skew);
  fx::add(abi, g++, "XY軸変形", "任意の軸方向に伸び縮みさせる", {fx::num("angle", "軸の角度", 30, -360, 360), fx::num("along", "軸方向の拡大率", 140, 0, 400), fx::num("cross", "直交方向の拡大率", 70, 0, 400)}, &xy_deform);
  fx::add(abi, g++, "3D回転(フリップ)", "X/Y/Z軸まわりの透視回転", {fx::num("rot_x", "X回転", 20, -360, 360), fx::num("rot_y", "Y回転", 40, -360, 360), fx::num("rot_z", "Z回転", 0, -360, 360), fx::num("fov", "画角", 45, 1, 150), fx::num("speed", "Y回転速度(度/秒)", 0, -720, 720)}, &flip3d);
}

} // namespace distort
