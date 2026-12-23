// 画像の複製を並べる: ランダム、円、螺旋、リピーター、格子、コラージュ、立方体
#include "particle.hpp"

namespace particle {
namespace {

// 複製を中心からreach_x, reach_yの範囲に置けるキャンバス
inline cv::Mat canvas(const cv::Mat& src, const cv::Mat& sp, float reach_x, float reach_y) {
  const float d = std::hypot((float)sp.cols, (float)sp.rows) / 2;
  return fx::padded(blank(src.cols, src.rows), std::abs(reach_x) + d - src.cols / 2.0f, std::abs(reach_y) + d - src.rows / 2.0f);
}

bool random_scatter(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int count = count_of(p, 30, 1000), shape = fx::get_choice(p, "shape", 0);
  const float range = std::abs(fx::get(p, "range", 500)), size = std::max(1.0f, fx::get(p, "size", 200)), var = fx::clamp01(fx::get(p, "scale_rand", 50) / 100), rot = fx::get(p, "rot_rand", 30);
  const Rand r      = rand_of(p);
  const cv::Mat src = source(f), sp = sprite(src, size);
  cv::Mat dst = canvas(src, sp, range, shape == 0 ? range * src.rows / std::max(1, src.cols) : range);
  for(int k = 0; k < count; k++) {
    float x = r.signed1(k, 0), y = r.signed1(k, 1);
    if(shape == 0) y *= (float)src.rows / std::max(1, src.cols);
    if(shape != 0) {
      const float a = r(k, 0) * 2 * PI, d = shape == 1 ? std::sqrt(r(k, 1)) : 1.0f;
      x = std::cos(a) * d, y = std::sin(a) * d;
    }
    stamp(dst, sp, dst.cols / 2.0f + x * range, dst.rows / 2.0f + y * range, 1 - var * r(k, 2), rot * r.signed1(k, 3));
  }
  return fx::output(f, dst);
}

bool circle_array(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int count    = count_of(p, 8, 500);
  const float radius = fx::get(p, "radius", 280), size = std::max(1.0f, fx::get(p, "size", 220));
  const float rot   = fx::get(p, "rotation", 0) + fx::get(p, "speed", 20) * fx::time_sec(f);
  const bool face   = fx::get_check(p, "face_center", true);
  const cv::Mat src = source(f), sp = sprite(src, size);
  cv::Mat dst = canvas(src, sp, radius, radius);
  for(int k = 0; k < count; k++) {
    const float a = rot + 360.0f * k / count, t = rad(a - 90);
    stamp(dst, sp, dst.cols / 2.0f + std::cos(t) * radius, dst.rows / 2.0f + std::sin(t) * radius, 1, face ? a : 0.0f);
  }
  return fx::output(f, dst);
}

bool spiral_array(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int count = count_of(p, 48, 1000), mode = fx::get_choice(p, "mode", 0);
  const float radius = fx::get(p, "radius", 420), turns = fx::get(p, "turns", 3), size = std::max(1.0f, fx::get(p, "size", 130));
  const float spin  = rad(fx::get(p, "speed", 30) * fx::time_sec(f));
  const cv::Mat src = source(f), sp = sprite(src, size);
  cv::Mat dst = canvas(src, sp, radius * 1.1f, radius * 1.1f);
  struct Item {
    float x, y, z, s, a;
  };
  std::vector<Item> items(count);
  for(int k = 0; k < count; k++) {
    const float u = (float)k / std::max(1, count), a = spin + u * turns * 2 * PI;
    if(mode == 0) // 螺旋
      items[k] = {std::cos(a) * radius * u, std::sin(a) * radius * u, u, 0.2f + 0.8f * u, a * 180 / PI + 90};
    else { // トーラス: 大円に沿って小円を巻く(傾けて見る)
      const float big = spin + u * 2 * PI, small = u * turns * 8 * 2 * PI;
      const float R = radius * 0.75f + std::cos(small) * radius * 0.25f, h = std::sin(small) * radius * 0.25f;
      const float z = std::sin(big) * R;
      items[k]      = {std::cos(big) * R, z * 0.45f + h, z, 1 + z / std::max(1.0f, std::abs(radius)) * 0.4f, 0};
    }
  }
  std::stable_sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.z < b.z; });
  for(const auto& it : items) stamp(dst, sp, dst.cols / 2.0f + it.x, dst.rows / 2.0f + it.y, it.s, it.a);
  return fx::output(f, dst);
}

bool repeater(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int copies = std::clamp((int)fx::get(p, "copies", 6), 1, 100);
  const float ox = fx::get(p, "offset_x", 70), oy = fx::get(p, "offset_y", 40), rot = fx::get(p, "rotation", 8), scale = std::clamp(fx::get(p, "scale", 90) / 100, 0.0f, 2.0f);
  const float step = fx::clamp01(fx::get(p, "opacity_step", 12) / 100), size = std::max(1.0f, fx::get(p, "size", 60)) / 100;
  const cv::Mat src = source(f), sp = sprite(src, std::max(src.cols, src.rows) * size);
  const float span = std::max(std::abs(ox), std::abs(oy)) * (copies - 1) / 2;
  cv::Mat dst      = canvas(src, sp, ox == 0 ? 0 : span, oy == 0 ? 0 : span);
  // 後ろの複製から順に描いて、元の1枚目が一番手前になる
  for(int k = copies - 1; k >= 0; k--) {
    const float t = k - (copies - 1) / 2.0f;
    stamp(dst, sp, dst.cols / 2.0f + ox * t, dst.rows / 2.0f + oy * t, std::min(4.0f, std::pow(scale, (float)k)), rot * k, fx::clamp01(1 - step * k));
  }
  return fx::output(f, dst);
}

bool grid_replicate(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int cols = std::clamp((int)fx::get(p, "cols", 4), 1, 64), rows = std::clamp((int)fx::get(p, "rows", 4), 1, 64);
  const float rot = fx::get(p, "rand_rot", 15), flip = fx::clamp01(fx::get(p, "rand_flip", 30) / 100), gap = std::clamp(fx::get(p, "gap", 8) / 100, 0.0f, 0.9f);
  const Rand r      = rand_of(p);
  const cv::Mat src = source(f);
  cv::Mat cell, dst = blank(src.cols, src.rows);
  cv::resize(src, cell, cv::Size(std::max(1, (int)(src.cols * (1 - gap) / cols)), std::max(1, (int)(src.rows * (1 - gap) / rows))), 0, 0, cv::INTER_AREA);
  for(int j = 0; j < rows; j++)
    for(int i = 0; i < cols; i++) {
      const int k    = j * cols + i;
      const float sx = r(k, 0) < flip ? -1.0f : 1.0f, sy = r(k, 1) < flip / 2 ? -1.0f : 1.0f;
      fx::blit(dst, cell, fx::place(cell, (i + 0.5f) * src.cols / cols, (j + 0.5f) * src.rows / rows, sx, sy, rot * r.signed1(k, 2)));
    }
  return fx::output(f, dst);
}

bool collage(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const int count  = std::clamp((int)fx::get(p, "count", 6), 1, 100);
  const float size = std::max(8.0f, fx::get(p, "size", 420)), border = std::clamp(fx::get(p, "frame", 4), 0.0f, 30.0f) / 100;
  const float angle = fx::get(p, "angle", 18), shadow = fx::clamp01(fx::get(p, "shadow", 50) / 100), spread = std::abs(fx::get(p, "spread", 320));
  const Rand r      = rand_of(p);
  const cv::Mat src = source(f), photo = sprite(src, size);
  const int m = (int)std::lround(std::max(photo.cols, photo.rows) * border);
  cv::Mat card(photo.rows + m * 4, photo.cols + m * 2, CV_8UC4, cv::Scalar(248, 246, 240, 255)); // 下の余白を広くする
  cv::Mat inner = card(cv::Rect(m, m, photo.cols, photo.rows));
  fx::blit(inner, photo, cv::Matx23f(1, 0, 0, 0, 1, 0));
  // 影は1回だけ作る(外側にぼかす)
  const int blur = std::max(2, (int)(size * 0.04f));
  cv::Mat shade(card.rows + blur * 4, card.cols + blur * 4, CV_8UC4, cv::Scalar(0, 0, 0, 0));
  shade(cv::Rect(blur * 2, blur * 2, card.cols, card.rows)).setTo(cv::Scalar(0, 0, 0, 255 * shadow));
  cv::blur(shade, shade, cv::Size(blur * 2 + 1, blur * 2 + 1));
  cv::Mat dst = canvas(src, card, spread, spread * 0.6f);
  for(int k = 0; k < count; k++) {
    const bool last = k == count - 1; // 一番上は中央に置く
    const float x = dst.cols / 2.0f + (last ? 0 : r.signed1(k, 0) * spread), y = dst.rows / 2.0f + (last ? 0 : r.signed1(k, 1) * spread * 0.6f);
    const float a = angle * r.signed1(k, 2);
    stamp(dst, shade, x + blur, y + blur, 1, a);
    stamp(dst, card, x, y, 1, a);
  }
  return fx::output(f, dst);
}

bool cube_array(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float size = std::max(1.0f, fx::get(p, "size", 340));
  const float t    = fx::time_sec(f);
  const float ax = rad(fx::get(p, "rot_x", -25)), ay = rad(fx::get(p, "rot_y", 35) + fx::get(p, "speed", 30) * t);
  const float light = fx::clamp01(fx::get(p, "light", 60) / 100);
  const cv::Mat src = source(f);
  cv::Mat face;
  const int n = std::clamp((int)size, 1, 1024);
  cv::resize(src, face, cv::Size(n, n), 0, 0, cv::INTER_AREA);
  cv::Mat dst = canvas(src, face, size * 0.6f, size * 0.6f);
  auto turn   = [&](cv::Vec3f v) {
    const float x = v[0] * std::cos(ay) + v[2] * std::sin(ay), z = -v[0] * std::sin(ay) + v[2] * std::cos(ay);
    return cv::Vec3f(x, v[1] * std::cos(ax) - z * std::sin(ax), v[1] * std::sin(ax) + z * std::cos(ax));
  };
  const float h = size / 2, cam = size * 3.5f;
  // 各面の法線と、面の右/下方向
  const cv::Vec3f faces[6][3] = {{{0, 0, -1}, {1, 0, 0}, {0, 1, 0}}, {{1, 0, 0}, {0, 0, 1}, {0, 1, 0}}, {{0, 0, 1}, {-1, 0, 0}, {0, 1, 0}}, {{-1, 0, 0}, {0, 0, -1}, {0, 1, 0}}, {{0, -1, 0}, {1, 0, 0}, {0, 0, -1}}, {{0, 1, 0}, {1, 0, 0}, {0, 0, 1}}};
  for(const auto& fc : faces) {
    const cv::Vec3f normal = turn(fc[0]), center = normal * h;
    // カメラ(z=-cam)から見て裏の面は描かない(立方体は凸なので並べ替え不要)
    if(normal.dot(cv::Vec3f(0, 0, -cam) - center) <= 0) continue;
    const float lit = std::max(0.0f, normal.dot(cv::normalize(cv::Vec3f(-0.4f, -0.6f, -0.7f))));
    cv::Point2f q[4];
    const float su[4] = {-1, 1, 1, -1}, sv[4] = {-1, -1, 1, 1};
    for(int i = 0; i < 4; i++) {
      const cv::Vec3f v = turn(fc[0] * h + fc[1] * (su[i] * h) + fc[2] * (sv[i] * h));
      const float k     = cam / (cam + v[2]);
      q[i]              = {dst.cols / 2.0f + v[0] * k, dst.rows / 2.0f + v[1] * k};
    }
    const cv::Point2f s[4] = {{0, 0}, {(float)n, 0}, {(float)n, (float)n}, {0, (float)n}};
    const cv::Matx33d H    = cv::Matx33d(cv::getPerspectiveTransform(s, q));
    if(std::abs(cv::determinant(H)) < 1e-9) continue;
    const cv::Matx33d inv = H.inv();
    const float shade     = 1 - light + light * (0.35f + 0.85f * lit);
    const cv::Rect box    = cv::boundingRect(std::vector<cv::Point2f>(q, q + 4)) & cv::Rect(0, 0, dst.cols, dst.rows);
#pragma omp parallel for
    for(int y = box.y; y < box.y + box.height; y++)
      for(int x = box.x; x < box.x + box.width; x++) {
        const cv::Vec3d w = inv * cv::Vec3d(x + 0.5, y + 0.5, 1);
        const float u = (float)(w[0] / w[2]), v = (float)(w[1] / w[2]);
        if(u < 0 || v < 0 || u > n || v > n) continue;
        cv::Vec4f c = fx::sample(face, u, v, fx::Edge::Clamp);
        for(int i = 0; i < 3; i++) c[i] *= shade;
        fx::over(dst.at<cv::Vec4b>(y, x), c);
      }
  }
  return fx::output(f, dst);
}

} // namespace

void add_array(mu::ABIContext* abi, uint64_t g) {
  const auto seed = fx::num("seed", "シード", 1, 0, 9999);
  auto count      = [](float d) { return fx::num("count", "個数", d, 0, 500); };
  auto size       = [](float d) { return fx::num("size", "複製の大きさ", d, 1, 2000); };
  fx::add(abi, g++, "ランダム配置", "複製をランダムな位置に置く", {count(30), fx::num("range", "範囲", 500, 0, 2000), fx::choice("shape", "範囲の形", 0, "矩形|円|円周"), size(200), fx::num("scale_rand", "大きさのばらつき", 50, 0, 100), fx::num("rot_rand", "回転のばらつき", 30, 0, 180), seed},
          &random_scatter);
  fx::add(abi, g++, "円形配置", "複製を円周上に並べる", {count(8), fx::num("radius", "半径", 280, -2000, 2000), size(220), fx::num("rotation", "回転", 0, -360, 360), fx::num("speed", "回転速度(度/秒)", 20, -720, 720), fx::check("face_center", "中心を向く", true)}, &circle_array);
  fx::add(abi, g++, "螺旋・トーラス配置", "複製を螺旋やトーラス状に並べる", {count(48), fx::num("radius", "半径", 420, 0, 2000), fx::num("turns", "巻き数", 3, -20, 20, 0.05f), fx::choice("mode", "形", 0, "螺旋|トーラス"), size(130), fx::num("speed", "回転速度(度/秒)", 30, -720, 720)},
          &spiral_array);
  fx::add(abi, g++, "リピーター", "位置・回転・拡大をずらしながら複製する",
          {fx::num("copies", "複製数", 6, 1, 100, 0.2f), fx::num("offset_x", "ずらし量X", 70, -1000, 1000), fx::num("offset_y", "ずらし量Y", 40, -1000, 1000), fx::num("rotation", "回転(1枚ごと)", 8, -360, 360), fx::num("scale", "拡大率(1枚ごと%)", 90, 0, 200),
           fx::num("opacity_step", "不透明度の減衰", 12, 0, 100), fx::num("size", "全体の大きさ(%)", 60, 1, 100)},
          &repeater);
  fx::add(abi, g++, "格子複製", "縦横に並べて乱数で向きを変える", {fx::num("cols", "横の数", 4, 1, 64, 0.1f), fx::num("rows", "縦の数", 4, 1, 64, 0.1f), fx::num("gap", "隙間(%)", 8, 0, 90), fx::num("rand_rot", "回転のばらつき", 15, 0, 180), fx::num("rand_flip", "反転する割合", 30, 0, 100), seed},
          &grid_replicate);
  fx::add(abi, g++, "ポラロイド風コラージュ", "写真の枠を付けて重ね置きする",
          {fx::num("count", "枚数", 6, 1, 100, 0.2f), size(420), fx::num("frame", "枠の幅(%)", 4, 0, 30, 0.1f), fx::num("angle", "傾き", 18, 0, 180), fx::num("shadow", "影", 50, 0, 100), fx::num("spread", "散らばり", 320, 0, 2000), seed}, &collage);
  fx::add(abi, g++, "立方体配置", "画像を立方体の6面に貼る", {fx::num("size", "一辺の長さ", 340, 1, 1024), fx::num("rot_x", "X回転", -25, -360, 360), fx::num("rot_y", "Y回転", 35, -360, 360), fx::num("speed", "回転速度(度/秒)", 30, -720, 720), fx::num("light", "陰影", 60, 0, 100)}, &cube_array);
}

} // namespace particle
