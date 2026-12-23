// 境界が動いて現れるワイプ
#include "tr_common.hpp"

namespace tr {
namespace {

void linear_wipe(Ctx& c) {
  const Axis a(c.num("angle", 0), c.w(), c.h());
  reveal(c, c.num("feather", 40) / a.len, [&](int x, int y) { return a.at(x, y); });
}

void clock_wipe(Ctx& c) {
  const float cx = c.w() * c.num("cx", 50) / 100, cy = c.h() * c.num("cy", 50) / 100;
  const float start = c.num("start", 0) / 360.0f, dir = c.choice("direction", 0) == 0 ? 1.0f : -1.0f;
  // 0度は12時方向
  reveal(c, c.num("feather", 2) / 100, [&](int x, int y) { return fract((std::atan2(x - cx, cy - y) / (2 * PI) - start) * dir); });
}

// 中心から形(角度ごとの半径表 R)が広がる順番で現す
void radial_shape(Ctx& c, const std::vector<float>& R, float rot_deg) {
  const float cx = c.w() * c.num("cx", 50) / 100, cy = c.h() * c.num("cy", 50) / 100;
  const float rot = rot_deg * PI / 180;
  const int n     = (int)R.size();
  auto dist       = [&](float x, float y) {
    const float dx = x - cx, dy = y - cy;
    const float i = fract((std::atan2(dy, dx) - rot) / (2 * PI)) * n;
    const int i0  = (int)i % n;
    const float r = R[i0] + (R[(i0 + 1) % n] - R[i0]) * (i - (int)i);
    return std::sqrt(dx * dx + dy * dy) / r;
  };
  float far = 1e-3f; // 画像の縁が全部入る大きさ
  for(int x = 0; x < c.w(); x += 4) far = std::max({far, dist((float)x, 0), dist((float)x, c.h() - 1.0f)});
  for(int y = 0; y < c.h(); y += 4) far = std::max({far, dist(0, (float)y), dist(c.w() - 1.0f, (float)y)});
  far = std::max({far, dist(c.w() - 1.0f, c.h() - 1.0f)}) * 1.01f;
  reveal(c, c.num("feather", 2) / 100, [&](int x, int y) { return dist((float)x, (float)y) / far; });
}

// 頂点列(原点中心、原点から見て星形)を角度ごとの半径表にする
std::vector<float> radius_table(const std::vector<cv::Point2f>& v) {
  std::vector<float> R(720, 0.05f);
  for(size_t k = 0; k < R.size(); k++) {
    const float th = 2 * PI * k / R.size(), dx = std::cos(th), dy = std::sin(th);
    for(size_t i = 0; i < v.size(); i++) {
      const cv::Point2f a = v[i], e = v[(i + 1) % v.size()] - a;
      const float den = dx * e.y - dy * e.x;
      if(std::abs(den) < 1e-6f) continue;
      const float r = (a.x * e.y - a.y * e.x) / den, s = (a.x * dy - a.y * dx) / den;
      if(r > R[k] && s >= -1e-4f && s <= 1.0001f) R[k] = r;
    }
  }
  return R;
}

std::vector<cv::Point2f> star_points(int points, float inner) {
  std::vector<cv::Point2f> v;
  for(int i = 0; i < points * 2; i++) {
    const float th = PI * i / points - PI / 2, r = i % 2 == 0 ? 1.0f : inner;
    v.emplace_back(r * std::cos(th), r * std::sin(th));
  }
  return v;
}

void iris_wipe(Ctx& c) {
  const int shape = c.choice("shape", 0);
  if(shape == 0) return radial_shape(c, std::vector<float>(8, 1.0f), 0);
  const int n = shape == 1 ? 4 : shape == 2 ? 3 : shape == 3 ? 5 : 6;
  std::vector<cv::Point2f> v;
  for(int i = 0; i < n; i++) {
    const float th = 2 * PI * i / n - PI / 2 + (n == 4 ? PI / 4 : 0);
    v.emplace_back(std::cos(th), std::sin(th));
  }
  radial_shape(c, radius_table(v), c.num("rotation", 0));
}

void star_wipe(Ctx& c) {
  const int n = std::clamp((int)c.num("points", 5), 3, 24);
  // 回転しながら開く
  radial_shape(c, radius_table(star_points(n, std::clamp(c.num("inner", 45) / 100, 0.05f, 1.0f))), c.num("rotation", 0) + (1 - c.t) * c.num("spin", 90));
}

void heart_wipe(Ctx& c) {
  std::vector<cv::Point2f> v;
  for(int i = 0; i < 90; i++) {
    const float a = 2 * PI * i / 90, s = std::sin(a);
    v.emplace_back(16 * s * s * s / 17, -(13 * std::cos(a) - 5 * std::cos(2 * a) - 2 * std::cos(3 * a) - std::cos(4 * a) + 2) / 17);
  }
  radial_shape(c, radius_table(v), 0);
}

void diamond_wipe(Ctx& c) {
  const float s = std::max(c.num("size", 80), 2.0f);
  const Axis a(c.num("angle", 0), c.w(), c.h());
  const float sweep = clamp01(c.num("sweep", 40) / 100);
  reveal(c, c.num("feather", 3) / 100, [&](int x, int y) {
    const float d = std::abs(fract(x / s) - 0.5f) + std::abs(fract(y / s) - 0.5f);
    return d * (1 - sweep) + a.at(x, y) * sweep;
  });
}

void blinds(Ctx& c) {
  const float width = std::max(c.num("width", 80), 2.0f);
  const Axis a(c.num("angle", 90), c.w(), c.h());
  reveal(c, c.num("feather", 2) / width, [&](int x, int y) { return fract(a.pos(x, y) / width); });
}

void barn_door(Ctx& c) {
  const bool vertical = c.choice("axis", 0) == 1;
  const bool close    = c.choice("direction", 0) == 1; // 外側から閉じる
  const float half    = std::max((vertical ? c.h() : c.w()) / 2.0f, 1.0f);
  reveal(c, c.num("feather", 4) / half, [&](int x, int y) {
    const float d = std::min(std::abs((vertical ? y : x) + 0.5f - half) / half, 1.0f);
    return close ? 1 - d : d;
  });
}

void jaws(Ctx& c) {
  const Axis along(c.num("angle", 0), c.w(), c.h()), across(c.num("angle", 0) + 90, c.w(), c.h());
  const float teeth = std::max(c.num("teeth", 12), 1.0f), height = std::max(c.num("height", 60), 0.0f);
  const float half = across.len / 2, total = half + height;
  reveal(c, 1.5f / total, [&](int x, int y) {
    const float tri = std::abs(fract(along.at(x, y) * teeth) * 2 - 1);
    return clamp01((std::abs(across.pos(x, y) - half) + tri * height) / total);
  });
}

} // namespace

void register_wipes() {
  const auto cx = fx::num("cx", "中心X(%)", 50, -50, 150), cy = fx::num("cy", "中心Y(%)", 50, -50, 150), feather = fx::num("feather", "ぼかし(%)", 2, 0, 100, 0.5f);
  add<linear_wipe>("直線ワイプ", "指定角度の境界で現れる", fx::num("angle", "角度", 20, -360, 360), fx::num("feather", "ぼかし(px)", 40, 0, 2000));
  add<clock_wipe>("時計ワイプ", "針が回るように現れる", fx::num("start", "開始角度", 0, -360, 360), fx::choice("direction", "回転方向", 0, "時計回り|反時計回り"), cx, cy, feather);
  add<iris_wipe>("アイリスワイプ", "円や多角形が広がって現れる", fx::choice("shape", "形", 0, "円|四角|三角|五角|六角"), fx::num("rotation", "形の回転", 0, -360, 360), cx, cy, feather);
  add<star_wipe>("星形ワイプ", "星型が広がって現れる", fx::num("points", "頂点の数", 5, 3, 24, 0.1f), fx::num("inner", "内側の半径(%)", 45, 5, 100), fx::num("rotation", "角度", 0, -360, 360), fx::num("spin", "開きながら回る角度", 90, -720, 720), cx, cy, feather);
  add<heart_wipe>("ハートワイプ", "ハート形が広がる", cx, cy, feather);
  add<diamond_wipe>("ひし形ワイプ", "ひし形の格子で現れる", fx::num("size", "格子の大きさ(px)", 80, 2, 1000), fx::num("sweep", "流れる強さ(%)", 40, 0, 100), fx::num("angle", "流れる角度", 0, -360, 360), fx::num("feather", "ぼかし(%)", 3, 0, 100));
  add<blinds>("ブラインド", "短冊状に開いて現れる", fx::num("angle", "角度", 90, -360, 360), fx::num("width", "短冊の幅(px)", 80, 2, 1000), fx::num("feather", "ぼかし(px)", 2, 0, 500));
  add<barn_door>("扉開き", "中央から左右/上下に割れて現れる", fx::choice("axis", "割れる向き", 0, "左右|上下"), fx::choice("direction", "方向", 0, "中央から開く|外側から閉じる"), fx::num("feather", "ぼかし(px)", 4, 0, 500));
  add<jaws>("ギザ刃ワイプ", "ギザギザの境界で割れる", fx::num("teeth", "歯の数", 12, 1, 100), fx::num("height", "歯の高さ(px)", 60, 0, 1000), fx::num("angle", "角度", 0, -360, 360));
}

} // namespace tr
