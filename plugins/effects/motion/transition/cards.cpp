// 板やタイルが3次元で回って現れる
#include "three_d.hpp"

namespace tr {
namespace {

// 回転で手前に傾くほど明るく/奥ほど暗くする
float shade(float angle) { return 0.45f + 0.55f * std::abs(std::cos(angle)); }

struct Canvas {
  cv::Mat tex, dst;
  Camera cam;
  Canvas(Ctx& c, float persp, int px = 0, int py = 0) {
    premultiply(c.src, tex);
    dst = cv::Mat(c.h() + py * 2, c.w() + px * 2, CV_8UC4, cv::Scalar::all(0));
    // 遠近(%)が大きいほど焦点距離を短くする
    const float f = std::max(c.w(), c.h()) * 100.0f / std::max(persp, 1.0f) * 1.2f;
    cam           = {dst.cols / 2.0f, dst.rows / 2.0f, f};
  }
  void finish(Ctx& c) {
    unpremultiply(dst);
    if(dst.size() == c.out.size())
      dst.copyTo(c.out);
    else
      c.out = dst;
  }
};

// タイル(col,row)ごとに f(元の矩形, 時間差0..1, 乱数番号) を呼ぶ
template <class F> void for_tiles(int w, int h, int cols, int rows, int order, const F& f) {
  cols = std::clamp(cols, 1, w);
  rows = std::clamp(rows, 1, h);
  for(int j = 0; j < rows; j++)
    for(int i = 0; i < cols; i++) {
      const cv::Rect r(i * w / cols, j * h / rows, (i + 1) * w / cols - i * w / cols, (j + 1) * h / rows - j * h / rows);
      const float u = cols > 1 ? float(i) / (cols - 1) : 0.5f, v = rows > 1 ? float(j) / (rows - 1) : 0.5f;
      const float d = order == 0 ? u : order == 1 ? v : order == 2 ? std::sqrt((u - 0.5f) * (u - 0.5f) + (v - 0.5f) * (v - 0.5f)) * 1.414f : fx::hash01(i, j, 5);
      f(r, d, j * cols + i);
    }
}

void grid_flip(Ctx& c) {
  Canvas cv_(c, c.num("persp", 60));
  const Vec4b back   = c.color("back", Vec4b(30, 30, 40, 255));
  const float random = clamp01(c.num("randomness", 60) / 100);
  for_tiles(c.w(), c.h(), (int)c.num("cols", 8), (int)c.num("rows", 5), 0, [&](cv::Rect r, float u, int id) {
    const float delay = u * (1 - random) + fx::hash01(id, 1, 9) * random;
    const float lt    = clamp01(c.t * 2 - delay);
    if(lt <= 0) return;
    const float ang = (1 - lt) * PI;
    Camera cam      = cv_.cam;
    cam.cx          = r.x + r.width / 2.0f; // タイルごとの中心で遠近を掛ける
    cam.cy          = r.y + r.height / 2.0f;
    draw_quad(cv_.dst, cv_.tex(r), rotated_rect({cam.cx, cam.cy, 0}, (float)r.width, (float)r.height, 0, ang), cam, shade(ang), &back, clamp01(lt * 4));
  });
  cv_.finish(c);
}

void card_wipe(Ctx& c) {
  const float scatter = std::max(c.num("scatter", 50) / 100, 0.0f);
  const int axis      = c.choice("axis", 1);
  const int px = pad_px(c.w(), c.num("margin", 20)), py = pad_px(c.h(), c.num("margin", 20));
  Canvas cv_(c, c.num("persp", 60), px, py);
  const Vec4b back = c.color("back", Vec4b(235, 235, 235, 255));
  struct Card {
    cv::Rect r;
    Quad3 q;
    float light, alpha, z;
  };
  std::vector<Card> cards;
  for_tiles(c.w(), c.h(), (int)c.num("cols", 8), (int)c.num("rows", 5), c.choice("order", 0), [&](cv::Rect r, float d, int id) {
    const float lt = smooth(c.t * 2 - d);
    if(lt <= 0) return;
    const float u = 1 - lt, ang = u * PI;
    const cv::Point3f cen(px + r.x + r.width / 2.0f + (fx::hash01(id, 2) - 0.5f) * c.w() * scatter * u, py + r.y + r.height / 2.0f + (fx::hash01(id, 3) - 0.5f) * c.h() * scatter * u, -fx::hash01(id, 4) * cv_.cam.focal * scatter * u * 0.6f);
    cards.push_back({r, rotated_rect(cen, (float)r.width, (float)r.height, axis == 0 ? ang : 0, axis == 1 ? ang : 0), shade(ang), clamp01(lt * 5), cen.z});
  });
  std::stable_sort(cards.begin(), cards.end(), [](const Card& a, const Card& b) { return a.z > b.z; }); // 奥から描く
  for(const auto& k : cards) draw_quad(cv_.dst, cv_.tex(k.r), k.q, cv_.cam, k.light, &back, k.alpha);
  cv_.finish(c);
}

void cube_rotate(Ctx& c) {
  const bool vertical = c.choice("axis", 0) == 1;
  Canvas cv_(c, c.num("persp", 50));
  const float ang = (1 - c.t) * PI / 2;
  const float w = (float)c.w(), h = (float)c.h(), half = (vertical ? h : w) / 2;
  const Vec4b side = c.color("side", Vec4b(50, 60, 90, 255));
  // 立方体の中心(画面の奥 half)のまわりに面を回す。front=画像の面, その隣の面は単色
  auto face = [&](float a) {
    const cv::Point3f cen(w / 2 + (vertical ? 0 : half * std::sin(a)), h / 2 + (vertical ? half * std::sin(a) : 0), half - half * std::cos(a));
    return rotated_rect(cen, w, h, vertical ? -a : 0, vertical ? 0 : a);
  };
  cv::Mat color_tex(c.src.size(), CV_8UC4, cv::Scalar(side[0], side[1], side[2], 255));
  auto culled = [&](const Quad3& q) {
    std::vector<cv::Point2f> p;
    for(const auto& v : q) p.push_back(cv_.cam.project(v));
    return cv::contourArea(p, true) < 0;
  };
  const Quad3 front = face(ang), other = face(ang - PI / 2);
  if(side[3] > 0 && !culled(other)) draw_quad(cv_.dst, color_tex, other, cv_.cam, shade(ang - PI / 2), nullptr, side[3] / 255.0f);
  if(!culled(front)) draw_quad(cv_.dst, cv_.tex, front, cv_.cam, shade(ang));
  cv_.finish(c);
  scale_alpha(c.out, c.t * 4);
}

void flip_card(Ctx& c) {
  const bool x_axis = c.choice("axis", 0) == 1;
  Canvas cv_(c, c.num("persp", 60), 0, 0);
  const float ang  = (1 - c.t) * PI * std::max((float)std::lround(c.num("flips", 1) * 2), 1.0f) / 2;
  const Vec4b back = c.color("back", Vec4b(60, 60, 80, 255));
  const float lift = std::sin(c.t * PI) * cv_.cam.focal * 0.2f; // 回っている間は少し奥へ
  draw_quad(cv_.dst, cv_.tex, rotated_rect({c.w() / 2.0f, c.h() / 2.0f, lift}, (float)c.w(), (float)c.h(), x_axis ? ang : 0, x_axis ? 0 : ang), cv_.cam, shade(ang), &back);
  cv_.finish(c);
  scale_alpha(c.out, c.t * 4);
}

void swap(Ctx& c) {
  const float depth = std::max(c.num("depth", 100) / 100, 0.0f);
  const float side  = c.choice("side", 0) == 0 ? -1.0f : 1.0f;
  const int px      = pad_px(c.w(), c.num("margin", 35));
  Canvas cv_(c, c.num("persp", 60), px, pad_px(c.h(), c.num("margin", 35)));
  const float u = 1 - c.t;
  // 奥から横へ回り込んで正面に出る
  const cv::Point3f cen(cv_.dst.cols / 2.0f + side * std::sin(c.t * PI) * c.w() * 0.45f, cv_.dst.rows / 2.0f, u * depth * cv_.cam.focal * 1.5f);
  const Quad3 q = rotated_rect(cen, (float)c.w(), (float)c.h(), 0, -side * std::sin(c.t * PI) * 0.8f);
  draw_quad(cv_.dst, cv_.tex, q, cv_.cam, 0.4f + 0.6f * c.t);
  const float refl = clamp01(c.num("reflection", 30) / 100) * u;
  if(refl > 0) {
    // 下辺で折り返した床の映り込み
    const float bottom = std::max(q[2].y, q[3].y);
    Quad3 r            = q;
    for(auto& v : r) v.y = 2 * bottom - v.y;
    cv::Mat flipped;
    cv::flip(cv_.tex, flipped, 0);
    draw_quad(cv_.dst, flipped, {r[3], r[2], r[1], r[0]}, cv_.cam, 0.5f, nullptr, refl);
  }
  cv_.finish(c);
  scale_alpha(c.out, c.t * 2.5f);
}

// 紙を半径rの円筒に巻きながら開く。angle方向の先が巻かれている側
void page_turn(Ctx& c) {
  const Axis a(c.num("angle", 20), c.w(), c.h());
  const float r     = std::max(c.num("radius", 90), 2.0f);
  const float fold  = -r + c.t * (a.len + r); // これより先が巻かれる
  const float light = clamp01(c.num("back", 60) / 100);
  cv::Mat pm, res(c.src.size(), CV_8UC4, cv::Scalar::all(0));
  premultiply(c.src, pm);
  auto sample = [&](float x, float y) -> Vec4b {
    const int ix = (int)std::lround(x), iy = (int)std::lround(y);
    if(ix < 0 || iy < 0 || ix >= pm.cols || iy >= pm.rows) return Vec4b(0, 0, 0, 0);
    return pm.at<Vec4b>(iy, ix);
  };
#pragma omp parallel for schedule(static)
  for(int y = 0; y < res.rows; y++) {
    Vec4b* d = res.ptr<Vec4b>(y);
    for(int x = 0; x < res.cols; x++) {
      const float u = a.pos(x, y);
      // 紙の上の位置sにある画素を、下の層から順に重ねる
      auto put = [&](float s, bool back, float bright) {
        if(s > a.len) return;
        Vec4b v = sample(x + (s - u) * a.dx, y + (s - u) * a.dy);
        if(v[3] == 0) return;
        for(int i = 0; i < 3; i++) v[i] = cv::saturate_cast<uint8_t>((back ? v[i] * (1 - light) + v[3] * 0.93f * light : v[i]) * bright);
        over_pm(d[x], v);
      };
      if(u <= fold) {
        put(u, false, 1.0f - 0.35f * clamp01(1 - (fold - u) / r) * (fold < a.len ? 1 : 0));
        put(fold + PI * r + (fold - u), true, 0.95f);
      } else if(u <= fold + r) {
        const float th = std::asin(clamp01((u - fold) / r));
        put(fold + r * th, false, 0.55f + 0.45f * std::cos(th));
        put(fold + r * (PI - th), true, 0.7f + 0.3f * std::sin(th));
      }
    }
  }
  unpremultiply(res);
  res.copyTo(c.out);
}

} // namespace

void register_cards() {
  const auto persp = fx::num("persp", "遠近(%)", 60, 1, 200);
  const auto cols = fx::num("cols", "横の枚数", 8, 1, 60, 0.2f), rows = fx::num("rows", "縦の枚数", 5, 1, 40, 0.2f);
  add<grid_flip>("グリッドフリップ", "タイルが裏返って現れる", cols, rows, fx::num("randomness", "ばらつき(%)", 60, 0, 100), fx::color("back", "裏面の色", 30, 30, 40), persp);
  add<card_wipe>("カードワイプ", "カードが回転・飛来して揃う", cols, rows, fx::choice("axis", "回転軸", 1, "横軸|縦軸"), fx::choice("order", "順番", 0, "左から|上から|中心から|ランダム"), fx::num("scatter", "飛び散り(%)", 50, 0, 300), fx::num("margin", "枠外の余白(%)", 20, 0, 100),
                 fx::color("back", "裏面の色", 235, 235, 235), persp);
  add<cube_rotate>("キューブ回転", "立方体の面が回るように現れる", fx::choice("axis", "回る向き", 0, "横|縦"), fx::color("side", "隣の面の色", 50, 60, 90), fx::num("persp", "遠近(%)", 50, 1, 200));
  add<flip_card>("反転回転", "板が裏返るように現れる", fx::choice("axis", "回転軸", 0, "縦軸|横軸"), fx::num("flips", "回転数", 1, 0.5f, 10, 0.1f), fx::color("back", "裏面の色", 60, 60, 80), persp);
  add<swap>("スワップ", "奥から回り込んで前に出る", fx::choice("side", "回り込む側", 0, "左|右"), fx::num("depth", "奥行き(%)", 100, 0, 500), fx::num("reflection", "床の映り込み(%)", 30, 0, 100), fx::num("margin", "枠外の余白(%)", 35, 0, 100), persp);
  add<page_turn>("ページめくり", "紙を広げて現れる(アウトでめくれて消える)", fx::num("angle", "めくる角度", 20, -360, 360), fx::num("radius", "巻きの半径(px)", 90, 2, 1000), fx::num("back", "裏面の白さ(%)", 60, 0, 100));
}

} // namespace tr
