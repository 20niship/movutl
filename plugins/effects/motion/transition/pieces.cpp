// 破片や粒になる切り替え(進行度が下がるほど崩れる。アウトで砕けて消え、インで集まる)
#include "tr_common.hpp"

namespace tr {
namespace {

// 多角形の破片 poly を、重心まわりに回して offset だけ動かして dst へ重ねる。texとdstは乗算済みアルファ
void draw_piece(cv::Mat& dst, const cv::Mat& tex, const std::vector<cv::Point2f>& poly, cv::Point2f origin, cv::Point2f offset, float angle, float alpha) {
  const cv::Rect src_box = cv::boundingRect(poly) & cv::Rect(0, 0, tex.cols, tex.rows);
  if(src_box.empty() || alpha <= 0) return;
  cv::Point2f g(0, 0);
  for(const auto& p : poly) g += p;
  g *= 1.0f / poly.size();
  const float cs = std::cos(angle), sn = std::sin(angle);
  auto move = [&](cv::Point2f p) {
    const cv::Point2f d = p - g;
    return cv::Point2f(g.x + d.x * cs - d.y * sn, g.y + d.x * sn + d.y * cs) + offset + origin;
  };
  std::vector<cv::Point2f> moved;
  for(const auto& p : poly) moved.push_back(move(p));
  const cv::Rect box = cv::boundingRect(moved) & cv::Rect(0, 0, dst.cols, dst.rows);
  if(box.empty()) return;
  // 破片の形だけを切り出す
  cv::Mat mask(src_box.size(), CV_8U, cv::Scalar(0)), patch(src_box.size(), CV_8UC4, cv::Scalar::all(0));
  std::vector<cv::Point> local;
  for(const auto& p : poly) local.emplace_back((int)std::lround((p.x - src_box.x) * 16), (int)std::lround((p.y - src_box.y) * 16));
  cv::fillConvexPoly(mask, local, cv::Scalar(255), cv::LINE_8, 4);
  tex(src_box).copyTo(patch, mask);
  const cv::Point2f o = move(cv::Point2f((float)src_box.x, (float)src_box.y));
  const cv::Matx23d m(cs, -sn, o.x - box.x, sn, cs, o.y - box.y);
  cv::Mat warped;
  cv::warpAffine(patch, warped, m, box.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT);
  for(int y = 0; y < box.height; y++) {
    const Vec4b* s = warped.ptr<Vec4b>(y);
    Vec4b* d       = dst.ptr<Vec4b>(box.y + y) + box.x;
    for(int x = 0; x < box.width; x++)
      if(s[x][3]) over_pm(d[x], s[x], alpha);
  }
}

struct Stage {
  cv::Mat tex, dst;
  cv::Point2f origin;
  Stage(Ctx& c) {
    const int px = pad_px(c.w(), c.num("margin", 25)), py = pad_px(c.h(), c.num("margin", 25));
    premultiply(c.src, tex);
    dst    = cv::Mat(c.h() + py * 2, c.w() + px * 2, CV_8UC4, cv::Scalar::all(0));
    origin = cv::Point2f((float)px, (float)py);
  }
  void finish(Ctx& c) {
    unpremultiply(dst);
    if(dst.size() == c.out.size())
      dst.copyTo(c.out);
    else
      c.out = dst;
  }
};

void shatter(Ctx& c) {
  Stage st(c);
  const float size  = std::max(c.num("piece_size", 90), std::max(8.0f, std::max(c.w(), c.h()) / 80.0f));
  const float force = c.num("force", 100) / 100, gravity = c.num("gravity", 100) / 100;
  const int seed = (int)c.num("seed", 0);
  const int cols = std::max((int)std::ceil(c.w() / size), 1), rows = std::max((int)std::ceil(c.h() / size), 1);
  // 格子点をずらして三角形の破片に割る
  auto vertex = [&](int i, int j) {
    const float jx = i > 0 && i < cols ? (fx::hash01(i, j, seed) - 0.5f) * 0.7f : 0;
    const float jy = j > 0 && j < rows ? (fx::hash01(i, j, seed + 1) - 0.5f) * 0.7f : 0;
    return cv::Point2f((i + jx) * c.w() / cols, (j + jy) * c.h() / rows);
  };
  const cv::Point2f impact(c.w() * c.num("cx", 50) / 100, c.h() * c.num("cy", 50) / 100);
  const float diag = std::sqrt((float)c.w() * c.w() + (float)c.h() * c.h()), u = 1 - c.t;
  for(int j = 0; j < rows; j++)
    for(int i = 0; i < cols; i++)
      for(int k = 0; k < 2; k++) {
        const int id = (j * cols + i) * 2 + k;
        std::vector<cv::Point2f> tri;
        if(k == 0)
          tri = {vertex(i, j), vertex(i + 1, j), vertex(i, j + 1)};
        else
          tri = {vertex(i + 1, j), vertex(i + 1, j + 1), vertex(i, j + 1)};
        const cv::Point2f dir = (tri[0] + tri[1] + tri[2]) * (1.0f / 3) - impact;
        const float dist      = std::sqrt(dir.x * dir.x + dir.y * dir.y);
        // 中心に近い破片ほど早く飛ぶ
        const float lt = clamp01(u * 1.5f - 0.5f * dist / diag);
        const float v  = force * (0.4f + fx::hash01(id, 2, seed)) * diag * 0.4f;
        cv::Point2f off(dir.x / (dist + 1) * v * lt, dir.y / (dist + 1) * v * lt);
        off.y += gravity * c.h() * lt * lt;
        draw_piece(st.dst, st.tex, tri, st.origin, off, (fx::hash01(id, 3, seed) - 0.5f) * 12 * lt, 1 - smooth((lt - 0.6f) / 0.4f));
      }
  st.finish(c);
}

void brick_collapse(Ctx& c) {
  Stage st(c);
  const int cols = std::clamp((int)c.num("cols", 12), 1, std::min(c.w(), 100));
  const float bw = (float)c.w() / cols, bh = std::max(bw * c.num("aspect", 50) / 100, 4.0f);
  const int rows      = std::max((int)std::ceil(c.h() / bh), 1);
  const float gravity = c.num("gravity", 100) / 100, u = 1 - c.t;
  for(int j = 0; j < rows; j++) { // 上の段ほど後に描くと、下の段の前を落ちる
    const float shift = (j & 1) ? bw / 2 : 0;
    for(int i = 0; i <= cols; i++) {
      const float x0 = std::max(i * bw - shift, 0.0f), x1 = std::min((i + 1) * bw - shift, (float)c.w());
      const float y0 = j * bh, y1 = std::min((j + 1) * bh, (float)c.h());
      if(x1 - x0 < 1 || y1 - y0 < 1) continue;
      // 下の段から順に崩れる
      const float delay = (1 - (j + 0.5f) / rows) * 0.45f + fx::hash01(i, j, 3) * 0.15f;
      const float lt    = clamp01((u - delay) / 0.4f);
      const cv::Point2f off((fx::hash01(i, j, 4) - 0.5f) * bw * lt, gravity * lt * lt * (c.h() * 1.2f - y0 * 0.5f));
      draw_piece(st.dst, st.tex, {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}, st.origin, off, (fx::hash01(i, j, 5) - 0.5f) * 3 * lt, 1 - smooth((lt - 0.7f) / 0.3f));
    }
  }
  st.finish(c);
}

void disintegrate(Ctx& c) {
  Stage st(c);
  const int g   = std::max((int)c.num("grain", 4), std::max(1, std::max(c.w(), c.h()) / 960));
  const float u = 1 - c.t, drift = c.num("drift", 150);
  const Axis a(c.num("direction", -20), c.w(), c.h());
  const int ox = (int)st.origin.x, oy = (int)st.origin.y;
  for(int y = 0; y < c.h(); y += g)
    for(int x = 0; x < c.w(); x += g) {
      const float r = fx::hash01(x, y, 1);
      // 風上(進行方向の反対側)の端から崩れる
      const float lt = clamp01((u * 1.6f - a.at(x, y) * 0.7f - r * 0.3f) / 0.6f);
      if(lt >= 1) continue;
      const float wob = (noise(x / 60.0f + lt * 3, y / 60.0f, 8) - 0.5f) * drift * lt;
      const float d   = drift * lt * lt * (0.5f + fx::hash01(x, y, 2));
      const int tx = x + ox + (int)(a.dx * d - a.dy * wob), ty = y + oy + (int)(a.dy * d + a.dx * wob);
      const int size = std::max((int)std::ceil(g * (1 - lt * 0.7f)), 1);
      const float k  = 1 - lt * lt;
      for(int j = 0; j < size && y + j < c.h(); j++) {
        if(ty + j < 0 || ty + j >= st.dst.rows) continue;
        const Vec4b* s = st.tex.ptr<Vec4b>(y + j);
        Vec4b* out     = st.dst.ptr<Vec4b>(ty + j);
        for(int i = 0; i < size && x + i < c.w(); i++)
          if(tx + i >= 0 && tx + i < st.dst.cols && s[x + i][3]) over_pm(out[tx + i], s[x + i], k);
      }
    }
  st.finish(c);
}

} // namespace

void register_pieces() {
  const auto margin = fx::num("margin", "枠外の余白(%)", 25, 0, 100);
  add<shatter, false>("砕け散り", "破片になって飛び散る/集まる", fx::num("piece_size", "破片の大きさ(px)", 90, 8, 1000), fx::num("force", "飛ぶ力(%)", 100, 0, 500), fx::num("gravity", "重力(%)", 100, -300, 300), fx::num("cx", "衝撃の中心X(%)", 50, -50, 150),
                      fx::num("cy", "衝撃の中心Y(%)", 50, -50, 150), fx::num("seed", "乱数の種", 0, 0, 9999), margin);
  add<brick_collapse>("レンガ崩れ", "ブロックが崩れ落ちる/積み上がる", fx::num("cols", "横の個数", 12, 1, 100, 0.2f), fx::num("aspect", "縦横比(%)", 50, 10, 300), fx::num("gravity", "落下の強さ(%)", 100, 0, 500), margin);
  add<disintegrate>("塵になって消える", "端から粒子になって散る(アウト向き)", fx::num("grain", "粒の大きさ(px)", 4, 1, 100), fx::num("drift", "飛ぶ距離(px)", 150, 0, 2000), fx::num("direction", "風の角度", -20, -360, 360), margin);
}

} // namespace tr
