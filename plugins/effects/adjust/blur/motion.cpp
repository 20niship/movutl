// 動きのぼけ(回転/複合/ベクトル/モーション/オプティカルフロー)
#include "blur_util.hpp"

namespace blur {
namespace {

using cutil::Prop;
using mu::FilterInData;

// 変換m(t)(t∈[-0.5,0.5]の割合を引数に2x3行列を返す)で連続的にぼかす。
// 半分ずつの変換を重ねて平均することで、2^n回のサンプルをn回のwarpで得る
template <typename F> void smear(Mat& img, float travel_px, F&& matrix) {
  if(travel_px < 0.5f) return;
  const int n = std::clamp((int)std::ceil(std::log2(travel_px / 3.0f)), 1, 6);
  Mat a, b, work;
  img.convertTo(work, CV_8U); // 8bitのwarpはfloatより大幅に速い
  float span = 0.5f;
  for(int i = 0; i < n; i++, span *= 0.5f) {
    cv::warpAffine(work, a, matrix(-span / 2), work.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);
    cv::warpAffine(work, b, matrix(span / 2), work.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);
    cv::addWeighted(a, 0.5, b, 0.5, 0, work);
  }
  work.convertTo(img, CV_32F);
}

// 中心(cx,cy)まわりの回転deg・倍率scaleと平行移動
cv::Matx23f similarity(float cx, float cy, float deg, float scale, float tx, float ty) {
  const float r = deg * PI / 180.0f, c = std::cos(r) * scale, s = std::sin(r) * scale;
  return {c, -s, cx - c * cx + s * cy + tx, s, c, cy - s * cx - c * cy + ty};
}

bool proc_rot_blur(void*, FilterInData* f, const Prop& p) {
  const float angle = std::clamp(fx::get(p, "angle", 12), -360.0f, 360.0f);
  return process(f, 0, 0, [&](Mat& m) {
    const float cx = (m.cols - 1) / 2.0f + fx::get(p, "center_x", 0), cy = (m.rows - 1) / 2.0f + fx::get(p, "center_y", 0);
    const float travel = std::abs(angle) * PI / 180.0f * std::hypot((float)m.cols, (float)m.rows) / 2;
    smear(m, travel, [&](float t) { return similarity(cx, cy, angle * t, 1, 0, 0); });
  });
}

bool proc_combo(void*, FilterInData* f, const Prop& p) {
  const float zoom = std::clamp(fx::get(p, "zoom", 12) / 100.0f, -0.9f, 2.0f);
  const float spin = std::clamp(fx::get(p, "spin", 8), -360.0f, 360.0f);
  const float len  = std::clamp(fx::get(p, "dir_length", 30), 0.0f, 1000.0f);
  const float dir  = fx::get(p, "dir_angle", 0) * PI / 180.0f;
  return process(f, 0, 0, [&](Mat& m) {
    const float cx = (m.cols - 1) / 2.0f + fx::get(p, "center_x", 0), cy = (m.rows - 1) / 2.0f + fx::get(p, "center_y", 0);
    const float half   = std::hypot((float)m.cols, (float)m.rows) / 2;
    const float travel = (std::abs(zoom) + std::abs(spin) * PI / 180.0f) * half + len;
    smear(m, travel, [&](float t) { return similarity(cx, cy, spin * t, 1 + zoom * t, len * std::cos(dir) * t, len * std::sin(dir) * t); });
  });
}

// 画素ごとのベクトル場(CV_32FC2, 全長px)に沿って平均する
void line_blur(Mat& m, const Mat& field, int samples) {
  const Mat src = m.clone();
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* d       = m.ptr<cv::Vec4f>(y);
    const auto* v = field.ptr<cv::Vec2f>(y);
    for(int x = 0; x < m.cols; x++) {
      if(std::abs(v[x][0]) + std::abs(v[x][1]) < 0.5f) continue;
      cv::Vec4f acc(0, 0, 0, 0);
      for(int i = 0; i < samples; i++) {
        const float t = (float)i / (samples - 1) - 0.5f;
        acc += sample(src, x + v[x][0] * t, y + v[x][1] * t);
      }
      d[x] = acc * (1.0f / samples);
    }
  }
}

bool proc_vector(void*, FilterInData* f, const Prop& p) {
  const float amount = std::clamp(fx::get(p, "amount", 40), 0.0f, 500.0f);
  const float offset = fx::get(p, "angle_offset", 0) * PI / 180.0f;
  const float smooth = std::clamp(fx::get(p, "map_smooth", 8), 0.0f, 100.0f);
  return process(f, 0, 0, [&](Mat& m) {
    Mat gray, gx, gy;
    cv::cvtColor(m, gray, cv::COLOR_RGBA2GRAY);
    gray = gauss(gray, smooth, smooth);
    cv::Sobel(gray, gx, CV_32F, 1, 0);
    cv::Sobel(gray, gy, CV_32F, 0, 1);
    // 向きは2倍角で平均すると反対向きが打ち消し合わない
    Mat c2 = gx.mul(gx) - gy.mul(gy), s2 = 2 * gx.mul(gy);
    c2 = gauss(c2, smooth + 2, smooth + 2);
    s2 = gauss(s2, smooth + 2, smooth + 2);
    Mat field(m.size(), CV_32FC2);
#pragma omp parallel for schedule(static)
    for(int y = 0; y < m.rows; y++)
      for(int x = 0; x < m.cols; x++) {
        const float a = c2.ptr<float>(y)[x], b = s2.ptr<float>(y)[x];
        const float k              = std::min(1.0f, std::hypot(a, b) / 2000.0f);
        const float ang            = 0.5f * std::atan2(b, a) + offset;
        field.ptr<cv::Vec2f>(y)[x] = {std::cos(ang) * amount * k, std::sin(ang) * amount * k};
      }
    line_blur(m, field, std::clamp((int)(amount / 3), 5, 24));
  });
}

// オブジェクトのframe(小数可、開始からの相対)時点の「画像座標→画面座標」の変換
cv::Matx33d object_matrix(const mu::Entity* e, double rel, double ox, double oy) {
  const int i0        = (int)std::floor(rel);
  const double t      = rel - i0;
  const cutil::Prop a = e->anim_props_.get((uint32_t)std::max(i0, 0)), b = e->anim_props_.get((uint32_t)std::max(i0 + 1, 0));
  auto num = [&](const char* name, float def) { return cutil::get_or<float>(a, name, def) * (1 - t) + cutil::get_or<float>(b, name, def) * t; };
  auto vec = [&](const char* name, int c, float def) {
    const mu::Vec3 d(def, def, def);
    return cutil::get_or<mu::Vec3>(a, name, d)[c] * (1 - t) + cutil::get_or<mu::Vec3>(b, name, d)[c] * t;
  };
  const double s = num("scale_", e->scale_) / 100.0, r = num("rotation_", e->rotation_) * PI / 180.0;
  const double sx = s * (e->aspect_ > 0 ? 1 - e->aspect_ : 1), sy = s * (e->aspect_ < 0 ? 1 + e->aspect_ : 1);
  const double ax = vec("anchor_", 0, 0) + ox, ay = vec("anchor_", 1, 0) + oy;
  const double c = std::cos(r), n = std::sin(r);
  const double m00 = c * sx, m01 = -n * sy, m10 = n * sx, m11 = c * sy;
  return {m00, m01, vec("pos_", 0, 0) - (m00 * ax + m01 * ay), m10, m11, vec("pos_", 1, 0) - (m10 * ax + m11 * ay), 0, 0, 1};
}

bool proc_motion(void*, FilterInData* f, const Prop& p) {
  const mu::Entity* e = f->entt;
  if(!e || !e->has_transform() || e->anim_props_.size() == 0) return true;
  const float shutter = std::clamp(fx::get(p, "shutter_angle", 180), 0.0f, 720.0f) / 360.0f;
  const float phase   = std::clamp(fx::get(p, "phase", -90), -720.0f, 720.0f) / 360.0f;
  const int samples   = std::clamp((int)fx::get(p, "samples", 16), 2, 64);
  mu::Vec2 size, origin(0, 0);
  if(!e->source_size(size, origin)) origin = mu::Vec2(0, 0);
  const double rel      = f->frame - std::max(e->fstart_, 0);
  const cv::Matx33d now = object_matrix(e, rel, origin[0], origin[1]);
  if(std::abs(cv::determinant(now)) < 1e-6) return true;
  const cv::Matx33d inv = now.inv();

  const int w = f->img->width, h = f->img->height;
  std::vector<cv::Matx33d> rels; // 画像中心原点で、今の画像座標→各時刻の画像座標
  double ex = 0, ey = 0;
  bool moved = false;
  for(int i = 0; i < samples; i++) {
    const double t          = std::max(0.0, rel + phase + shutter * i / (samples - 1));
    const cv::Matx33d trans = inv * object_matrix(e, t, origin[0], origin[1]);
    rels.push_back(trans);
    for(int k = 0; k < 4; k++) {
      const cv::Vec3d c((k & 1 ? w : -w) / 2.0, (k & 2 ? h : -h) / 2.0, 1);
      const cv::Vec3d q = trans * c;
      ex                = std::max(ex, std::abs(q[0]) - w / 2.0);
      ey                = std::max(ey, std::abs(q[1]) - h / 2.0);
      moved             = moved || std::abs(q[0] - c[0]) > 0.3 || std::abs(q[1] - c[1]) > 0.3;
    }
  }
  if(!moved) return true;
  return process(f, (int)std::ceil(std::min(ex, 800.0)), (int)std::ceil(std::min(ey, 800.0)), [&](Mat& m) {
    const double cx = m.cols / 2.0, cy = m.rows / 2.0;
    const cv::Matx33d to(1, 0, cx, 0, 1, cy, 0, 0, 1), from(1, 0, -cx, 0, 1, -cy, 0, 0, 1);
    Mat acc = Mat::zeros(m.size(), CV_32FC4), tmp;
    for(const auto& r : rels) {
      const cv::Matx33d t = to * r * from;
      cv::warpAffine(m, tmp, cv::Matx23d(t(0, 0), t(0, 1), t(0, 2), t(1, 0), t(1, 1), t(1, 2)), m.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT);
      cv::add(acc, tmp, acc);
    }
    acc.convertTo(m, CV_32F, 1.0 / rels.size());
  });
}

bool proc_flow(void*, FilterInData* f, const Prop& p) {
  const float shutter = std::clamp(fx::get(p, "shutter_angle", 360), 0.0f, 1440.0f) / 360.0f;
  const int samples   = std::clamp((int)fx::get(p, "samples", 12), 2, 48);
  const Mat cur       = fx::view(f->img);
  const Mat prev      = previous_frame(f, 2, cur);
  if(prev.empty() || shutter <= 0 || cur.cols < 16 || cur.rows < 16) return true;
  const float k = std::min(1.0f, 320.0f / cur.cols);
  auto gray     = [&](const Mat& m) {
    Mat g;
    cv::cvtColor(m, g, cv::COLOR_RGBA2GRAY);
    cv::resize(g, g, {}, k, k, cv::INTER_AREA);
    return g;
  };
  Mat flow, field;
  // 今の画素が前フレームのどこにあったか
  cv::calcOpticalFlowFarneback(gray(cur), gray(prev), flow, 0.5, 4, 21, 3, 7, 1.5, 0);
  cv::resize(flow, field, cur.size(), 0, 0, cv::INTER_LINEAR);
  field *= shutter / k;
  return process(f, 0, 0, [&](Mat& m) { line_blur(m, field, samples); });
}

} // namespace

void register_motion(mu::ABIContext* abi) {
  fx::add(abi, 0x21300, "回転ブラー", "中心まわりの回転方向にぼかす", {fx::num("angle", "角度", 12, -360, 360, 0.5f), fx::num("center_x", "中心X", 0, -4000, 4000), fx::num("center_y", "中心Y", 0, -4000, 4000)}, &proc_rot_blur);
  fx::add(abi, 0x21301, "複合ブラー", "放射・回転・方向のブレを同時にかける",
          {fx::num("zoom", "放射(%)", 12, -90, 200, 0.5f), fx::num("spin", "回転(度)", 8, -360, 360, 0.5f), fx::num("dir_length", "方向の長さ", 30, 0, 1000), fx::num("dir_angle", "方向の角度", 0, -360, 360), fx::num("center_x", "中心X", 0, -4000, 4000), fx::num("center_y", "中心Y", 0, -4000, 4000)},
          &proc_combo);
  fx::add(abi, 0x21302, "ベクトルブラー", "輪郭の向きに沿って流すようにぼかす", {fx::num("amount", "長さ", 40, 0, 500), fx::num("angle_offset", "向きの補正(度)", 0, -360, 360), fx::num("map_smooth", "向きのなめらかさ", 8, 0, 100)}, &proc_vector);
  fx::add(abi, 0x21303, "モーションブラー(軌跡)", "オブジェクトの移動・回転・拡大の中間点の軌跡をぼかす", {fx::num("shutter_angle", "シャッター角", 180, 0, 720), fx::num("phase", "位相", -90, -720, 720), fx::num("samples", "サンプル数", 16, 2, 64, 0.2f)}, &proc_motion);
  fx::add(abi, 0x21304, "オプティカルフローブラー", "直前フレームからの画素の動きでブレを付ける", {fx::num("shutter_angle", "シャッター角", 360, 0, 1440), fx::num("samples", "サンプル数", 12, 2, 48, 0.2f)}, &proc_flow);
}

} // namespace blur
