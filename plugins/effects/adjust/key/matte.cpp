// マット(アルファ)の調整
#include "key_util.hpp"

namespace key {
namespace {

// アルファを外へ広げる時に使う色: 透明な画素を近くの不透明な画素の色で埋める
void spread_color(Mat& m, int r) {
  if(r <= 0) return;
  Mat a = alpha_of(m), grown;
  morph_fast(m, grown, true, r);
  grown.copyTo(m, a < 8);
  cv::insertChannel(a, m, 3);
}

void morph_alpha(Mat& a, int px) { // 正で太らせる、負で痩せさせる
  if(px == 0) return;
  morph_fast(a, a, px > 0, std::min(std::abs(px), 200));
}

bool proc_choker(void*, FilterInData* f, const Prop& p) {
  const float choke = std::clamp(fx::get(p, "choke", 6), -100.0f, 100.0f);
  const float soft  = std::clamp(fx::get(p, "softness", 4), 0.0f, 100.0f);
  const int it      = std::clamp((int)fx::get(p, "iterations", 2), 1, 10);
  const int pad     = choke < 0 ? (int)std::ceil(-choke + soft) : 0;
  Mat m             = padded(f, pad);
  if(choke < 0) spread_color(m, pad);
  Mat a = alpha_of(m);
  for(int i = 0; i < it; i++) {
    morph_alpha(a, -(int)std::lround(choke * (i + 1) / it) + (int)std::lround(choke * i / it));
    if(soft > 0) { // ぼかしてから締め直すと輪郭の凹凸が丸くなる
      cv::GaussianBlur(a, a, {0, 0}, soft / 2);
      a.convertTo(a, CV_8U, 2.0, -127.5);
    }
  }
  blur_mask(a, std::min(soft, 2.0f));
  cv::insertChannel(a, m, 3);
  store(f, m);
  return true;
}

bool proc_refine(void*, FilterInData* f, const Prop& p) {
  const float black = fx::get(p, "black", 40), white = fx::get(p, "white", 220);
  const float blur = std::clamp(fx::get(p, "blur", 4), 0.0f, 200.0f);
  const int shift  = std::clamp((int)fx::get(p, "shift", -3), -100, 100);
  const int pad    = shift > 0 || blur > 0 ? std::max(shift, 0) + (int)blur : 0;
  Mat m            = padded(f, pad);
  spread_color(m, pad);
  Mat a = alpha_of(m);
  morph_alpha(a, shift);
  blur_mask(a, blur);
  Mat lut(1, 256, CV_8U);
  for(int i = 0; i < 256; i++) lut.at<uint8_t>(i) = u8((i - black) * 255.0f / std::max(1.0f, white - black));
  cv::LUT(a, lut, a);
  cv::insertChannel(a, m, 3);
  store(f, m);
  return true;
}

bool proc_alpha_levels(void*, FilterInData* f, const Prop& p) {
  const float ib = fx::get(p, "in_black", 0), iw = fx::get(p, "in_white", 255), gamma = std::max(0.05f, fx::get(p, "gamma", 0.4f));
  const float ob = fx::get(p, "out_black", 0), ow = fx::get(p, "out_white", 255);
  uint8_t lut[256];
  for(int i = 0; i < 256; i++) lut[i] = u8(ob + (ow - ob) * std::pow(clamp01((i - ib) / std::max(1.0f, iw - ib)), 1 / gamma));
  Mat m = fx::view(f->img);
  each(m, [&](cv::Vec4b& c, int, int) { c[3] = lut[c[3]]; });
  return true;
}

bool proc_threshold(void*, FilterInData* f, const Prop& p) {
  const float th = fx::get(p, "threshold", 128), soft = std::max(0.0f, fx::get(p, "softness", 0));
  Mat m = fx::view(f->img);
  each(m, [&](cv::Vec4b& c, int, int) { c[3] = u8(255 * (soft > 0 ? clamp01((c[3] - th) / soft + 0.5f) : (float)(c[3] >= th))); });
  return true;
}

bool proc_alpha_apply(void*, FilterInData* f, const Prop& p) {
  const float alpha = clamp01(fx::get(p, "alpha", 50) / 100.0f);
  const int mode    = fx::get_choice(p, "mode", 0); // 乗算|全体を上書き|形の内側を上書き|色へ焼き込む
  Mat m             = fx::view(f->img);
  each(m, [&](cv::Vec4b& c, int, int) {
    if(mode == 1)
      c[3] = u8(alpha * 255);
    else if(mode == 2) {
      if(c[3] > 0) c[3] = u8(alpha * 255);
    } else if(mode == 3) { // 不透明度を明るさ(黒背景への合成)に変える
      const float a = c[3] / 255.0f * alpha;
      for(int i = 0; i < 3; i++) c[i] = u8(c[i] * a);
      c[3] = 255;
    } else
      c[3] = u8(c[3] * alpha);
  });
  return true;
}

bool proc_roughen(void*, FilterInData* f, const Prop& p) {
  const float border  = std::clamp(fx::get(p, "border", 10), 0.0f, 300.0f);
  const float scale   = std::max(1.0f, fx::get(p, "scale", 18));
  const float sharp   = std::max(0.1f, fx::get(p, "sharpness", 3));
  const float evo     = fx::get(p, "evolution", 0) + fx::time_sec(f) * fx::get(p, "speed", 0);
  const mu::Vec4b col = fx::get_color(p, "color", mu::Vec4b(255, 120, 40, 0));
  if(border <= 0) return true;
  Mat m          = fx::view(f->img);
  const Mat d    = distance(alpha_of(m), true);
  const int e0   = (int)std::floor(evo);
  const float et = smooth01(evo - e0);
  each(m, [&](cv::Vec4b& c, int x, int y) {
    const float dist = d.ptr<float>(y)[x];
    if(c[3] == 0 || dist > border * 1.5f) return;
    auto fbm          = [&](int s) { return vnoise(x / scale, y / scale, s) * 0.65f + vnoise(x / scale * 3, y / scale * 3, s + 100) * 0.35f; };
    const float n     = fbm(e0) * (1 - et) + fbm(e0 + 1) * et;
    const float eaten = clamp01((n - 0.25f) * 2) * border; // 縁から削れる深さ
    const float cover = clamp01((dist - eaten) * sharp / 4.0f + 0.5f);
    const float edge  = col[3] / 255.0f * clamp01(1 - (dist - eaten) / std::max(2.0f, border * 0.5f));
    for(int i = 0; i < 3; i++) c[i] = u8(c[i] + (col[i] - c[i]) * edge);
    c[3] = u8(c[3] * cover);
  });
  return true;
}

bool proc_fill_holes(void*, FilterInData* f, const Prop& p) {
  const mu::Vec4b col = fx::get_color(p, "color", mu::Vec4b(255, 80, 160, 255));
  const int th        = std::clamp((int)fx::get(p, "alpha_threshold", 128), 1, 255);
  const int mode      = fx::get_choice(p, "mode", 0); // 指定色|周囲の色
  Mat m               = fx::view(f->img);
  Mat clear           = alpha_of(m) < th, labels;
  const int n         = cv::connectedComponents(clear, labels, 4, CV_32S);
  std::vector<uint8_t> hole(n, 1);
  hole[0]   = 0;
  auto mark = [&](int x, int y) { hole[labels.at<int>(y, x)] = 0; };
  for(int x = 0; x < m.cols; x++) mark(x, 0), mark(x, m.rows - 1);
  for(int y = 0; y < m.rows; y++) mark(0, y), mark(m.cols - 1, y);
  Mat fill(m.size(), CV_8U);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++)
    for(int x = 0; x < m.cols; x++) fill.ptr<uint8_t>(y)[x] = hole[labels.ptr<int>(y)[x]] ? 255 : 0;
  if(cv::countNonZero(fill) == 0) return true;
  Mat paint;
  if(mode == 1) {
    Mat rgb, out;
    cv::cvtColor(m, rgb, cv::COLOR_RGBA2RGB);
    cv::inpaint(rgb, fill, out, 3, cv::INPAINT_TELEA);
    paint = out;
  }
  cv::dilate(fill, fill, Mat()); // 縁の半透明も埋める
  each(m, [&](cv::Vec4b& c, int x, int y) {
    if(!fill.ptr<uint8_t>(y)[x]) return;
    mu::Vec4b u = col;
    if(mode == 1) {
      const auto& v = paint.ptr<cv::Vec3b>(y)[x];
      u             = mu::Vec4b(v[0], v[1], v[2], 255);
    }
    under(c, u, 1.0f);
  });
  return true;
}

bool proc_connected(void*, FilterInData* f, const Prop& p) {
  const int index      = std::max(0, (int)fx::get(p, "index", 0));
  const int mode       = fx::get_choice(p, "mode", 0);  // 番号だけ残す|番号を除く|小さい塊を除く
  const int order      = fx::get_choice(p, "order", 0); // 大きい順|左から|上から
  const int th         = std::clamp((int)fx::get(p, "threshold", 16), 1, 255);
  const float min_area = std::max(0.0f, fx::get(p, "min_area", 2000));
  Mat m                = fx::view(f->img);
  Mat bin              = alpha_of(m) >= th, labels, stats, centers;
  const int n          = cv::connectedComponentsWithStats(bin, labels, stats, centers, 8, CV_32S);
  std::vector<int> ids;
  for(int i = 1; i < n; i++) ids.push_back(i);
  const int key = order == 0 ? cv::CC_STAT_AREA : order == 1 ? cv::CC_STAT_LEFT : cv::CC_STAT_TOP;
  std::stable_sort(ids.begin(), ids.end(), [&](int a, int b) { return order == 0 ? stats.at<int>(a, key) > stats.at<int>(b, key) : stats.at<int>(a, key) < stats.at<int>(b, key); });
  std::vector<uint8_t> keep(n, mode == 0 ? 0 : 255);
  if(mode == 2) {
    for(int i = 1; i < n; i++) keep[i] = stats.at<int>(i, cv::CC_STAT_AREA) >= min_area ? 255 : 0;
  } else if(index < (int)ids.size())
    keep[ids[index]] = mode == 0 ? 255 : 0;
  keep[0] = mode == 0 ? 0 : 255;
  Mat mask(m.size(), CV_8U);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++)
    for(int x = 0; x < m.cols; x++) mask.ptr<uint8_t>(y)[x] = keep[labels.ptr<int>(y)[x]];
  if(mode == 0) { // 塊の縁の薄い画素も残す
    Mat grown;
    cv::dilate(mask, grown, Mat(), {-1, -1}, 2);
    grown.copyTo(mask, bin == 0);
  }
  mul_alpha(m, mask);
  return true;
}

bool proc_trim(void*, FilterInData* f, const Prop& p) {
  const int th        = std::clamp((int)fx::get(p, "threshold", 8), 0, 254);
  const int pad       = std::clamp((int)fx::get(p, "padding", 8), 0, 1000);
  const bool keep_pos = fx::get_check(p, "keep_position", false);
  const Mat m         = fx::view(f->img);
  cv::Rect box        = cv::boundingRect(Mat(alpha_of(m) > th));
  if(box.empty()) return true;
  if(keep_pos) { // 左右・上下を同じだけ切るので、中心の位置が変わらない
    const int cx = std::max(0, std::min(box.x, m.cols - box.br().x)), cy = std::max(0, std::min(box.y, m.rows - box.br().y));
    box = cv::Rect(cx, cy, m.cols - 2 * cx, m.rows - 2 * cy);
  }
  Mat out;
  cv::copyMakeBorder(m(box).clone(), out, pad, pad, pad, pad, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0, 0));
  store(f, out);
  return true;
}

} // namespace

void register_matte(mu::ABIContext* abi) {
  fx::add(abi, 0x22100, "マットチョーカー", "マットの縁を締める/広げて滑らかにする", {fx::num("choke", "締め(負で拡張)", 6, -100, 100, 0.2f), fx::num("softness", "滑らかさ", 4, 0, 100, 0.2f), fx::num("iterations", "反復", 2, 1, 10, 0.1f)}, &proc_choker);
  fx::add(abi, 0x22101, "マット調整", "アルファのレベル・ぼかし・拡縮をまとめて調整する", {fx::num("black", "黒点", 40, 0, 255), fx::num("white", "白点", 220, 0, 255), fx::num("blur", "ぼかし", 4, 0, 200, 0.2f), fx::num("shift", "拡張(負で縮小)", -3, -100, 100, 0.2f)}, &proc_refine);
  fx::add(abi, 0x22102, "透明度レベル", "アルファの黒点・白点・ガンマを調整する",
          {fx::num("in_black", "入力 黒点", 0, 0, 255), fx::num("in_white", "入力 白点", 255, 0, 255), fx::num("gamma", "ガンマ", 0.4f, 0.05f, 10, 0.02f), fx::num("out_black", "出力 黒", 0, 0, 255), fx::num("out_white", "出力 白", 255, 0, 255)}, &proc_alpha_levels);
  fx::add(abi, 0x22103, "透明度二値化", "半透明を二値化する", {fx::num("threshold", "しきい値", 128, 0, 255), fx::num("softness", "なめらかさ", 0, 0, 255)}, &proc_threshold);
  fx::add(abi, 0x22104, "透明度適用/強制", "不透明度を掛ける・上書きする・色へ焼き込む", {fx::num("alpha", "不透明度", 50, 0, 100), fx::choice("mode", "方法", 0, "乗算|全体を上書き|形の内側を上書き|色へ焼き込む")}, &proc_alpha_apply);
  fx::add(
    abi, 0x22105, "ラフエッジ", "縁をノイズでぎざぎざ・かすれにする",
    {fx::num("border", "深さ", 10, 0, 300), fx::num("scale", "模様の大きさ", 18, 1, 500), fx::num("sharpness", "鋭さ", 3, 0.1f, 20, 0.1f), fx::num("evolution", "展開", 0, -10000, 10000, 0.05f), fx::num("speed", "変化の速さ", 0, -60, 60, 0.1f), fx::color("color", "縁の色(αが強さ)", 255, 120, 40, 0)},
    &proc_roughen);
  fx::add(abi, 0x22106, "穴埋め", "形の内部の透明な穴を埋める", {fx::color("color", "埋める色", 255, 80, 160), fx::num("alpha_threshold", "透明とみなす値", 128, 1, 255), fx::choice("mode", "埋め方", 0, "指定色|周囲の色")}, &proc_fill_holes);
  fx::add(abi, 0x22107, "連結成分切り抜き", "つながった塊ごとに選んで抜く",
          {fx::num("index", "番号(0始まり)", 0, 0, 10000, 0.1f), fx::choice("mode", "動作", 0, "番号だけ残す|番号を除く|小さい塊を除く"), fx::choice("order", "番号の順", 0, "大きい順|左から|上から"), fx::num("threshold", "不透明とみなす値", 16, 1, 255),
           fx::num("min_area", "小さい塊の面積", 2000, 0, 1000000, 10)},
          &proc_connected);
  fx::add(abi, 0x22108, "余白除去", "透明な余白を切り詰める", {fx::num("threshold", "透明とみなす値", 8, 0, 254), fx::num("padding", "残す余白", 8, 0, 1000), fx::check("keep_position", "位置を保つ(左右対称に切る)", false)}, &proc_trim);
}

} // namespace key
