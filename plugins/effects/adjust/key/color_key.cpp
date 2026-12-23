// 色や明るさから透明度を作るキー
#include "key_util.hpp"

namespace key {
namespace {

// 色差(0..100)。輝度差と色差を同程度に見る
float color_dist(const cv::Vec4b& c, const mu::Vec4b& k) {
  const float dy  = (0.299f * (c[0] - k[0]) + 0.587f * (c[1] - k[1]) + 0.114f * (c[2] - k[2]));
  const float dcb = (c[2] - k[2]) - dy, dcr = (c[0] - k[0]) - dy;
  return std::sqrt(dy * dy * 0.5f + dcb * dcb + dcr * dcr) / 255.0f * 100.0f;
}

bool proc_color_key(void*, FilterInData* f, const Prop& p) {
  const mu::Vec4b k = fx::get_color(p, "color", mu::Vec4b(40, 200, 120, 255));
  const float tol = fx::get(p, "tolerance", 20), feather = std::max(0.0f, fx::get(p, "feather", 10));
  Mat m = fx::view(f->img);
  each(m, [&](cv::Vec4b& c, int, int) { c[3] = u8(c[3] * ramp(color_dist(c, k), tol, feather)); });
  return true;
}

bool proc_color_range(void*, FilterInData* f, const Prop& p) {
  const int space  = fx::get_choice(p, "space", 1); // RGB|HSV|YCbCr
  const float soft = std::max(0.0f, fx::get(p, "softness", 10));
  const bool inv   = fx::get_check(p, "invert", false);
  float lo[3]      = {fx::get(p, "min1", 80), fx::get(p, "min2", 80), fx::get(p, "min3", 40)};
  float hi[3]      = {fx::get(p, "max1", 130), fx::get(p, "max2", 255), fx::get(p, "max3", 255)};
  Mat m            = fx::view(f->img), rgb, conv;
  cv::cvtColor(m, rgb, cv::COLOR_RGBA2RGB);
  if(space == 1)
    cv::cvtColor(rgb, conv, cv::COLOR_RGB2HSV_FULL);
  else if(space == 2)
    cv::cvtColor(rgb, conv, cv::COLOR_RGB2YCrCb);
  else
    conv = rgb;
  each(m, [&](cv::Vec4b& c, int x, int y) {
    const auto& v = conv.ptr<cv::Vec3b>(y)[x];
    float outside = 0; // 範囲からはみ出た量
    for(int i = 0; i < 3; i++) {
      float d = std::max({lo[i] - v[i], v[i] - hi[i], 0.0f});
      if(space == 1 && i == 0 && lo[0] > hi[0]) d = v[0] >= lo[0] || v[0] <= hi[0] ? 0.0f : std::min(lo[0] - v[0], v[0] - hi[0]); // 色相は0をまたげる
      outside = std::max(outside, d);
    }
    float keep = ramp(outside, 0, soft);
    c[3]       = u8(c[3] * (inv ? 1 - keep : keep));
  });
  return true;
}

bool proc_linear_key(void*, FilterInData* f, const Prop& p) {
  const mu::Vec4b k = fx::get_color(p, "color", mu::Vec4b(40, 200, 120, 255));
  const int match   = fx::get_choice(p, "match", 0); // RGB|色相|彩度
  const float tol = fx::get(p, "tolerance", 10), soft = std::max(0.01f, fx::get(p, "softness", 40));
  auto hue_sat = [](float r, float g, float b, float& h, float& s) {
    const float mx = std::max({r, g, b}), mn = std::min({r, g, b}), d = mx - mn;
    s = mx > 0 ? d / mx : 0;
    h = 0;
    if(d > 0) h = (mx == r ? (g - b) / d : mx == g ? (b - r) / d + 2 : (r - g) / d + 4) * 60;
    if(h < 0) h += 360;
  };
  float kh, ks;
  hue_sat(k[0], k[1], k[2], kh, ks);
  Mat m = fx::view(f->img);
  each(m, [&](cv::Vec4b& c, int, int) {
    float d;
    if(match == 0)
      d = std::sqrt(((c[0] - k[0]) * (c[0] - k[0]) + (c[1] - k[1]) * (c[1] - k[1]) + (c[2] - k[2]) * (c[2] - k[2])) / 3.0f) / 255.0f * 100;
    else {
      float h, s;
      hue_sat(c[0], c[1], c[2], h, s);
      if(match == 1) {
        d = std::abs(h - kh);
        d = std::min(d, 360 - d) / 180.0f * 100;
        d += (1 - std::min(1.0f, s * 4)) * 100; // 無彩色は色相を持たないので残す
      } else
        d = std::abs(s - ks) * 100;
    }
    c[3] = u8(c[3] * clamp01((d - tol) / soft));
  });
  return true;
}

// 基準にする画像(保持フレーム方式)。オブジェクトごとに、指定フレームを描画した時の入力を覚える
Mat held_reference(FilterInData* f, int ref_frame) {
  static std::mutex mtx;
  static std::map<const void*, Mat> refs;
  std::lock_guard<std::mutex> lock(mtx);
  const int rel = f->frame - (f->entt ? std::max(f->entt->fstart_, 0) : 0);
  if(refs.size() > 8) refs.clear();
  if(rel == ref_frame) refs[f->entt] = fx::view(f->img).clone();
  auto it = refs.find(f->entt);
  return it != refs.end() && it->second.size() == fx::view(f->img).size() ? it->second : Mat();
}

bool proc_difference(void*, FilterInData* f, const Prop& p) {
  const int mode    = fx::get_choice(p, "reference", 1); // 基準色|四隅から推定|保持フレーム
  const mu::Vec4b k = fx::get_color(p, "color", mu::Vec4b(40, 90, 200, 255));
  const float th = fx::get(p, "threshold", 20), soft = std::max(0.0f, fx::get(p, "softness", 15));
  Mat m = fx::view(f->img);
  Mat ref;
  if(mode == 2) ref = held_reference(f, (int)fx::get(p, "ref_frame", 0));
  const auto tl = m.at<cv::Vec4b>(0, 0), tr = m.at<cv::Vec4b>(0, m.cols - 1), bl = m.at<cv::Vec4b>(m.rows - 1, 0), br = m.at<cv::Vec4b>(m.rows - 1, m.cols - 1);
  each(m, [&](cv::Vec4b& c, int x, int y) {
    mu::Vec4b base = k;
    if(mode == 1) {
      const float u = m.cols > 1 ? (float)x / (m.cols - 1) : 0, v = m.rows > 1 ? (float)y / (m.rows - 1) : 0;
      for(int i = 0; i < 3; i++) base[i] = u8((tl[i] * (1 - u) + tr[i] * u) * (1 - v) + (bl[i] * (1 - u) + br[i] * u) * v);
    } else if(!ref.empty()) {
      const auto& r = ref.ptr<cv::Vec4b>(y)[x];
      base          = mu::Vec4b(r[0], r[1], r[2], 255);
    }
    c[3] = u8(c[3] * ramp(color_dist(c, base), th, soft));
  });
  return true;
}

// 幕の色で一番強いチャンネル
int primary_channel(const mu::Vec4b& k) { return k[1] >= k[0] && k[1] >= k[2] ? 1 : (k[2] >= k[0] ? 2 : 0); }

void despill_pixel(cv::Vec4b& c, int pc, float amount, float balance) {
  const int a = c[(pc + 1) % 3], b = c[(pc + 2) % 3];
  const float limit = std::max(a, b) * balance + std::min(a, b) * (1 - balance);
  if(c[pc] > limit) c[pc] = u8(c[pc] - (c[pc] - limit) * amount);
}

bool proc_screen(void*, FilterInData* f, const Prop& p) {
  const mu::Vec4b k   = fx::get_color(p, "screen_color", mu::Vec4b(40, 200, 120, 255));
  const float gain    = std::max(0.0f, fx::get(p, "gain", 100) / 100.0f);
  const float balance = clamp01(fx::get(p, "balance", 95) / 100.0f);
  const float black   = fx::get(p, "clip_black", 5) / 100.0f;
  const float white   = fx::get(p, "clip_white", 90) / 100.0f;
  const float despill = clamp01(fx::get(p, "despill", 100) / 100.0f);
  const int pc        = primary_channel(k);
  auto strength       = [&](float r, float g, float b) {
    const float v[3] = {r, g, b};
    const float x = v[(pc + 1) % 3], y = v[(pc + 2) % 3];
    return v[pc] - (std::max(x, y) * balance + std::min(x, y) * (1 - balance));
  };
  const float full = std::max(1.0f, strength(k[0], k[1], k[2]));
  Mat m            = fx::view(f->img);
  each(m, [&](cv::Vec4b& c, int, int) {
    float a = 1 - gain * strength(c[0], c[1], c[2]) / full;
    a       = clamp01((a - black) / std::max(0.001f, white - black));
    despill_pixel(c, pc, despill, balance);
    c[3] = u8(c[3] * a);
  });
  return true;
}

bool proc_despill(void*, FilterInData* f, const Prop& p) {
  const mu::Vec4b k   = fx::get_color(p, "color", mu::Vec4b(40, 200, 120, 255));
  const float amount  = clamp01(fx::get(p, "amount", 100) / 100.0f);
  const float balance = clamp01(fx::get(p, "balance", 80) / 100.0f);
  const bool keep     = fx::get_check(p, "keep_luma", true);
  const int pc        = primary_channel(k);
  Mat m               = fx::view(f->img);
  each(m, [&](cv::Vec4b& c, int, int) {
    const float before = luma(c);
    despill_pixel(c, pc, amount, balance);
    if(keep) {
      const float d = before - luma(c);
      for(int i = 0; i < 3; i++) c[i] = u8(c[i] + d);
    }
  });
  return true;
}

bool proc_extract(void*, FilterInData* f, const Prop& p) {
  const int ch      = fx::get_choice(p, "channel", 0); // 輝度|赤|緑|青|透明度
  const float black = fx::get(p, "black", 100), white = fx::get(p, "white", 255);
  const float sb = std::max(0.0f, fx::get(p, "soft_black", 20)), sw = std::max(0.0f, fx::get(p, "soft_white", 0));
  const bool inv = fx::get_check(p, "invert", false);
  Mat m          = fx::view(f->img);
  each(m, [&](cv::Vec4b& c, int, int) {
    const float v    = ch == 0 ? luma(c) : c[std::clamp(ch - 1, 0, 3)];
    const float low  = sb > 0 ? clamp01((v - black) / sb + 1) : (v >= black);
    const float high = sw > 0 ? clamp01((white - v) / sw + 1) : (v <= white);
    float a          = low * high;
    c[3]             = u8(c[3] * (inv ? 1 - a : a));
  });
  return true;
}

bool proc_unmult(void*, FilterInData* f, const Prop& p) {
  const mu::Vec4b k    = fx::get_color(p, "bg_color", mu::Vec4b(0, 0, 0, 255));
  const float strength = clamp01(fx::get(p, "strength", 100) / 100.0f);
  Mat m                = fx::view(f->img);
  each(m, [&](cv::Vec4b& c, int, int) {
    // 背景色から元の色を作れる最小の不透明度
    float a = 0;
    for(int i = 0; i < 3; i++) {
      const float room = c[i] > k[i] ? 255.0f - k[i] : (float)k[i];
      if(room > 0) a = std::max(a, std::abs((float)c[i] - k[i]) / room);
    }
    if(a > 0)
      for(int i = 0; i < 3; i++) c[i] = u8(c[i] + ((k[i] + (c[i] - k[i]) / a) - c[i]) * strength);
    c[3] = u8(c[3] * (1 + (a - 1) * strength));
  });
  return true;
}

bool proc_remove_matting(void*, FilterInData* f, const Prop& p) {
  const mu::Vec4b k = fx::get_color(p, "color", mu::Vec4b(0, 0, 0, 255));
  const bool clip   = fx::get_check(p, "clip_hdr", true);
  Mat m             = fx::view(f->img);
  each(m, [&](cv::Vec4b& c, int, int) {
    if(c[3] == 0 || c[3] == 255) return;
    const float a = c[3] / 255.0f;
    float v[3], mx = 255;
    for(int i = 0; i < 3; i++) {
      v[i] = (c[i] - k[i] * (1 - a)) / a;
      mx   = std::max(mx, v[i]);
    }
    for(int i = 0; i < 3; i++) c[i] = u8(clip ? v[i] : v[i] * 255 / mx); // 範囲外は切り捨てるか、色相を保って縮める
  });
  return true;
}

bool proc_luma_mask(void*, FilterInData* f, const Prop& p) {
  const bool inv    = fx::get_check(p, "invert", false);
  const float gamma = std::max(0.05f, fx::get(p, "gamma", 1.0f));
  const bool white  = fx::get_check(p, "white", false);
  float lut[256];
  for(int i = 0; i < 256; i++) lut[i] = std::pow(i / 255.0f, 1 / gamma);
  Mat m = fx::view(f->img);
  each(m, [&](cv::Vec4b& c, int, int) {
    const float a = lut[u8(luma(c))];
    c[3]          = u8(c[3] * (inv ? 1 - a : a));
    if(white) c[0] = c[1] = c[2] = 255;
  });
  return true;
}

bool proc_bg_remove(void*, FilterInData* f, const Prop& p) {
  const float tol = fx::get(p, "tolerance", 30), feather = std::max(0.0f, fx::get(p, "feather", 2));
  Mat m = fx::view(f->img);
  // 背景色=画像の外周の画素の中央値
  std::vector<uint8_t> edge[3];
  auto push = [&](int x, int y) {
    for(int i = 0; i < 3; i++) edge[i].push_back(m.at<cv::Vec4b>(y, x)[i]);
  };
  for(int x = 0; x < m.cols; x++) push(x, 0), push(x, m.rows - 1);
  for(int y = 0; y < m.rows; y++) push(0, y), push(m.cols - 1, y);
  mu::Vec4b bg(0, 0, 0, 255);
  for(int i = 0; i < 3; i++) {
    std::nth_element(edge[i].begin(), edge[i].begin() + edge[i].size() / 2, edge[i].end());
    bg[i] = edge[i][edge[i].size() / 2];
  }
  Mat similar(m.size(), CV_8U);
  each(m, [&](cv::Vec4b& c, int x, int y) { similar.ptr<uint8_t>(y)[x] = c[3] < 8 || color_dist(c, bg) <= tol ? 255 : 0; });
  Mat labels;
  const int n = cv::connectedComponents(similar, labels, 4, CV_32S);
  std::vector<uint8_t> outer(n, 0);
  auto mark = [&](int x, int y) { outer[labels.at<int>(y, x)] = 1; };
  for(int x = 0; x < m.cols; x++) mark(x, 0), mark(x, m.rows - 1);
  for(int y = 0; y < m.rows; y++) mark(0, y), mark(m.cols - 1, y);
  outer[0] = 0; // ラベル0は「似ていない画素」
  Mat keep(m.size(), CV_8U);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++)
    for(int x = 0; x < m.cols; x++) keep.ptr<uint8_t>(y)[x] = outer[labels.ptr<int>(y)[x]] ? 0 : 255;
  blur_mask(keep, feather);
  mul_alpha(m, keep);
  return true;
}

} // namespace

void register_color_key(mu::ABIContext* abi) {
  fx::add(abi, 0x22000, "カラーキー", "指定色との色差と輝度差で透過する", {fx::color("color", "キー色", 40, 200, 120), fx::num("tolerance", "許容差", 20, 0, 100), fx::num("feather", "ぼかし幅", 10, 0, 100)}, &proc_color_key);
  fx::add(abi, 0x22001, "色範囲キー", "色空間上の範囲を抜く(値は0〜255)",
          {fx::choice("space", "色空間", 1, "RGB|HSV|YCrCb"), fx::num("min1", "第1成分 最小", 80, 0, 255), fx::num("max1", "第1成分 最大", 130, 0, 255), fx::num("min2", "第2成分 最小", 80, 0, 255), fx::num("max2", "第2成分 最大", 255, 0, 255), fx::num("min3", "第3成分 最小", 40, 0, 255),
           fx::num("max3", "第3成分 最大", 255, 0, 255), fx::num("softness", "なめらかさ", 10, 0, 255), fx::check("invert", "反転", false)},
          &proc_color_range);
  fx::add(abi, 0x22002, "リニアカラーキー", "色距離に比例した半透明キー", {fx::color("color", "キー色", 40, 200, 120), fx::choice("match", "比較", 0, "RGB|色相|彩度"), fx::num("tolerance", "許容差", 10, 0, 100), fx::num("softness", "なめらかさ", 40, 0, 100)}, &proc_linear_key);
  fx::add(abi, 0x22003, "差分キー", "基準色・推定した背景・保持したフレームとの差で抜く",
          {fx::choice("reference", "基準", 1, "基準色|四隅から推定|保持フレーム"), fx::color("color", "基準色", 40, 90, 200), fx::num("ref_frame", "保持するフレーム", 0, 0, 100000), fx::num("threshold", "しきい値", 20, 0, 100), fx::num("softness", "なめらかさ", 15, 0, 100)}, &proc_difference);
  fx::add(abi, 0x22004, "スクリーンキーヤー", "緑/青幕を色差で抜く",
          {fx::color("screen_color", "幕の色", 40, 200, 120), fx::num("gain", "ゲイン", 100, 0, 400), fx::num("balance", "バランス", 95, 0, 100), fx::num("clip_black", "黒クリップ", 5, 0, 100), fx::num("clip_white", "白クリップ", 90, 0, 100), fx::num("despill", "色かぶり除去", 100, 0, 100)},
          &proc_screen);
  fx::add(abi, 0x22005, "スピル除去", "幕の色かぶりを除く", {fx::color("color", "幕の色", 40, 200, 120), fx::num("amount", "適用量", 100, 0, 100), fx::num("balance", "バランス", 80, 0, 100), fx::check("keep_luma", "明るさを保つ", true)}, &proc_despill);
  fx::add(abi, 0x22006, "抽出(輝度範囲)", "指定チャンネルの範囲外を透明にする",
          {fx::choice("channel", "チャンネル", 0, "輝度|赤|緑|青|透明度"), fx::num("black", "黒点", 100, 0, 255), fx::num("white", "白点", 255, 0, 255), fx::num("soft_black", "黒の柔らかさ", 20, 0, 255), fx::num("soft_white", "白の柔らかさ", 0, 0, 255), fx::check("invert", "反転", false)},
          &proc_extract);
  fx::add(abi, 0x22007, "黒抜き(アンマルチ)", "黒背景などの発光素材を透過にする", {fx::color("bg_color", "背景色", 0, 0, 0), fx::num("strength", "適用量", 100, 0, 100)}, &proc_unmult);
  fx::add(abi, 0x22008, "色マット除去", "半透明の縁に残る背景色を除く", {fx::color("color", "マット色", 0, 0, 0), fx::check("clip_hdr", "範囲外を切り捨てる", true)}, &proc_remove_matting);
  fx::add(abi, 0x22009, "輝度をマスク化", "明るさを不透明度に変換する", {fx::check("invert", "反転", false), fx::num("gamma", "ガンマ", 1.0f, 0.05f, 10, 0.02f), fx::check("white", "色を白にする", false)}, &proc_luma_mask);
  fx::add(abi, 0x2200a, "単色背景の自動除去", "外周からつながる同じ色を透明にする", {fx::num("tolerance", "許容差", 30, 0, 100), fx::num("feather", "境界のぼかし", 2, 0, 50)}, &proc_bg_remove);
}

} // namespace key
