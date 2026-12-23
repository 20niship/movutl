// 印刷・減色・ドット表現: CMYK網点、万線、ディザ、パレット、ドット絵、アスキーアート
#include <array>

#include "common.hpp"

namespace st {
namespace {

bool cmyk_halftone(void*, FilterInData* f, const Prop& p) {
  const float cell = num(p, "cell", 10, 3, 100);
  const float base = num(p, "angle", 0, -360, 360);
  const float mis  = num(p, "misregister", 3, -100, 100);
  Mat img          = input(f);
  const Mat src    = blur(img, cell * 0.3);
  // 版ごとの角度とインク色(RGBから吸収する成分)
  const float angles[4]     = {15, 75, 0, 45};
  const cv::Vec3f absorb[4] = {{1, 0.08f, 0.02f}, {0.03f, 1, 0.3f}, {0, 0.05f, 1}, {0.92f, 0.92f, 0.92f}};
  cv::Point2f d[4], shift[4];
  for(int i = 0; i < 4; i++) {
    d[i]     = dir(angles[i] + base);
    shift[i] = i < 3 ? dir(i * 120.0f) * mis : cv::Point2f(0, 0);
  }
  each(img, [&](Px& c, int x, int y) {
    cv::Vec3f o(250, 248, 242);
    float alpha = 0;
    for(int i = 0; i < 4; i++) {
      const float px = x - shift[i].x, py = y - shift[i].y;
      const float u = (px * d[i].x + py * d[i].y) / cell, v = (-px * d[i].y + py * d[i].x) / cell;
      const float cu = std::floor(u) + 0.5f, cv_ = std::floor(v) + 0.5f;
      const Px s      = at(src, (int)((cu * d[i].x - cv_ * d[i].y) * cell + shift[i].x), (int)((cu * d[i].y + cv_ * d[i].x) * cell + shift[i].y));
      const float a   = s[3] / 255.0f;
      const float k   = 1 - std::max(s[0], std::max(s[1], s[2])) / 255.0f;
      const float cov = a * (i == 3 ? k : (k >= 1 ? 0 : (1 - s[i] / 255.0f - k) / (1 - k)));
      const float r   = std::sqrt(std::max(0.0f, cov)) * 0.72f;
      const float dot = clamp01((r - std::hypot(u - cu, v - cv_)) * cell + 0.5f);
      for(int ch = 0; ch < 3; ch++) o[ch] *= 1 - dot * absorb[i][ch];
      alpha = std::max(alpha, a);
    }
    c = Px(u8(o[0]), u8(o[1]), u8(o[2]), c[3] > 0 ? c[3] : u8(alpha * 255));
  });
  return true;
}

bool line_screen(void*, FilterInData* f, const Prop& p) {
  const int shape   = fx::get_choice(p, "shape", 0);
  const float pitch = num(p, "pitch", 9, 2, 200);
  const auto d      = dir(num(p, "angle", 30, -360, 360));
  const float sharp = num(p, "sharpness", 100, 5, 100) / 100;
  const auto ink = col(p, "ink", 20, 30, 70), paper = col(p, "paper", 245, 240, 228);
  Mat img = input(f);
  Mat g   = blur(gray_on_white(img), pitch * 0.25);
  each(img, [&](Px& c, int x, int y) {
    float v;
    if(shape == 1)
      v = std::hypot(x - img.cols / 2.0f, y - img.rows / 2.0f);
    else if(shape == 2)
      v = -x * d.y + y * d.x + std::sin((x * d.x + y * d.y) / pitch * 0.9f) * pitch * 0.45f;
    else
      v = -x * d.y + y * d.x;
    const float ph    = std::abs(v / pitch - std::floor(v / pitch) - 0.5f);
    const float dark  = 1 - g.at<uint8_t>(y, x) / 255.0f;
    const float cover = clamp01((dark / 2 - ph) * pitch * sharp + 0.5f);
    const cv::Vec3f o = paper + (ink - paper) * cover;
    c                 = Px(u8(o[0]), u8(o[1]), u8(o[2]), c[3]);
  });
  return true;
}

bool dither(void*, FilterInData* f, const Prop& p) {
  const int pattern = fx::get_choice(p, "pattern", 1);
  const int levels  = inum(p, "levels", 3, 2, 64);
  const int scale   = inum(p, "scale", 3, 1, 64);
  const bool mono   = fx::get_check(p, "mono", false);
  Mat img           = input(f);
  Mat s             = shrink(img, scale);
  const float step  = 255.0f / (levels - 1);
  each(s, [&](Px& c, int x, int y) {
    float t;
    switch(pattern) {
      case 3: t = fx::hash01(x, y, 1); break;
      case 4: t = bayer(y, 0, 2); break; // 横線
      default: t = bayer(x, y, std::min(std::max(pattern, 0), 2) + 1); break;
    }
    if(mono) {
      const uint8_t l = u8(lumaf(c) * 255);
      c[0] = c[1] = c[2] = l;
    }
    for(int i = 0; i < 3; i++) c[i] = u8(std::floor(c[i] / step + t) * step);
  });
  output(f, grow(s, img.size(), cv::INTER_NEAREST));
  return true;
}

// 既定パレット。0番(自動)は画像から求める
std::vector<cv::Vec3f> palette_of(const Mat& img, int kind, int colors) {
  switch(kind) {
    case 1: return {{15, 56, 15}, {48, 98, 48}, {139, 172, 15}, {155, 188, 15}};
    case 2: return {{0, 0, 0}, {255, 255, 255}};
    case 3: return {{0, 0, 0}, {85, 255, 255}, {255, 85, 255}, {255, 255, 255}};
    case 4: return {{0, 0, 0}, {29, 43, 83}, {126, 37, 83}, {0, 135, 81}, {171, 82, 54}, {95, 87, 79}, {194, 195, 199}, {255, 241, 232}, {255, 0, 77}, {255, 163, 0}, {255, 236, 39}, {0, 228, 54}, {41, 173, 255}, {131, 118, 156}, {255, 119, 168}, {255, 204, 170}};
    case 5: return {{40, 10, 40}, {120, 25, 50}, {200, 60, 40}, {240, 130, 40}, {250, 200, 90}, {255, 245, 210}};
    default: return auto_palette(img, colors);
  }
}

void apply_palette(Mat& m, const std::vector<cv::Vec3f>& pal, float amount) {
  const PaletteMap map(pal);
  const float spread = amount * 255.0f / std::cbrt((float)pal.size());
  each(m, [&](Px& c, int x, int y) {
    const float t = (bayer(x, y, 2) - 0.5f) * spread;
    const auto& v = map(c[0] + t, c[1] + t, c[2] + t);
    c             = Px(v[0], v[1], v[2], c[3]);
  });
}

bool palette(void*, FilterInData* f, const Prop& p) {
  Mat img        = input(f);
  const auto pal = palette_of(img, fx::get_choice(p, "palette", 0), inum(p, "colors", 8, 2, 64));
  apply_palette(img, pal, num(p, "dither", 30, 0, 100) / 100);
  return true;
}

bool pixel_art(void*, FilterInData* f, const Prop& p) {
  const int block    = inum(p, "block", 10, 1, 200);
  const int colors   = inum(p, "colors", 12, 2, 64);
  const bool outline = fx::get_check(p, "outline", true);
  Mat img            = input(f);
  Mat s              = shrink(img, block);
  each(s, [](Px& c, int, int) { c[3] = c[3] > 100 ? 255 : 0; });
  apply_palette(s, palette_of(s, fx::get_choice(p, "palette", 0), colors), num(p, "dither", 0, 0, 100) / 100);
  if(outline) {
    const Mat base = s.clone();
    each(s, [&](Px& c, int x, int y) {
      const Px& o = base.ptr<Px>(y)[x];
      for(const auto& n : {cv::Point(1, 0), cv::Point(0, 1), cv::Point(-1, 0), cv::Point(0, -1)}) {
        const Px& q = at(base, x + n.x, y + n.y);
        // 不透明な画素の境目、または明るさの段差の暗い側を輪郭にする
        if((o[3] && !q[3]) || (o[3] && lumaf(q) - lumaf(o) > 0.22f)) {
          mix_rgb(c, {20, 16, 28}, 0.85f);
          break;
        }
      }
    });
  }
  output(f, grow(s, img.size(), cv::INTER_NEAREST));
  return true;
}

bool ascii_art(void*, FilterInData* f, const Prop& p) {
  static const char* sets[] = {" .:-=+*#%@", " .,:;irsXA253hMHGS#9B&@", " 1742350968", " 01", " |/-\\+xX#"};
  const std::string set     = sets[std::min(std::max(fx::get_choice(p, "charset", 0), 0), 4)];
  const int cell            = inum(p, "cell", 16, 4, 200);
  const int mode            = fx::get_choice(p, "color_mode", 1);
  const auto ink = col(p, "color", 80, 255, 120), bg = col(p, "bg", 8, 12, 10);
  Mat img      = input(f);
  const int cw = std::max(3, cell * 2 / 3), ch = cell;
  // 文字ごとの形を作り、塗り面積の小さい順に並べる
  std::vector<std::pair<int, Mat>> glyphs;
  for(const char g : set) {
    Mat m(ch * 2, cw * 2, CV_8U, cv::Scalar(0));
    const std::string t(1, g);
    const double fs = ch * 2 / 30.0;
    int base        = 0;
    const auto size = cv::getTextSize(t, cv::FONT_HERSHEY_SIMPLEX, fs, 2, &base);
    cv::putText(m, t, {(m.cols - size.width) / 2, (m.rows + size.height) / 2}, cv::FONT_HERSHEY_SIMPLEX, fs, cv::Scalar(255), std::max(2, cell / 4), cv::LINE_AA);
    cv::resize(m, m, {cw, ch}, 0, 0, cv::INTER_AREA);
    glyphs.push_back({(int)cv::sum(m)[0], m});
  }
  std::stable_sort(glyphs.begin(), glyphs.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
  Mat s;
  cv::resize(img, s, {(img.cols + cw - 1) / cw, (img.rows + ch - 1) / ch}, 0, 0, cv::INTER_AREA);
  each(img, [&](Px& c, int x, int y) {
    const Px& v       = s.ptr<Px>(y / ch)[x / cw];
    const float l     = lumaf(v) * v[3] / 255.0f;
    const float t     = mode == 2 ? 1 - lumaf(v) : l;
    const int idx     = std::min((int)(t * glyphs.size()), (int)glyphs.size() - 1);
    const float cover = std::min(1.0f, glyphs[idx].second.at<uint8_t>(y % ch, x % cw) / 190.0f);
    cv::Vec3f fg = ink, back = bg;
    if(mode == 1) {
      const float m = std::max(1.0f, (float)std::max(v[0], std::max(v[1], v[2])));
      fg            = cv::Vec3f(v[0] * 255.0f / m, v[1] * 255.0f / m, v[2] * 255.0f / m);
    } else if(mode == 2) {
      fg   = bg;
      back = cv::Vec3f(240, 236, 225);
    }
    const cv::Vec3f o = back + (fg - back) * cover;
    c                 = Px(u8(o[0]), u8(o[1]), u8(o[2]), c[3]);
  });
  return true;
}

} // namespace

void register_print(mu::ABIContext* abi) {
  uint64_t id = 0x25100;
  fx::add(abi, id++, "CMYK網点と版ずれ", "4版の角度付き網点と見当ずれ", {fx::num("cell", "網点の大きさ", 10, 3, 100, 0.2f), fx::num("angle", "角度", 0, -360, 360), fx::num("misregister", "版ずれ", 3, -100, 100, 0.2f)}, &cmyk_halftone);
  fx::add(abi, id++, "万線スクリーン", "線の太さで階調を表現",
          {fx::choice("shape", "線の形", 0, "直線|同心円|波線"), fx::num("pitch", "線の間隔", 9, 2, 200, 0.2f), fx::num("angle", "角度", 30, -360, 360), fx::num("sharpness", "くっきり度", 100, 5, 100), fx::color("ink", "線の色", 20, 30, 70), fx::color("paper", "地の色", 245, 240, 228)},
          &line_screen);
  fx::add(abi, id++, "ディザ減色", "組織的ディザで減色", {fx::choice("pattern", "パターン", 1, "Bayer 2x2|Bayer 4x4|Bayer 8x8|ランダム|横線"), fx::num("levels", "階調数", 3, 2, 64, 0.2f), fx::num("scale", "ドットの大きさ", 3, 1, 64, 0.1f), fx::check("mono", "白黒", false)}, &dither);
  fx::add(abi, id++, "パレット減色", "指定パレットや自動パレットに減色", {fx::choice("palette", "パレット", 0, "自動|携帯ゲーム機|白黒|CGA|16色|夕焼け"), fx::num("colors", "色数(自動のみ)", 8, 2, 64, 0.2f), fx::num("dither", "ディザ", 30, 0, 100)}, &palette);
  fx::add(abi, id++, "ドット絵化", "拡大ドットと少色数でレトロゲーム風",
          {fx::num("block", "ドットの大きさ", 10, 1, 200, 0.2f), fx::choice("palette", "パレット", 0, "自動|携帯ゲーム機|白黒|CGA|16色|夕焼け"), fx::num("colors", "色数(自動のみ)", 12, 2, 64, 0.2f), fx::num("dither", "ディザ", 0, 0, 100), fx::check("outline", "輪郭線", true)}, &pixel_art);
  fx::add(abi, id++, "アスキーアート化", "明度を文字の並びに置き換える",
          {fx::num("cell", "文字の大きさ", 16, 4, 200, 0.2f), fx::choice("charset", "文字セット", 0, "標準|英数字|数字|2進|線記号"), fx::choice("color_mode", "色", 1, "単色|元の色|紙に印字"), fx::color("color", "文字色(単色)", 80, 255, 120), fx::color("bg", "背景色", 8, 12, 10)}, &ascii_art);
}

} // namespace st
