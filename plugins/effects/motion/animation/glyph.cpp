#include "glyph.hpp"
#include <codecvt>
#include <locale>
#include <map>
#include <mutex>

#include <ft2build.h>
#include FT_FREETYPE_H
#include FT_OUTLINE_H
#include FT_SYNTHESIS_H

namespace anim {
namespace {

std::mutex mtx; // FT_Faceは共有状態

FT_Face face_of(const mu::TextEntt& t) {
  static FT_Library lib = [] {
    FT_Library l = nullptr;
    FT_Init_FreeType(&l);
    return l;
  }();
  static std::map<std::string, FT_Face> faces;
  auto it = faces.find(t.font);
  if(it == faces.end()) {
    FT_Face face = nullptr;
    if(!lib || FT_New_Face(lib, t.font.c_str(), 0, &face)) face = nullptr;
    it = faces.emplace(t.font, face).first;
  }
  if(it->second) FT_Set_Pixel_Sizes(it->second, 0, std::max(1, (int)t.font_size_));
  return it->second;
}

char32_t codepoint(const std::string& s) {
  try {
    const auto u = std::wstring_convert<std::codecvt_utf8<char32_t>, char32_t>().from_bytes(s);
    return u.empty() ? U' ' : u[0];
  } catch(const std::range_error&) {
    return U' ';
  }
}

bool load(FT_Face face, char32_t ch, const mu::TextEntt& t) {
  if(FT_Load_Char(face, ch, FT_LOAD_NO_HINTING | FT_LOAD_NO_BITMAP)) return false;
  FT_GlyphSlot slot = face->glyph;
  if(slot->format == FT_GLYPH_FORMAT_OUTLINE) {
    if(t.bold_) FT_Outline_Embolden(&slot->outline, std::max(1, (int)t.font_size_ / 24) * 64);
    if(t.italic_) FT_GlyphSlot_Oblique(slot);
  }
  return FT_Render_Glyph(slot, FT_RENDER_MODE_NORMAL) == 0;
}

int advance(FT_Face face, char32_t ch, const mu::TextEntt& t) {
  if(t.monospace_) return (ch < 0x80 ? t.font_size_ / 2 : (int)t.font_size_) * 64;
  return (int)face->glyph->advance.x + (t.bold_ ? std::max(1, (int)t.font_size_ / 24) * 64 : 0);
}

LineMetrics metrics_of(FT_Face face) { return {std::max(1, (int)(face->size->metrics.height >> 6)), (int)(face->size->metrics.ascender >> 6)}; }

} // namespace

LineMetrics line_metrics(const mu::TextEntt& t) {
  std::lock_guard<std::mutex> lock(mtx);
  FT_Face face = face_of(t);
  return face ? metrics_of(face) : LineMetrics{};
}

std::vector<int> prefix_widths(const mu::TextEntt& t, const std::vector<std::string>& chars) {
  std::lock_guard<std::mutex> lock(mtx);
  FT_Face face = face_of(t);
  if(!face) return {};
  std::vector<int> out{0};
  int w64       = 0;
  char32_t prev = 0;
  for(const auto& c : chars) {
    const char32_t ch = codepoint(c);
    if(load(face, ch, t)) {
      if(prev && !t.monospace_ && FT_HAS_KERNING(face)) {
        FT_Vector k{0, 0};
        FT_Get_Kerning(face, FT_Get_Char_Index(face, prev), FT_Get_Char_Index(face, ch), FT_KERNING_UNFITTED, &k);
        w64 += (int)k.x;
      }
      w64 += advance(face, ch, t) + t.spacing_x_ * 64;
      prev = ch;
    }
    out.push_back(std::max(0, ((w64 + 63) >> 6) - (int)t.spacing_x_));
  }
  return out;
}

cv::Mat render_glyph(const mu::TextEntt& t, const std::string& s) {
  std::lock_guard<std::mutex> lock(mtx);
  FT_Face face      = face_of(t);
  const char32_t ch = codepoint(s);
  if(!face || !load(face, ch, t)) return {};
  const LineMetrics m = metrics_of(face);
  const auto& bm      = face->glyph->bitmap;
  const int w         = std::max(1, advance(face, ch, t) >> 6);
  cv::Mat out(m.height, w, CV_8UC4, cv::Scalar(0, 0, 0, 0));
  const int x0 = (w - (int)bm.width) / 2, y0 = m.ascender - face->glyph->bitmap_top;
  for(int q = 0; q < (int)bm.rows; q++)
    for(int p = 0; p < (int)bm.width; p++) {
      const int x = x0 + p, y = y0 + q;
      if(x < 0 || y < 0 || x >= out.cols || y >= out.rows) continue;
      const int a = bm.buffer[q * bm.pitch + p];
      auto& px    = out.at<cv::Vec4b>(y, x);
      for(int i = 0; i < 3; i++) px[i] = (uint8_t)(t.color_[i] * a / 255);
      px[3] = (uint8_t)a;
    }
  return out;
}

} // namespace anim
