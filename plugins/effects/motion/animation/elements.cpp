#include "elements.hpp"
#include <map>
#include <mutex>

namespace anim {
namespace {

constexpr size_t MAX_ELEMS = 400;

std::vector<std::string> utf8_chars(const std::string& s) {
  std::vector<std::string> out;
  for(size_t i = 0; i < s.size();) {
    const auto c   = (unsigned char)s[i];
    const size_t n = c < 0x80 ? 1 : (c >> 5) == 6 ? 2 : (c >> 4) == 14 ? 3 : 4;
    out.push_back(s.substr(i, n));
    i += n;
  }
  return out;
}

bool is_space(const std::string& c) { return c == " " || c == "\t" || c == "\xe3\x80\x80"; }

// テキストの字送りから文字ごとの区画を作る。失敗時は空
std::vector<Elem> text_layout(const mu::TextEntt& t, int w, int h) {
  static std::mutex mtx;
  static std::map<std::string, std::vector<Elem>> cache;
  const std::string key =
    t.text + '\x1f' + t.font + '\x1f' + std::to_string(t.font_size_) + ',' + std::to_string(t.spacing_x_) + ',' + std::to_string(t.spacing_y_) + ',' + std::to_string(t.align_) + ',' + std::to_string(t.bold_ * 4 + t.italic_ * 2 + t.monospace_) + ',' + std::to_string(w) + 'x' + std::to_string(h);
  std::lock_guard<std::mutex> lock(mtx);
  if(auto it = cache.find(key); it != cache.end()) return it->second;

  const int slack  = t.italic_ ? t.font_size_ / 4 : 0;
  const int line_h = line_metrics(t).height;
  if(line_h <= 0) return {};

  std::vector<std::vector<std::string>> lines(1);
  for(const auto& c : utf8_chars(t.text)) {
    if(c == "\n")
      lines.emplace_back();
    else if(c != "\r")
      lines.back().push_back(c);
  }
  size_t total = 0;
  for(const auto& l : lines) total += l.size();
  if(total > MAX_ELEMS) return {};

  std::vector<std::vector<int>> pre(lines.size()); // 各行の先頭j文字の幅
  int max_w = 1;
  for(size_t i = 0; i < lines.size(); i++) {
    pre[i] = prefix_widths(t, lines[i]);
    if(pre[i].empty()) return {};
    max_w = std::max(max_w, pre[i].back());
  }
  const int pad_x = (w - max_w - slack) / 2;
  const int pad_y = (h - (int)lines.size() * line_h - ((int)lines.size() - 1) * (int)t.spacing_y_) / 2;
  const int align = std::clamp((int)t.align_, 0, 8) % 3;

  std::vector<Elem> out;
  int word = 0;
  for(size_t i = 0; i < lines.size(); i++) {
    const int n    = (int)lines[i].size();
    const int off  = pad_x + (align == 1 ? (max_w - pre[i].back()) / 2 : align == 2 ? max_w - pre[i].back() : 0);
    const int step = line_h + t.spacing_y_;
    const int y0   = i == 0 ? 0 : pad_y + (int)i * step - t.spacing_y_ / 2;
    const int y1   = i + 1 == lines.size() ? h : pad_y + (int)(i + 1) * step - t.spacing_y_ / 2;
    bool in_word   = false;
    for(int j = 0; j < n; j++) {
      if(is_space(lines[i][j])) {
        if(in_word) word++;
        in_word = false;
        continue;
      }
      in_word          = true;
      const int x0     = j == 0 ? 0 : off + pre[i][j] + t.spacing_x_ / 2;
      const int x1     = j + 1 == n ? w : off + pre[i][j + 1] + t.spacing_x_ / 2;
      const cv::Rect r = cv::Rect(x0, y0, x1 - x0, y1 - y0) & cv::Rect(0, 0, w, h);
      if(!r.empty()) out.push_back({r, (int)i, word, lines[i][j]});
    }
    if(in_word) word++;
  }
  if(cache.size() > 64) cache.clear();
  cache[key] = out;
  return out;
}

// 値が0でない範囲の列挙
std::vector<std::pair<int, int>> runs(const std::vector<uint8_t>& v) {
  std::vector<std::pair<int, int>> out;
  for(int i = 0; i < (int)v.size(); i++) {
    if(!v[i]) continue;
    int j = i;
    while(j < (int)v.size() && v[j]) j++;
    out.emplace_back(i, j);
    i = j;
  }
  return out;
}

std::vector<Elem> alpha_layout(const cv::Mat& m) {
  std::vector<uint8_t> rows(m.rows, 0);
  for(int y = 0; y < m.rows; y++) {
    const auto* row = m.ptr<cv::Vec4b>(y);
    for(int x = 0; x < m.cols; x++)
      if(row[x][3] > 8) {
        rows[y] = 1;
        break;
      }
  }
  std::vector<Elem> out;
  int line = 0, word = 0;
  for(const auto& [y0, y1] : runs(rows)) {
    std::vector<uint8_t> cols(m.cols, 0);
    for(int y = y0; y < y1; y++) {
      const auto* row = m.ptr<cv::Vec4b>(y);
      for(int x = 0; x < m.cols; x++) cols[x] |= row[x][3] > 8;
    }
    int prev = -1;
    for(const auto& [x0, x1] : runs(cols)) {
      if(prev >= 0 && x0 - prev > (y1 - y0) * 0.3f) word++;
      prev = x1;
      // 縁のぼけを含めるため1px広げる
      out.push_back({cv::Rect(x0 - 1, y0 - 1, x1 - x0 + 2, y1 - y0 + 2) & cv::Rect(0, 0, m.cols, m.rows), line, word, ""});
      if(out.size() > MAX_ELEMS) return {};
    }
    line++, word++;
  }
  return out;
}

} // namespace

std::vector<Elem> elements(const FilterInData* f, mu::Image* img, int unit, int grid) {
  const int w = (int)img->width, h = (int)img->height;
  const std::vector<Elem> whole = {{cv::Rect(0, 0, w, h), 0, 0, ""}};
  if(unit == UnitAll) return whole;
  if(unit == UnitGrid) {
    const int nx = std::clamp(grid, 1, std::min(32, w)), ny = std::clamp((int)std::lround((float)nx * h / w), 1, std::min(32, h));
    std::vector<Elem> out;
    for(int y = 0; y < ny; y++)
      for(int x = 0; x < nx; x++) out.push_back({cv::Rect(x * w / nx, y * h / ny, (x + 1) * w / nx - x * w / nx, (y + 1) * h / ny - y * h / ny), y, y * nx + x, ""});
    return out;
  }
  std::vector<Elem> out;
  // テキストは、前段のフィルタで大きさが変わっていなければ字送りを使う
  if(const auto* t = text_entt(f); t && t->img_ && (int)t->img_->width == w && (int)t->img_->height == h) out = text_layout(*t, w, h);
  if(out.empty()) out = alpha_layout(fx::view(img));
  if(out.empty()) return whole;
  if(unit == UnitChar) return out;
  std::vector<Elem> merged;
  for(const auto& e : out) {
    const bool same = !merged.empty() && (unit == UnitLine ? merged.back().line == e.line : merged.back().word == e.word);
    if(same)
      merged.back().r |= e.r;
    else
      merged.push_back({e.r, e.line, e.word, ""});
  }
  return merged;
}

} // namespace anim
