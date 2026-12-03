#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <movutl/paint/tools/tool.hpp>

namespace mu {

// 切り抜き。ドラッグで枠を作り、ハンドルと内側のドラッグで直して、確定(PaintDocument::resize_canvas)する。枠はキャンバスの外まで広げられる
class CropTool : public Tool {
public:
  using Tool::Tool;
  float ratio = 0; // 幅/高さの固定。0は自由、負は元の画像の比率

  // 今の枠。操作していなければキャンバス全体
  PaintRect box(const PaintDocument& d) const { return pending(d) ? box_ : PaintRect{0, 0, d.width(), d.height()}; }
  // 確定できる枠がある(別の文書にしたか、大きさが変わったら無効)
  bool pending(const PaintDocument& d) const { return doc_.lock() == d.handle().lock() && w_ == d.width() && h_ == d.height() && !box_.empty(); }
  void set_box(const PaintDocument& d, const PaintRect& r) {
    doc_ = d.handle();
    w_   = d.width();
    h_   = d.height();
    box_ = r;
  }
  void reset() { box_ = {}; }
  // ハンドル8個: 偶数は角(左上から時計回り)、奇数はその次の辺の中点
  static std::array<Vec2, 8> handles(const PaintRect& r) {
    const float x0 = (float)r.x, y0 = (float)r.y, x1 = (float)(r.x + r.w), y1 = (float)(r.y + r.h), cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
    return {Vec2(x0, y0), Vec2(cx, y0), Vec2(x1, y0), Vec2(x1, cy), Vec2(x1, y1), Vec2(cx, y1), Vec2(x0, y1), Vec2(x0, cy)};
  }
  // ratioを指定の枠に反映する(幅を基準に高さを決める)
  void apply_ratio(const PaintDocument& d) {
    if(ratio == 0) return;
    PaintRect r = box(d);
    r.h         = std::max(1, (int)std::lround(r.w / aspect(d)));
    set_box(d, r);
  }

  bool press(const ToolContext& c, const PenSample& p) override {
    const PaintDocument& d = *c.doc;
    before_                = pending(d) ? box_ : PaintRect{};
    start_                 = box(d);
    px_                    = p.x;
    py_                    = p.y;
    part_                  = New;
    const auto hs          = handles(start_);
    float best             = c.handle_radius;
    for(int i = 0; i < 8; i++) {
      const float dist = std::hypot(p.x - hs[i][0], p.y - hs[i][1]);
      if(dist <= best) {
        best  = dist;
        part_ = i;
      }
    }
    // 全体の枠の内側は、移動ではなく新しい枠にする
    if(part_ == New && pending(d) && p.x > start_.x && p.y > start_.y && p.x < start_.x + start_.w && p.y < start_.y + start_.h) part_ = Move;
    return true;
  }
  void drag(const ToolContext& c, const PenSample& p) override {
    const PaintDocument& d = *c.doc;
    const int dx = (int)std::lround(p.x - px_), dy = (int)std::lround(p.y - py_);
    if(part_ == Move) return set_box(d, {start_.x + dx, start_.y + dy, start_.w, start_.h});
    int x0 = start_.x, y0 = start_.y, x1 = x0 + start_.w, y1 = y0 + start_.h;
    bool left = false, top = false; // 動かしている側
    if(part_ == New) {
      x0 = (int)std::lround(px_);
      y0 = (int)std::lround(py_);
      x1 = (int)std::lround(p.x);
      y1 = (int)std::lround(p.y);
      if(x0 == x1 && y0 == y1) return;
    } else {
      left = part_ == 0 || part_ == 6 || part_ == 7;
      top  = part_ <= 2;
      if(left) x0 += dx;
      if(part_ >= 2 && part_ <= 4) x1 += dx;
      if(top) y0 += dy;
      if(part_ >= 4 && part_ <= 6) y1 += dy;
    }
    if(ratio != 0) {
      const float a = aspect(d);
      if(part_ == 1 || part_ == 5) { // 上下の辺は高さが基準
        x1 = x0 + (int)std::lround(std::abs(y1 - y0) * a);
      } else if(part_ == New) {
        y1 = y0 + (y1 < y0 ? -1 : 1) * (int)std::lround(std::abs(x1 - x0) / a);
      } else {
        const int h = (int)std::lround(std::abs(x1 - x0) / a);
        if(top)
          y0 = y1 - h;
        else
          y1 = y0 + h;
      }
    }
    set_box(d, {std::min(x0, x1), std::min(y0, y1), std::max(1, std::abs(x1 - x0)), std::max(1, std::abs(y1 - y0))});
  }
  std::unique_ptr<PaintEdit> release(const ToolContext&) override { return nullptr; }
  void cancel(const ToolContext&) override { box_ = before_; }

private:
  static constexpr int New = -1, Move = 8;
  float aspect(const PaintDocument& d) const { return ratio > 0 ? ratio : (float)d.width() / d.height(); }

  std::weak_ptr<PaintDocument*> doc_;
  int w_ = 0, h_ = 0;
  PaintRect box_, start_, before_;
  float px_ = 0, py_ = 0;
  int part_ = New;
};

} // namespace mu
