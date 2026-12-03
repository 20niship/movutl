#pragma once

#include <cmath>
#include <movutl/paint/tools/tool.hpp>

namespace mu {

// 長方形選択と投げなわ選択。ドラッグせずに離すと、置き換えの時は選択解除になる
class SelectTool : public Tool {
public:
  enum class Shape { Rect, Lasso };
  SelectTool(std::string id, std::string name, std::string key, Shape shape) : Tool(std::move(id), std::move(name), std::move(key)), shape_(shape) {}

  bool press(const ToolContext&, const PenSample& p) override {
    points_ = {Vec2(p.x, p.y)};
    return true;
  }
  void drag(const ToolContext&, const PenSample& p) override {
    if(shape_ == Shape::Rect) points_.resize(1);
    points_.push_back(Vec2(p.x, p.y));
  }
  std::unique_ptr<PaintEdit> release(const ToolContext& c) override {
    const auto pts = preview();
    points_.clear();
    const int w = c.doc->width(), h = c.doc->height();
    // 長方形は軸に平行な4点なので、投げなわと同じ「画素の中心が内側」の規則で作れる
    return c.doc->select(Selection::polygon(w, h, pts), c.select_op);
  }
  void cancel(const ToolContext&) override { points_.clear(); }
  std::vector<Vec2> preview() const override {
    if(shape_ == Shape::Lasso || points_.size() < 2) return points_;
    const Vec2 &a = points_.front(), &b = points_.back();
    return {a, Vec2(b[0], a[1]), b, Vec2(a[0], b[1])};
  }

private:
  Shape shape_;
  std::vector<Vec2> points_;
};

// 自動選択: 押した所と色の近い領域を選ぶ
class WandTool : public Tool {
public:
  using Tool::Tool;
  RegionOptions options;

  bool press(const ToolContext& c, const PenSample& p) override {
    const int x = (int)std::floor(p.x), y = (int)std::floor(p.y);
    if(x < 0 || y < 0 || x >= c.doc->width() || y >= c.doc->height()) return false;
    edit_ = c.doc->select(c.doc->find_region(c.layer, x, y, options), c.select_op);
    return edit_ != nullptr;
  }
  std::unique_ptr<PaintEdit> release(const ToolContext&) override { return std::move(edit_); }
  void cancel(const ToolContext&) override {
    if(edit_) edit_->undo();
    edit_.reset();
  }

private:
  std::unique_ptr<PaintEdit> edit_;
};

} // namespace mu
