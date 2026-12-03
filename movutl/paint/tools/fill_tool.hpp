#pragma once

#include <cmath>
#include <movutl/paint/tools/tool.hpp>

namespace mu {

// 塗りつぶし: 押した所と色の近い領域を描画色で塗る(透明色なら消す)
class FillTool : public Tool {
public:
  using Tool::Tool;
  FillOptions options{{{.expand = 1}, LayerRef::Current}}; // 線のアンチエイリアス部分に隙間が残らないよう1px広げる

  bool uses_color() const override { return true; }
  bool press(const ToolContext& c, const PenSample& p) override {
    edit_ = c.doc->fill(c.layer, (int)std::floor(p.x), (int)std::floor(p.y), c.brush.color, options, c.brush.engine == "erase", c.on_mask);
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
