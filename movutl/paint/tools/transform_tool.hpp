#pragma once

#include <algorithm>
#include <cmath>
#include <movutl/paint/tools/tool.hpp>

namespace mu {

// 変形(枠内=移動、角=同率拡大、辺の中点=片方向、枠外=回転)。commit_transform()まで何回ドラッグしても同じ変形が続く
class TransformTool : public Tool {
public:
  using Tool::Tool;

  enum class Mode { Move, Rotate, Scale, ScaleX, ScaleY };

  // 枠qに対して(x,y)を押した時の操作。handleは掴んだ角(Scale)か辺(ScaleX/Y、qの辺の番号)
  struct Hit {
    Mode mode;
    int handle;
  };
  static Hit hit_test(const std::array<Vec2, 4>& q, float x, float y, float radius) {
    const auto near = [&](float hx, float hy) { return std::hypot(x - hx, y - hy) <= radius; };
    for(int i = 0; i < 4; i++)
      if(near(q[i][0], q[i][1])) return {Mode::Scale, i};
    for(int i = 0; i < 4; i++) {
      const Vec2 &a = q[i], &b = q[(i + 1) % 4];
      if(near((a[0] + b[0]) * 0.5f, (a[1] + b[1]) * 0.5f)) return {i % 2 ? Mode::ScaleX : Mode::ScaleY, i};
    }
    // 枠の中(4辺に対して同じ側)なら移動
    int positive = 0;
    for(int i = 0; i < 4; i++) {
      const Vec2 &a = q[i], &b = q[(i + 1) % 4];
      if((b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]) > 0) positive++;
    }
    return {positive == 0 || positive == 4 ? Mode::Move : Mode::Rotate, -1};
  }

  bool press(const ToolContext& c, const PenSample& p) override {
    if(!c.doc->transforming() && !c.doc->begin_transform(c.layer)) return false;
    start_       = c.doc->transform();
    from_        = Vec2(p.x, p.y);
    const auto q = c.doc->transform_corners();
    center_      = Vec2((q[0][0] + q[2][0]) * 0.5f, (q[0][1] + q[2][1]) * 0.5f);
    mode_        = hit_test(q, p.x, p.y, c.handle_radius).mode;
    return true;
  }
  void drag(const ToolContext& c, const PenSample& p) override { apply(c, p, false); }
  std::unique_ptr<PaintEdit> release(const ToolContext& c) override {
    c.doc->set_transform(c.doc->transform(), true); // 操作中の粗い表示を滑らかにする。確定はしない
    return nullptr;
  }
  void cancel(const ToolContext& c) override { c.doc->set_transform(start_); } // このドラッグだけ取り消す

private:
  // 回転する前の向きで見た、中心からの位置
  Vec2 local(float x, float y) const {
    const float c = std::cos(start_.angle), s = std::sin(start_.angle), px = x - center_[0], py = y - center_[1];
    return Vec2(px * c + py * s, -px * s + py * c);
  }
  void apply(const ToolContext& c, const PenSample& p, bool smooth) {
    PaintTransform t = start_;
    const Vec2 a = local(from_[0], from_[1]), b = local(p.x, p.y);
    const auto ratio = [](float to, float from) { return std::abs(from) < 0.5f ? 1.0f : to / from; };
    switch(mode_) {
      case Mode::Move:
        t.dx += p.x - from_[0];
        t.dy += p.y - from_[1];
        break;
      case Mode::Rotate: t.angle += std::atan2(p.y - center_[1], p.x - center_[0]) - std::atan2(from_[1] - center_[1], from_[0] - center_[0]); break;
      case Mode::Scale: {
        const float f = ratio(a[0] * b[0] + a[1] * b[1], a[0] * a[0] + a[1] * a[1]);
        t.sx *= f;
        t.sy *= f;
        break;
      }
      case Mode::ScaleX: t.sx *= ratio(b[0], a[0]); break;
      case Mode::ScaleY: t.sy *= ratio(b[1], a[1]); break;
    }
    c.doc->set_transform(t, smooth);
  }

  PaintTransform start_;
  Vec2 from_, center_;
  Mode mode_ = Mode::Move;
};

// レイヤー移動: ドラッグした分だけレイヤー(選択範囲があればその画素)を動かして、離した時に確定する
class MoveLayerTool : public Tool {
public:
  using Tool::Tool;
  bool press(const ToolContext& c, const PenSample& p) override {
    if(c.doc->transforming() || !c.doc->begin_transform(c.layer)) return false;
    from_ = Vec2(p.x, p.y);
    return true;
  }
  void drag(const ToolContext& c, const PenSample& p) override {
    // 整数pxの移動は画素が劣化しない
    const PaintTransform t{.dx = std::round(p.x - from_[0]), .dy = std::round(p.y - from_[1])};
    if(!(t == c.doc->transform())) c.doc->set_transform(t, false);
  }
  std::unique_ptr<PaintEdit> release(const ToolContext& c) override { return c.doc->commit_transform(); }
  void cancel(const ToolContext& c) override { c.doc->cancel_transform(); }

private:
  Vec2 from_;
};

} // namespace mu
