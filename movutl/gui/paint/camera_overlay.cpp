// キャンバス上の2Dカメラ枠の表示と操作
#include <cmath>
#include <imgui.h>
#include <movutl/gui/paint/cel_timeline_panel.hpp>
#include <movutl/gui/paint/editor_state.hpp>
#include <optional>

namespace mu {

namespace {

constexpr float kGrab      = 8.0f;  // ハンドルを掴める距離(screen px)
constexpr float kRotateGap = 24.0f; // 回転ハンドルを上辺から離す距離(screen px)
constexpr float kDeg       = 3.14159265f / 180.0f;

enum class Part { Move, Scale, Rotate };

struct Drag {
  Part part;
  std::weak_ptr<PaintDocument*> doc;
  int frame;
  Vec2 mouse; // 開始位置(キャンバス座標)
  CameraPose start, now;
};

float distance(const Vec2& a, const Vec2& b) { return std::hypot(a[0] - b[0], a[1] - b[1]); }

} // namespace

bool& paint_camera_editing() {
  static bool editing = false;
  return editing;
}

void draw_paint_camera(PaintEditorState& st, ImDrawList* dl, bool hovered) {
  static std::optional<Drag> drag;
  PaintDocument* d       = st.doc();
  const PaintTimeline* t = d ? d->timeline() : nullptr;
  if(!t || !t->camera) {
    paint_camera_editing() = false;
    drag.reset();
    return;
  }
  const int w = d->width(), h = d->height();
  if(drag) {
    const auto doc = drag->doc.lock();
    if(!paint_camera_editing() || !doc || *doc != d || drag->frame != d->frame() || ImGui::IsKeyPressed(ImGuiKey_Escape, false)) drag.reset();
  }
  CameraPose pose   = drag ? drag->now : t->camera->pose(d->frame());
  const ImVec2 io_m = ImGui::GetIO().MousePos;
  const Vec2 screen(io_m.x, io_m.y), mouse = st.view.to_canvas(screen);
  const auto center = [&](const CameraPose& p) { return Vec2(w * 0.5f + p.x, h * 0.5f + p.y); };

  if(paint_camera_editing()) {
    const auto handle_at = [&](const CameraPose& p) { // 回転ハンドル(screen)
      const auto q = camera_corners(p, w, h);
      const Vec2 top((q[0][0] + q[1][0]) * 0.5f, (q[0][1] + q[1][1]) * 0.5f);
      const Vec2 a = st.view.to_screen(top), c = st.view.to_screen(center(p));
      const float len = std::max(distance(a, c), 1.0f);
      return Vec2(a[0] + (a[0] - c[0]) / len * kRotateGap, a[1] + (a[1] - c[1]) / len * kRotateGap);
    };
    if(!drag && hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
      std::optional<Part> part;
      if(distance(screen, handle_at(pose)) <= kGrab) part = Part::Rotate;
      for(const Vec2& c : camera_corners(pose, w, h))
        if(!part && distance(screen, st.view.to_screen(c)) <= kGrab) part = Part::Scale;
      if(!part) { // 枠の中は移動
        const Vec2 c  = center(pose);
        const float a = -pose.angle * kDeg, dx = mouse[0] - c[0], dy = mouse[1] - c[1];
        if(std::abs(dx * std::cos(a) - dy * std::sin(a)) <= w * pose.scale * 0.5f && std::abs(dx * std::sin(a) + dy * std::cos(a)) <= h * pose.scale * 0.5f) part = Part::Move;
      }
      if(part) {
        st.stop();
        drag = Drag{*part, d->handle(), d->frame(), mouse, pose, pose};
      }
    }
    if(drag) {
      const CameraPose& s = drag->start;
      const Vec2 c = center(s), m0 = drag->mouse;
      CameraPose p = s;
      if(drag->part == Part::Move) {
        p.x += mouse[0] - m0[0];
        p.y += mouse[1] - m0[1];
      } else if(drag->part == Part::Scale) {
        p.scale = std::clamp(s.scale * distance(mouse, c) / std::max(distance(m0, c), 1.0f), PaintCamera::kMinScale, PaintCamera::kMaxScale);
      } else {
        p.angle += std::remainder(std::atan2(mouse[1] - c[1], mouse[0] - c[0]) - std::atan2(m0[1] - c[1], m0[0] - c[0]), 360.0f * kDeg) / kDeg;
      }
      drag->now = pose = p;
      if(!ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
        if(!(p == s)) edit_paint_timeline(st, "2Dカメラ", [&](PaintTimeline& n) { n.camera->set_key(drag->frame, p); });
        drag.reset();
      }
    }
    const Vec2 r = handle_at(pose);
    dl->AddCircleFilled(ImVec2(r[0], r[1]), 5.0f, IM_COL32(60, 170, 255, 255));
  }

  const auto q = camera_corners(pose, w, h);
  ImVec2 p[4];
  for(int i = 0; i < 4; i++) {
    const Vec2 s = st.view.to_screen(q[i]);
    p[i]         = ImVec2(s[0], s[1]);
  }
  dl->AddQuad(p[0], p[1], p[2], p[3], IM_COL32(0, 0, 0, 160), 3.0f);
  dl->AddQuad(p[0], p[1], p[2], p[3], IM_COL32(60, 170, 255, 255), 1.5f);
  dl->AddText(ImVec2(p[0].x + 4, p[0].y + 4), IM_COL32(60, 170, 255, 255), "カメラ");
  if(paint_camera_editing()) {
    for(const ImVec2& c : p) dl->AddRectFilled(ImVec2(c.x - 4, c.y - 4), ImVec2(c.x + 4, c.y + 4), IM_COL32(60, 170, 255, 255));
    const Vec2 c = st.view.to_screen(center(pose));
    dl->AddLine(ImVec2(c[0] - 8, c[1]), ImVec2(c[0] + 8, c[1]), IM_COL32(60, 170, 255, 255));
    dl->AddLine(ImVec2(c[0], c[1] - 8), ImVec2(c[0], c[1] + 8), IM_COL32(60, 170, 255, 255));
  }
}

} // namespace mu
