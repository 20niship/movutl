#include <IconsFontAwesome6.h>
#include <imgui.h>
// --
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <movutl/gui/paint/canvas_input.hpp>
#include <movutl/gui/paint/canvas_panel.hpp>
#include <movutl/gui/paint/canvas_texture.hpp>
#include <movutl/gui/paint/cel_timeline_panel.hpp>
#include <movutl/gui/paint/editor_state.hpp>
#include <movutl/gui/workspace_presets.hpp>
#include <movutl/paint/tools/crop_tool.hpp>
#include <movutl/paint/tools/select_tool.hpp>
#include <movutl/paint/tools/transform_tool.hpp>
#include <optional>

namespace mu {

namespace {

constexpr int kDefaultWidth = 1920, kDefaultHeight = 1080;
constexpr float kPi            = 3.14159265f;
constexpr float kClickSlop     = 4.0f;  // これ以下の移動はクリック扱い(screen px)
constexpr float kZoomPerPixel  = 0.01f; // 拡大縮小ドラッグの速さ
constexpr float kZoomPerNotch  = 1.15f; // ホイール1段の倍率
constexpr float kZoomClickStep = 2.0f;
constexpr float kDash          = 8.0f;  // 点線の周期(screen px)
constexpr float kDashSpeed     = 16.0f; // 点線が流れる速さ(screen px/秒)
constexpr float kHandleHalf    = 4.0f;  // 変形ハンドルの四角の半分(screen px)

enum class Mode { Draw, Pan, Rotate, ZoomIn, ZoomOut, Size };

// 今押されているキーで、次の左ドラッグが何になるか
Mode key_mode() {
  if(is_shortcut_held("space")) return Mode::Pan;
  if(is_shortcut_held("shift+space") || is_shortcut_held("r")) return Mode::Rotate;
  if(is_shortcut_held("ctrl+space")) return Mode::ZoomIn;
  if(is_shortcut_held("alt+space")) return Mode::ZoomOut;
  if(is_shortcut_held("ctrl+alt")) return Mode::Size;
  return Mode::Draw;
}

Vec2 vec(const ImVec2& v) { return Vec2(v.x, v.y); }
ImVec2 im(const Vec2& v) { return ImVec2(v[0], v[1]); }

bool is_select_tool(const Tool& t) { return dynamic_cast<const SelectTool*>(&t) || dynamic_cast<const WandTool*>(&t); }

// クリスタと同じく Shift=追加、Alt=部分解除、両方=選択中を選択
SelectOp modifier_op(SelectOp base) {
  const auto& io = ImGui::GetIO();
  if(io.KeyShift && io.KeyAlt) return SelectOp::Intersect;
  if(io.KeyShift) return SelectOp::Add;
  if(io.KeyAlt) return SelectOp::Subtract;
  return base;
}

// aからbへ黒地に白の点線を引き、[min,max]の外は描かない。startはaでの模様の位置(screen px)
void dashed_line(ImDrawList* dl, const Vec2& a, const Vec2& b, float start, const Vec2& min, const Vec2& max) {
  const float dx = b[0] - a[0], dy = b[1] - a[1], len = std::hypot(dx, dy);
  float t0 = 0.0f, t1 = 1.0f;
  // 長い辺を拡大表示しても点の数が増えないように、表示範囲で切り詰める
  const auto clip = [&](float p, float q) {
    if(p == 0.0f) return q >= 0.0f;
    if(p < 0.0f)
      t0 = std::max(t0, q / p);
    else
      t1 = std::min(t1, q / p);
    return t0 < t1;
  };
  if(len <= 0.0f || !clip(-dx, a[0] - min[0]) || !clip(dx, max[0] - a[0]) || !clip(-dy, a[1] - min[1]) || !clip(dy, max[1] - a[1])) return;
  const auto at = [&](float t) { return ImVec2(a[0] + dx * t, a[1] + dy * t); };
  dl->AddLine(at(t0), at(t1), IM_COL32(0, 0, 0, 255));
  const float u0 = start + t0 * len, u1 = start + t1 * len;
  for(float u = std::floor(u0 / kDash) * kDash; u < u1; u += kDash) {
    const float from = std::max(u, u0), to = std::min(u + kDash * 0.5f, u1);
    if(to > from) dl->AddLine(at((from - start) / len), at((to - start) / len), IM_COL32(255, 255, 255, 255));
  }
}

// 変形ツールで変形中(枠と確定/中止を出す)
bool transform_active() {
  auto& st = paint_editor();
  return st.doc() && st.doc()->transforming() && st.tools.selected().id == "transform";
}

std::array<Vec2, 4> screen_corners() {
  auto& st = paint_editor();
  auto q   = st.doc()->transform_corners();
  for(auto& p : q) p = st.view.to_screen(p);
  return q;
}

class CanvasPanel final : public UIPanel {
public:
  void Update() override;

private:
  struct Drag {
    Mode mode;
    bool pen;
    Vec2 start;    // 開始位置(screen)
    PenEvent last; // 直近の入力(screen)
    float start_size = 0;
    bool moved       = false;
  };

  void handle_input(bool hovered);
  void begin_drag(const CanvasInputEvent& in);
  void drag_to(PenEvent e);
  void end_drag(); // Upが届かないまま操作を終える
  void fit();      // 全体表示(回転と反転は保つ)
  void fit_if_needed();
  void draw_canvas(bool hovered);
  void draw_cursor(bool hovered);
  void draw_selection(ImDrawList* dl);
  void draw_transform(ImDrawList* dl);
  void draw_crop(ImDrawList* dl);
  void draw_transform_buttons();
  ImGuiMouseCursor transform_cursor(const Vec2& screen) const;
  void draw_bar();
  Vec2 view_center() const;

  CanvasTexture tex_;
  std::optional<Drag> drag_;
  std::weak_ptr<PaintDocument*> seen_; // 表示中の文書(切り替わったら全体表示にする)
  Vec2 fit_view_size_;
  float fit_zoom_ = -1;
  bool alt_pick_  = false;             // Altで一時的にスポイトにしている
  std::vector<SelectionEdge> outline_; // 選択範囲の輪郭(作り直しは重いので変わった時だけ)
  uint64_t outline_revision_         = 0;
  ImGuiMouseCursor transform_cursor_ = ImGuiMouseCursor_Arrow;
};

Vec2 CanvasPanel::view_center() const {
  const auto& v = paint_editor().view;
  return Vec2(v.view_pos[0] + v.view_size[0] * 0.5f, v.view_pos[1] + v.view_size[1] * 0.5f);
}

void CanvasPanel::fit() {
  auto& v = paint_editor().view;
  v.fit();
  v.zoom         = std::max(CanvasView::kMinZoom, v.zoom * 0.95f); // 周りに少し余白を残す
  fit_zoom_      = v.zoom;
  fit_view_size_ = v.view_size;
}

void CanvasPanel::fit_if_needed() {
  auto& st               = paint_editor();
  auto& v                = st.view;
  const auto old         = seen_.lock();
  const bool changed_doc = !old || *old != st.doc();
  // 全体表示のまま操作していなければ、ウィンドウの大きさに追従する
  const bool resized = v.view_size != fit_view_size_ && v.zoom == fit_zoom_ && v.pan == Vec2(0, 0);
  if(!changed_doc && !resized) return;
  if(changed_doc) {
    seen_   = st.doc()->handle();
    v.angle = 0;
    v.flip  = false;
  }
  fit();
}

void CanvasPanel::begin_drag(const CanvasInputEvent& in) {
  auto& st = paint_editor();
  Drag d{key_mode(), in.pen, Vec2(in.event.sample.x, in.event.sample.y), in.event};
  if(d.mode == Mode::Draw && paint_camera_editing()) return; // ドラッグはカメラ枠の操作(draw_paint_camera)
  if(d.mode == Mode::Size) {
    auto* p = st.preset();
    if(!p) return;
    d.start_size = p->current.size;
  }
  if(d.mode == Mode::Draw) {
    PenEvent e   = in.event;
    const Vec2 c = st.view.to_canvas(d.start);
    e.sample.x   = c[0];
    e.sample.y   = c[1];
    // 修飾キーはこの操作だけ選択範囲の作成方法を切り替える(押した時点で決まる)
    const SelectOp base = st.select_op;
    st.select_op        = modifier_op(base);
    const bool started  = st.pointer(e);
    st.select_op        = base;
    if(!started) return;
  }
  drag_ = d;
}

void CanvasPanel::drag_to(PenEvent e) {
  auto& st = paint_editor();
  auto& v  = st.view;
  Drag& d  = *drag_;
  const Vec2 p(e.sample.x, e.sample.y), last(d.last.sample.x, d.last.sample.y);
  const bool up = e.phase == PenPhase::Up;
  d.last        = e;
  switch(d.mode) {
    case Mode::Draw: {
      const Vec2 c = v.to_canvas(p);
      e.sample.x   = c[0];
      e.sample.y   = c[1];
      st.pointer(e);
      break;
    }
    case Mode::Pan: v.move(Vec2(p[0] - last[0], p[1] - last[1])); break;
    case Mode::Rotate: {
      const Vec2 c  = view_center();
      const float a = std::atan2(p[1] - c[1], p[0] - c[0]) - std::atan2(last[1] - c[1], last[0] - c[0]);
      v.rotate_at(c, std::remainder(a, 2 * kPi));
      break;
    }
    case Mode::ZoomIn:
    case Mode::ZoomOut:
      d.moved = d.moved || std::hypot(p[0] - d.start[0], p[1] - d.start[1]) > kClickSlop;
      if(d.moved)
        v.zoom_at(d.start, std::exp((p[0] - last[0]) * kZoomPerPixel));
      else if(up)
        v.zoom_at(d.start, d.mode == Mode::ZoomIn ? kZoomClickStep : 1.0f / kZoomClickStep);
      break;
    case Mode::Size:
      // カーソルの円の半径がドラッグ量に追従する
      if(auto* preset = st.preset()) preset->current.size = std::clamp(d.start_size + (p[0] - d.start[0]) * 2.0f / v.zoom, 1.0f, PaintEditorState::kMaxBrushSize);
      break;
  }
  if(up) drag_.reset();
}

void CanvasPanel::end_drag() {
  if(!drag_) return;
  PenEvent e = drag_->last;
  e.phase    = PenPhase::Up;
  drag_to(e);
}

void CanvasPanel::handle_input(bool hovered) {
  auto& st = paint_editor();
  auto& v  = st.view;
  auto& io = ImGui::GetIO();

  // Altを押している間はスポイト(操作の開始より先に切り替える)
  if(!st.tools.busy() && !drag_) {
    if(is_shortcut_held("alt") && !ImGui::IsKeyDown(ImGuiKey_Space) && st.tools.selected().uses_brush())
      alt_pick_ = st.tools.begin_temporary("eyedropper");
    else if(std::exchange(alt_pick_, false))
      st.tools.end_temporary();
  }

  for(const auto& in : canvas_input_events()) {
    if(in.event.phase == PenPhase::Down) {
      const float x = in.event.sample.x - v.view_pos[0], y = in.event.sample.y - v.view_pos[1];
      if(!hovered || x < 0 || y < 0 || x >= v.view_size[0] || y >= v.view_size[1]) continue;
      if(drag_) {
        if(drag_->pen == in.pen) {
          end_drag(); // Upを取りこぼした
        } else if(in.pen) {
          st.cancel(); // 同じ接触がマウスとして先に届いていた
          drag_.reset();
        } else {
          continue;
        }
      }
      begin_drag(in);
    } else if(drag_ && drag_->pen == in.pen) {
      drag_to(in.event);
    }
  }

  if(drag_ && drag_->mode == Mode::Draw && ImGui::IsKeyPressed(ImGuiKey_Escape, false)) {
    st.cancel();
    drag_.reset();
  }
  if(ImGui::IsItemActive() && ImGui::IsMouseDown(ImGuiMouseButton_Middle)) v.move(vec(io.MouseDelta));
  if(hovered && io.MouseWheel != 0.0f) v.zoom_at(vec(io.MousePos), std::pow(kZoomPerNotch, io.MouseWheel));
  st.tick(io.DeltaTime);
}

void CanvasPanel::draw_cursor(bool hovered) {
  auto& st        = paint_editor();
  const bool size = drag_ && drag_->mode == Mode::Size;
  if(ImGui::IsItemActive() && ImGui::IsMouseDown(ImGuiMouseButton_Middle)) {
    ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
    return;
  }
  if(!hovered && !(drag_ && (drag_->mode == Mode::Draw || size))) return;
  if(!drag_ && paint_camera_editing() && key_mode() == Mode::Draw) return;
  switch(drag_ ? drag_->mode : key_mode()) {
    case Mode::Pan: ImGui::SetMouseCursor(ImGuiMouseCursor_Hand); break;
    case Mode::Rotate: ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll); break;
    case Mode::ZoomIn:
    case Mode::ZoomOut: ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW); break;
    case Mode::Draw:
    case Mode::Size: {
      if(st.tools.active().id == "transform") {
        // ドラッグ中は押した時の形のままにする(枠が動くので判定し直さない)
        if(!drag_) transform_cursor_ = transform_cursor(vec(ImGui::GetIO().MousePos));
        ImGui::SetMouseCursor(transform_cursor_);
        break;
      }
      if(is_select_tool(st.tools.active()) && !drag_) {
        const SelectOp op = modifier_op(st.select_op);
        if(op != SelectOp::Replace) {
          const char* mark = op == SelectOp::Add ? "+" : op == SelectOp::Subtract ? "-" : "x";
          const ImVec2 m   = ImGui::GetIO().MousePos;
          auto* dl         = ImGui::GetWindowDrawList();
          dl->AddText(ImVec2(m.x + 15, m.y + 9), IM_COL32(0, 0, 0, 255), mark);
          dl->AddText(ImVec2(m.x + 14, m.y + 8), IM_COL32(255, 255, 255, 255), mark);
        }
      }
      const auto* p = st.preset();
      if(!p) break;
      const float r  = p->current.size * 0.5f * st.view.zoom;
      const ImVec2 c = size ? im(drag_->start) : ImGui::GetIO().MousePos;
      auto* dl       = ImGui::GetWindowDrawList();
      // 明るい所でも暗い所でも見えるように黒と白を重ねる
      dl->AddCircle(c, r, IM_COL32(0, 0, 0, 200), 0, 2.5f);
      dl->AddCircle(c, r, IM_COL32(255, 255, 255, 230), 0, 1.0f);
      if(r >= 3.0f) {
        dl->AddCircleFilled(c, 1.5f, IM_COL32(0, 0, 0, 200));
        ImGui::SetMouseCursor(ImGuiMouseCursor_None);
      }
      break;
    }
  }
}

void CanvasPanel::draw_selection(ImDrawList* dl) {
  auto& st         = paint_editor();
  const auto& v    = st.view;
  PaintDocument& d = *st.doc();
  if(d.selection_revision() != outline_revision_) {
    outline_revision_ = d.selection_revision();
    outline_          = d.selection() ? d.selection()->outline() : std::vector<SelectionEdge>();
  }
  const Vec2 min    = v.view_pos, max(v.view_pos[0] + v.view_size[0], v.view_pos[1] + v.view_size[1]);
  const float phase = (float)std::fmod(ImGui::GetTime() * kDashSpeed, (double)kDash);
  // ponytail: 表示中の辺を毎フレーム全部描く。自動選択で辺が数万本になって重ければ画面座標でまとめる
  if(!d.transforming())
    for(const auto& e : outline_) dashed_line(dl, v.to_screen(Vec2((float)e.x0, (float)e.y0)), v.to_screen(Vec2((float)e.x1, (float)e.y1)), (e.x0 + e.y0) * v.zoom + phase, min, max);
  if(!st.tools.busy()) return;
  const auto points = st.tools.active().preview(); // 作成中の長方形/投げなわ
  float along       = phase;
  for(size_t i = 0; i < points.size(); i++) {
    const Vec2 a = v.to_screen(points[i]), b = v.to_screen(points[(i + 1) % points.size()]);
    dashed_line(dl, a, b, along, min, max);
    along += std::hypot(b[0] - a[0], b[1] - a[1]);
  }
}

void CanvasPanel::draw_transform(ImDrawList* dl) {
  const auto q      = screen_corners();
  const ImVec2 p[4] = {im(q[0]), im(q[1]), im(q[2]), im(q[3])};
  dl->AddQuad(p[0], p[1], p[2], p[3], IM_COL32(0, 0, 0, 160), 3.0f);
  dl->AddQuad(p[0], p[1], p[2], p[3], IM_COL32(80, 160, 255, 255), 1.0f);
  const auto handle = [&](const ImVec2& c) {
    const ImVec2 a(c.x - kHandleHalf, c.y - kHandleHalf), b(c.x + kHandleHalf, c.y + kHandleHalf);
    dl->AddRectFilled(a, b, IM_COL32(255, 255, 255, 255));
    dl->AddRect(a, b, IM_COL32(20, 90, 200, 255));
  };
  for(int i = 0; i < 4; i++) {
    handle(p[i]);
    handle(ImVec2((p[i].x + p[(i + 1) % 4].x) * 0.5f, (p[i].y + p[(i + 1) % 4].y) * 0.5f));
  }
}

// 切り抜きの枠の外を暗くして、枠とハンドルを描く
void CanvasPanel::draw_crop(ImDrawList* dl) {
  auto& st         = paint_editor();
  auto* crop       = dynamic_cast<CropTool*>(&st.tools.active());
  const auto& view = st.view;
  if(!crop) return;
  const PaintRect r = crop->box(*st.doc());
  const auto screen = [&](float x, float y) { return im(view.to_screen(Vec2(x, y))); };
  const float W = view.canvas_size[0], H = view.canvas_size[1];
  const float x0 = (float)r.x, y0 = (float)r.y, x1 = (float)(r.x + r.w), y1 = (float)(r.y + r.h);
  // キャンバスの角と枠の角をつないだ4枚の台形で、枠の外を塗る(回転していても合う)
  const ImVec2 outer[4] = {screen(std::min(0.0f, x0), std::min(0.0f, y0)), screen(std::max(W, x1), std::min(0.0f, y0)), screen(std::max(W, x1), std::max(H, y1)), screen(std::min(0.0f, x0), std::max(H, y1))};
  const ImVec2 inner[4] = {screen(x0, y0), screen(x1, y0), screen(x1, y1), screen(x0, y1)};
  for(int i = 0; i < 4; i++) dl->AddQuadFilled(outer[i], outer[(i + 1) % 4], inner[(i + 1) % 4], inner[i], IM_COL32(0, 0, 0, 140));
  dl->AddQuad(inner[0], inner[1], inner[2], inner[3], IM_COL32(255, 255, 255, 255), 1.0f);
  for(const Vec2& h : CropTool::handles(r)) {
    const ImVec2 c = screen(h[0], h[1]);
    dl->AddRectFilled(ImVec2(c.x - kHandleHalf, c.y - kHandleHalf), ImVec2(c.x + kHandleHalf, c.y + kHandleHalf), IM_COL32(255, 255, 255, 255));
    dl->AddRect(ImVec2(c.x - kHandleHalf, c.y - kHandleHalf), ImVec2(c.x + kHandleHalf, c.y + kHandleHalf), IM_COL32(0, 0, 0, 255));
  }
}

ImGuiMouseCursor CanvasPanel::transform_cursor(const Vec2& screen) const {
  if(!transform_active()) return ImGuiMouseCursor_Arrow;
  auto& st       = paint_editor();
  const Vec2 c   = st.view.to_canvas(screen);
  const auto hit = TransformTool::hit_test(st.doc()->transform_corners(), c[0], c[1], PaintEditorState::kHandleRadius / st.view.zoom);
  if(hit.mode == TransformTool::Mode::Move) return ImGuiMouseCursor_ResizeAll;
  if(hit.mode == TransformTool::Mode::Rotate) return ImGuiMouseCursor_Hand;
  // 掴んだハンドルが枠の中心から見てどの向きかで矢印を選ぶ(回転や反転をしても合う)
  const auto q    = screen_corners();
  const bool edge = hit.mode != TransformTool::Mode::Scale;
  const Vec2 a = q[hit.handle], b = edge ? q[(hit.handle + 1) % 4] : a;
  const float dx = (a[0] + b[0]) * 0.5f - (q[0][0] + q[2][0]) * 0.5f, dy = (a[1] + b[1]) * 0.5f - (q[0][1] + q[2][1]) * 0.5f;
  if(edge) return std::abs(dx) > std::abs(dy) ? ImGuiMouseCursor_ResizeEW : ImGuiMouseCursor_ResizeNS;
  return dx * dy > 0 ? ImGuiMouseCursor_ResizeNWSE : ImGuiMouseCursor_ResizeNESW;
}

// 枠の下(入らなければ上、それも無理なら表示の左下)に確定と中止を出す
void CanvasPanel::draw_transform_buttons() {
  auto& st                 = paint_editor();
  const auto& v            = st.view;
  const auto q             = screen_corners();
  const auto& style        = ImGui::GetStyle();
  const char* ok           = ICON_FA_CHECK " 確定";
  const char* ng           = ICON_FA_XMARK " 中止";
  const float w            = ImGui::CalcTextSize(ok).x + ImGui::CalcTextSize(ng).x + style.FramePadding.x * 4 + style.ItemSpacing.x;
  const float h            = ImGui::GetFrameHeight();
  const auto [top, bottom] = std::minmax({q[0][1], q[1][1], q[2][1], q[3][1]});
  const float left = v.view_pos[0] + 8, right = std::max(left, v.view_pos[0] + v.view_size[0] - w - 8);
  float x = std::clamp((q[0][0] + q[2][0] - w) * 0.5f, left, right), y = bottom + 16;
  if(y + h > v.view_pos[1] + v.view_size[1]) y = top - 16 - h;
  if(y < v.view_pos[1]) {
    x = left;
    y = v.view_pos[1] + v.view_size[1] - h - 8;
  }
  ImGui::SetCursorScreenPos(ImVec2(x, y));
  if(ImGui::Button(ok)) st.commit_transform();
  ImGui::SetItemTooltip("変形を確定 (Enter)");
  ImGui::SameLine();
  if(ImGui::Button(ng)) st.cancel_transform();
  ImGui::SetItemTooltip("変形を中止 (Esc)");
}

void CanvasPanel::draw_canvas(bool hovered) {
  auto& st       = paint_editor();
  const auto& v  = st.view;
  auto* dl       = ImGui::GetWindowDrawList();
  const ImVec2 a = im(v.view_pos), b(a.x + v.view_size[0], a.y + v.view_size[1]);
  dl->PushClipRect(a, b, true);
  dl->AddRectFilled(a, b, IM_COL32(60, 60, 60, 255));
  tex_.set_channels(st.channel_view);
  if(tex_.update(*st.doc())) {
    tex_.set_sampling(v.zoom);
    const float w = v.canvas_size[0], h = v.canvas_size[1];
    const ImVec2 q[4] = {im(v.to_screen(Vec2(0, 0))), im(v.to_screen(Vec2(w, 0))), im(v.to_screen(Vec2(w, h))), im(v.to_screen(Vec2(0, h)))};
    dl->AddImageQuad(tex_.id(), q[0], q[1], q[2], q[3], ImVec2(0, 0), ImVec2(1, 0), ImVec2(1, 1), ImVec2(0, 1));
    dl->AddQuad(q[0], q[1], q[2], q[3], IM_COL32(0, 0, 0, 255));
  } else {
    dl->AddText(ImVec2(a.x + 8, a.y + 8), IM_COL32(255, 120, 120, 255), "キャンバスが大きすぎて表示できません");
  }
  draw_selection(dl);
  draw_paint_camera(st, dl, hovered && key_mode() == Mode::Draw);
  draw_crop(dl);
  if(transform_active()) draw_transform(dl);
  draw_cursor(hovered);
  dl->PopClipRect();
}

void CanvasPanel::draw_bar() {
  auto& st = paint_editor();
  auto& v  = st.view;
  ImGui::AlignTextToFramePadding();
  ImGui::TextUnformatted("ズーム");
  ImGui::SameLine();
  ImGui::SetNextItemWidth(130);
  float percent = v.zoom * 100.0f;
  if(ImGui::SliderFloat("##zoom", &percent, CanvasView::kMinZoom * 100, CanvasView::kMaxZoom * 100, "%.1f%%", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp)) v.zoom_at(view_center(), percent / 100.0f / v.zoom);
  ImGui::SameLine();
  if(ImGui::Button("100%")) v.zoom_at(view_center(), 1.0f / v.zoom);
  ImGui::SameLine();
  if(ImGui::Button("全体表示")) fit();
  ImGui::SameLine(0, 16);
  ImGui::TextUnformatted("回転");
  ImGui::SameLine();
  ImGui::SetNextItemWidth(130);
  float degree = v.angle * 180.0f / kPi;
  if(ImGui::SliderFloat("##angle", &degree, -180.0f, 180.0f, "%.0f°", ImGuiSliderFlags_AlwaysClamp)) v.rotate_at(view_center(), degree * kPi / 180.0f - v.angle);
  ImGui::SameLine();
  if(ImGui::Button("0°")) v.rotate_at(view_center(), -v.angle);
  ImGui::SameLine(0, 16);
  bool flip = v.flip;
  if(ImGui::Checkbox("左右反転", &flip)) v.flip_horizontal();
  ImGui::SameLine(0, 16);
  const std::string name = st.path().empty() ? "(無題)" : std::filesystem::path(st.path()).filename().string();
  ImGui::Text("%s%s  %d x %d", name.c_str(), st.modified() ? " *" : "", st.doc()->width(), st.doc()->height());
}

void CanvasPanel::Update() {
  auto& st = paint_editor();
  if(!st.doc()) st.new_document(kDefaultWidth, kDefaultHeight);

  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
  const bool visible = ImGui::Begin(paint_window_title("canvas").c_str(), &open, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
  ImGui::PopStyleVar();
  if(!visible) {
    end_drag();
    ImGui::End();
    return;
  }
  if(ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows) || ImGui::IsWindowHovered()) set_shortcut_context("canvas");

  const ImVec2 pos = ImGui::GetCursorScreenPos(), avail = ImGui::GetContentRegionAvail();
  const float bar_height = ImGui::GetFrameHeight() + ImGui::GetStyle().ItemSpacing.y * 2;
  st.view.view_pos       = vec(pos);
  st.view.view_size      = Vec2(std::max(avail.x, 1.0f), std::max(avail.y - bar_height, 1.0f));
  st.view.canvas_size    = Vec2((float)st.doc()->width(), (float)st.doc()->height());
  fit_if_needed();

  if(transform_active()) ImGui::SetNextItemAllowOverlap(); // 上に重ねる確定/中止ボタンを押せるようにする
  ImGui::InvisibleButton("##canvas_view", im(st.view.view_size), ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonMiddle);
  const bool hovered = ImGui::IsItemHovered();
  handle_input(hovered);
  draw_canvas(hovered);
  if(transform_active() && !drag_) draw_transform_buttons();

  ImGui::SetCursorScreenPos(ImVec2(pos.x + 8, pos.y + st.view.view_size[1] + ImGui::GetStyle().ItemSpacing.y));
  draw_bar();
  ImGui::End();
}

} // namespace

Ref<UIPanel> make_canvas_panel() { return cutil::make_ref<CanvasPanel>(); }

} // namespace mu
