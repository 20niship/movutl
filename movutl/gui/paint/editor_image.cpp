// PaintEditorStateの画像の読込/書き出し、色調補正、切り抜きと大きさの変更
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <movutl/core/status_log.hpp>
#include <movutl/gui/paint/editor_state.hpp>
#include <movutl/paint/paint_image.hpp>
#include <movutl/paint/tools/crop_tool.hpp>
#include <opencv2/imgproc.hpp>

namespace mu {

namespace {
std::string stem(const std::string& path) { return std::filesystem::path(path).stem().string(); }
CropTool& crop_tool(const ToolManager& tools) { return *static_cast<CropTool*>(tools.find("crop")); }

// 選択中レイヤーのすぐ上。アニメーションフォルダーの中に置くとセル指定の無いセルになって表示されないので、フォルダーの上にする
LayerPos above(const PaintDocument& d, LayerId active) {
  if(const LayerId folder = d.animation_folder_of(active)) active = folder;
  const auto pos = d.locate(active);
  return pos ? LayerPos{pos->parent, pos->index + 1} : LayerPos{};
}
} // namespace

bool PaintEditorState::open_image(const std::string& path) {
  const PixelBuffer8 img = load_image(path, kMaxCanvasSize);
  if(img.empty()) return false;
  auto d  = std::make_shared<PaintDocument>(img.width(), img.height());
  auto bg = d->insert_image(kRootLayer, 0, "背景", img); // 開いた直後の状態はundoしない
  if(!bg) return false;
  d->mark_saved();
  set_document(std::move(d));
  image_source = path;
  return true;
}

bool PaintEditorState::place_image(const std::string& path) {
  if(!doc_ || tools.busy()) return false;
  PixelBuffer8 img = load_image(path, kMaxCanvasSize);
  if(img.empty()) return false;
  commit_transform();
  const int W = doc_->width(), H = doc_->height();
  const float k = std::min((float)W / img.width(), (float)H / img.height());
  if(k < 1) {
    PixelBuffer8 small(std::max(1, (int)std::lround(img.width() * k)), std::max(1, (int)std::lround(img.height() * k)));
    // 透明な画素の色は縁に混ざる(乗算済みにしない)が、写真の配置では目立たない
    const cv::Mat src(img.height(), img.width(), CV_8UC4, img.data());
    cv::Mat dst(small.height(), small.width(), CV_8UC4, small.data());
    cv::resize(src, dst, dst.size(), 0, 0, cv::INTER_AREA);
    img = std::move(small);
  }
  const auto [parent, index] = above(*doc_, active_layer());
  if(!commit(doc_->insert_image(parent, index, stem(path), img, (W - img.width()) / 2, (H - img.height()) / 2))) return false;
  set_active_layer(doc_->find(parent)->children[index].id);
  edit_mask = false;
  return true;
}

bool PaintEditorState::export_image(const std::string& path, int jpeg_quality) {
  if(!doc_ || tools.busy()) return false;
  commit_transform();
  PixelBuffer8 img;
  doc_->composite(img, Vec4b(), false);
  return write_image(path, img, jpeg_quality);
}

bool PaintEditorState::pristine() const {
  if(!doc_ || shared() || modified() || !doc_->path.empty() || !image_source.empty() || doc_->timeline()) return false;
  const auto rows = doc_->rows();
  return rows.size() == 1 && doc_->find(rows[0].id)->img.tile_count() == 0;
}

bool PaintEditorState::add_adjustment(AdjustType type) {
  if(!doc_ || tools.busy()) return false;
  commit_transform();
  const auto [parent, index] = above(*doc_, active_layer());
  const std::string name     = std::string(adjust_name(type)) + " " + std::to_string(doc_->rows().size() + 1);
  if(!commit(doc_->insert_adjustment(parent, index, name, Adjustment::make(type)))) return false;
  set_active_layer(doc_->find(parent)->children[index].id);
  return true;
}

bool PaintEditorState::edit_canvas() {
  if(!doc_ || tools.busy()) return false;
  commit_transform();
  stop();
  return true;
}

bool PaintEditorState::resize_canvas(int w, int h, int ox, int oy) { return w <= kMaxCanvasSize && h <= kMaxCanvasSize && edit_canvas() && commit(doc_->resize_canvas(w, h, ox, oy)); }

bool PaintEditorState::resize_image(int w, int h, PaintDocument::Resample r) { return w <= kMaxCanvasSize && h <= kMaxCanvasSize && edit_canvas() && commit(doc_->resize_image(w, h, r)); }

bool PaintEditorState::crop_to_selection() {
  if(!edit_canvas() || !doc_->selection()) return false;
  const PaintRect r = doc_->selection()->bounds();
  return commit(doc_->resize_canvas(r.w, r.h, -r.x, -r.y, "切り抜き"));
}

bool PaintEditorState::commit_crop() {
  CropTool& c = crop_tool(tools);
  if(!doc_ || tools.busy() || tools.selected().id != "crop" || !c.pending(*doc_)) return false;
  const PaintRect r = c.box(*doc_);
  if(r.w > kMaxCanvasSize || r.h > kMaxCanvasSize) {
    push_status_log(StatusLevel::Warning, "切り抜きの枠が大きすぎます");
    return false;
  }
  if(!edit_canvas()) return false;
  c.reset();
  return commit(doc_->resize_canvas(r.w, r.h, -r.x, -r.y, "切り抜き"));
}

bool PaintEditorState::cancel_crop() {
  CropTool& c = crop_tool(tools);
  if(!doc_ || tools.selected().id != "crop" || !c.pending(*doc_)) return false;
  if(tools.busy()) tools.cancel();
  c.reset();
  return true;
}

} // namespace mu
