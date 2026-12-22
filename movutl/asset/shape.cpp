#include <cstring>
#include <movutl/asset/project.hpp>
#include <movutl/core/opencv_compat.hpp>
//
#include <cmath>
#include <cutil/prop.hpp>
#include <limits>
#include <movutl/asset/composition.hpp>
#include <movutl/asset/image.hpp>
#include <movutl/asset/shape.hpp>
#include <movutl/core/prop_types.hpp>
#include <sstream>

namespace mu {

namespace {

std::vector<cv::Point2f> polygon_points(int32_t type, float w, float h) {
  switch(type) {
    case ShapeType_Triangle: return {{w / 2, 0}, {w, h}, {0, h}};
    case ShapeType_Hexagon: {
      std::vector<cv::Point2f> pts;
      Vec2 top_left(0, 0); // 画像左上に対応するパス座標(customのみ非0)
      for(int i = 0; i < 6; i++) {
        float a = (float)i / 6.0f * 2.0f * (float)M_PI - (float)M_PI / 2.0f;
        pts.push_back({w / 2 + w / 2 * std::cos(a), h / 2 + h / 2 * std::sin(a)});
      }
      return pts;
    }
    case ShapeType_Rect:
    default: return {{0, 0}, {w, 0}, {w, h}, {0, h}};
  }
}

// "x,y;x,y;...|x,y;..." 形式のテキストを輪郭の列にパースする。'|'で輪郭を分け、3点未満の輪郭は捨てる
std::vector<std::vector<cv::Point2f>> parse_custom_path(const std::string& s) {
  std::vector<std::vector<cv::Point2f>> contours;
  std::stringstream all(s);
  std::string part;
  while(std::getline(all, part, '|')) {
    std::vector<cv::Point2f> pts;
    std::stringstream ss(part);
    std::string seg;
    while(std::getline(ss, seg, ';')) {
      auto comma = seg.find(',');
      if(comma == std::string::npos) continue;
      try {
        float x = std::stof(seg.substr(0, comma));
        float y = std::stof(seg.substr(comma + 1));
        pts.push_back({x, y});
      } catch(...) {
        continue;
      }
    }
    if(pts.size() >= 3) contours.push_back(std::move(pts));
  }
  return contours;
}

} // namespace

void ShapeEntt::re_render_image() {
  bool need = !img_ || last_type_ != shape_type_ || last_size_ != size_ || last_color_ != color_ || last_path_ != custom_path || last_border_color_ != border_color_ || last_border_width_ != border_width_;
  if(!need) return;
  last_type_         = shape_type_;
  last_size_         = size_;
  last_color_        = color_;
  last_path_         = custom_path;
  last_border_color_ = border_color_;
  last_border_width_ = border_width_;

  std::vector<std::vector<cv::Point2f>> contours;
  Vec2 top_left(0, 0); // 画像左上に対応するパス座標(customのみ非0)
  float canvas_w, canvas_h;

  if(shape_type_ == ShapeType_Custom) {
    contours = parse_custom_path(custom_path);
    if(contours.empty()) {
      img_.reset();
      return;
    }
    float minx = std::numeric_limits<float>::max(), maxx = std::numeric_limits<float>::lowest();
    float miny = std::numeric_limits<float>::max(), maxy = std::numeric_limits<float>::lowest();
    for(auto& pts : contours) {
      for(auto& p : pts) {
        minx = std::min(minx, p.x);
        maxx = std::max(maxx, p.x);
        miny = std::min(miny, p.y);
        maxy = std::max(maxy, p.y);
      }
    }
    top_left = Vec2(minx, miny);
    canvas_w = std::max(1.0f, maxx - minx);
    canvas_h = std::max(1.0f, maxy - miny);
    for(auto& pts : contours) {
      for(auto& p : pts) {
        p.x -= minx;
        p.y -= miny;
      }
    }
  } else {
    canvas_w = std::max(1.0f, size_[0]);
    canvas_h = std::max(1.0f, size_[1]);
    if(shape_type_ != ShapeType_Circle) contours.push_back(polygon_points(shape_type_, canvas_w, canvas_h));
  }

  // 枠線がキャンバス外にはみ出さないようborder_width分だけ余白を確保する
  int pad = std::max(0, border_width_) + 2; // +2: アンチエイリアスされた縁が画像の端で欠けないための余白
  for(auto& pts : contours) {
    for(auto& p : pts) {
      p.x += pad;
      p.y += pad;
    }
  }

  if(!img_) img_ = cutil::make_ref<Image>();
  img_->resize((int)std::ceil(canvas_w) + pad * 2, (int)std::ceil(canvas_h) + pad * 2);
  origin_offset_  = shape_type_ == ShapeType_Custom ? Vec2(-(top_left[0] - pad + img_->width / 2.0f), -(top_left[1] - pad + img_->height / 2.0f)) : Vec2(0, 0);
  img_->has_alpha = true;
  // アンチエイリアスは下地と全チャンネルを混ぜるので、下地を縁の色の透明にしないと輪郭が黒ずむ
  const Vec4b edge = border_width_ > 0 && border_color_[3] > 0 ? border_color_ : color_;
  img_->fill_rgba(Vec4b(edge[0], edge[1], edge[2], 0));

  cv::Mat mat((int)img_->height, (int)img_->width, CV_8UC4, img_->data());
  cv::Scalar col(color_[0], color_[1], color_[2], color_[3]);
  cv::Scalar border_col(border_color_[0], border_color_[1], border_color_[2], border_color_[3]);
  if(shape_type_ == ShapeType_Circle) {
    cv::Point center(mat.cols / 2, mat.rows / 2);
    cv::Size axes((int)std::ceil(canvas_w) / 2, (int)std::ceil(canvas_h) / 2);
    cv::ellipse(mat, center, axes, 0, 0, 360, col, cv::FILLED, cv::LINE_AA);
    if(border_width_ > 0) cv::ellipse(mat, center, axes, 0, 0, 360, border_col, border_width_, cv::LINE_AA);
  } else {
    constexpr int kShift = 4; // 頂点を1/16ピクセル精度で描く
    std::vector<std::vector<cv::Point>> polys;
    for(auto& pts : contours) {
      auto& poly = polys.emplace_back();
      poly.reserve(pts.size());
      for(auto& p : pts) poly.push_back(cv::Point((int)std::round((p.x - 0.5f) * 16), (int)std::round((p.y - 0.5f) * 16)));
    }
    cv::fillPoly(mat, polys, col, cv::LINE_AA, kShift); // 輪郭が重なった部分は抜ける(偶奇規則)
    if(border_width_ > 0) cv::polylines(mat, polys, true, border_col, border_width_, cv::LINE_AA, kShift);
  }
}

bool ShapeEntt::render(Composition* cmp, Image* target, int frame) {
  re_render_image();
  if(!img_ || img_->empty() || !cmp || !target) return false;
  const Image* src = img_.get();
  if(!filters_.empty()) {
    // img_は再利用するキャッシュなので、フィルタはコピーに適用する(直接かけると毎フレーム累積する)
    if(!filtered_) filtered_ = cutil::make_ref<Image>();
    filtered_->resize(img_->width, img_->height);
    filtered_->has_alpha = img_->has_alpha;
    filtered_->fmt       = img_->fmt;
    std::memcpy(filtered_->data(), img_->data(), img_->size_in_bytes());
    render_filters(cmp, filtered_.get(), frame);
    src = filtered_.get();
  }
  composite(*src, target, origin_offset_);
  return true;
}

Ref<ShapeEntt> ShapeEntt::Create(const char* name, ShapeType type) {
  auto ent         = Ref<ShapeEntt>(new ShapeEntt());
  ent->name        = name;
  ent->shape_type_ = type;
  Project::AddEntity(ent);
  return ent;
}

} // namespace mu
