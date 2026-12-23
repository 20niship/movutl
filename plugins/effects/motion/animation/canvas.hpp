// 画像(やその一部)を変形して重ね直す描画先。はみ出した分は透明の余白を四辺対称に足して収める(中心がずれない)
#pragma once
#include "anim.hpp"

namespace anim {

// 変形。dx,dyはpx、rz/rx/ryは度(rx,ryは遠近あり)、pivotは対象の中心からの相対位置
struct Xf {
  float dx = 0, dy = 0, rz = 0, rx = 0, ry = 0, sx = 1, sy = 1;
  cv::Point2f pivot{0, 0};
};

// 対象(元画像の中のr)の左上原点の座標 → 元画像の中心原点の座標、への変換行列
cv::Matx33f matrix(const cv::Rect2f& r, const cv::Size& img, const Xf& x);

struct Style {
  float alpha = 1;
  float tint  = 0; // 0..1。colorへ寄せる量
  mu::Vec4b color{255, 255, 255, 255};
  bool additive = false; // 平均(モーションブラー)用の加算
};

class Canvas {
public:
  explicit Canvas(mu::Image* img);
  cv::Size size() const { return size_; }
  cv::Rect full() const { return {0, 0, size_.width, size_.height}; }
  const cv::Mat& src() const { return src_; } // 元画像(乗算済みアルファ)

  void draw(const cv::Rect& r, const cv::Matx33f& m, const Style& s = {});
  void draw(const Xf& x, const Style& s = {}) { draw(full(), matrix(cv::Rect2f(full()), size_, x), s); }
  // 元画像と同じ大きさの別の画像(乗算済みアルファ)を描く
  void draw_image(const cv::Mat& premul, const cv::Matx33f& m, const Style& s = {}, const cv::Rect& r = {});
  void commit(bool expand = true); // 結果を元のImageへ書き戻す。expand=falseなら元の大きさで切る

private:
  struct Item {
    cv::Mat px;
    cv::Matx33f m;
    Style s;
  };
  mu::Image* img_;
  cv::Size size_;
  cv::Mat src_;
  std::vector<Item> items_;
};

cv::Mat premultiply(const cv::Mat& straight);
// 乗算済みアルファの結果をImageへ書き戻す(サイズ変更可)
void store(mu::Image* img, const cv::Mat& premul);

// 画像全体を1回だけ変形する
inline void transform(mu::Image* img, const Xf& x, float alpha = 1.0f) {
  Canvas c(img);
  Style s;
  s.alpha = alpha;
  c.draw(x, s);
  c.commit();
}

} // namespace anim
