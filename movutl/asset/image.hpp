#pragma once

#include <movutl/asset/entity.hpp>
#include <movutl/core/profiler.hpp>
#include <movutl/core/vector.hpp>

namespace cv {
class Mat;
}

namespace mu {

// 画像をdstへ置く時の変換。座標はdst中心原点・Y下向き、角度は度(時計回りが正)。
// (x,y)は基点(anchor: 画像中心からのオフセット,px)が置かれる位置。回転・拡大は基点まわりに行う。
// trueの間、このスレッドの合成(Image::place)はバイリニア補間になる。rendererがCompositionの設定を反映する
inline thread_local bool g_smooth_sampling = false;

struct Placement {
  double x = 0, y = 0;
  double anchor_x = 0, anchor_y = 0;
  double scale_x = 1, scale_y = 1; // 倍率(1.0=等倍)
  double aspect = 0;               // -1〜1。正で横が縮み(縦長)、負で縦が縮む
  double rot_x = 0, rot_y = 0, rot_z = 0;
  float alpha     = 1.0f;
  BlendType blend = Blend_Alpha;
};

class Image final : public Entity {
private:
  Vec<Vec4b> data_;
  Ref<Image> filtered_; // フィルタ適用結果を保持するスクラッチバッファ(元のdata_を破壊しないため)

  void reserve(size_t new_capacity) { data_.resize(new_capacity); }

public:
  Image() = default;
  Image(int w, int h) { resize(w, h); }
  ~Image() = default;

  unsigned int width  = 0; // MPROPERTY(name="幅", readonly=true)
  unsigned int height = 0; // MPROPERTY(name="高さ", readonly=true)
  int16_t dirty_      = 1;
  bool has_alpha      = true;

  ImageFormat fmt = ImageFormatRGBA; // MPROPERTY(name="フォーマット", readonly=true)
  std::string path;                  // MPROPERTY(name="ファイル", type="path")

  void dirty() { dirty_++; }
  int get_dirty() const { return dirty_; }
  Vec4b* data() { return data_.data(); }

  void set_rgb(const size_t x, const size_t y, const Vec3b& rgb) {
    auto* ptr = &data_[y * width + x];
    auto p    = reinterpret_cast<Vec3b*>(ptr);
    *p        = rgb;
  }

  void set_rgba(const size_t x, const size_t y, const Vec4b& rgba) {
    auto* ptr = &data_[y * width + x];
    auto p    = reinterpret_cast<Vec4b*>(ptr);
    static_assert(sizeof(Vec4b) == 4, "Vec4b size must be 4");
    *p = rgba;
  }

  size_t size() const { return width * height; }
  size_t size_in_bytes() const { return size() * 4; }
  void reset() {
    width  = 0;
    height = 0;
    data_.clear();
  }
  void fill(const uint32_t& v);
  void fill_rgba(const Vec4b& c);

  bool copyto(Image* dst, const Vec2d& pmin, float alpha_mul = 1.0f, BlendType blend = Blend_Alpha) const;
  bool copyto(Image* dst, const Vec2d& pmin, const Vec2d& pmax) const;
  bool copyto(Image* dst, const Vec2d& center, float scale, float angle, float alpha_mul = 1.0f, BlendType blend = Blend_Alpha) const;
  // 画像中心をdst上の(cx,cy)(小数可)に置き、X/Y別の拡大率(倍率)と回転(度)を掛けて合成する
  bool transform_to(Image* dst, double cx, double cy, double sx, double sy, double angle_deg, float alpha_mul = 1.0f, BlendType blend = Blend_Alpha) const;
  // Placementに従ってdstへ合成する。rot_x/rot_yが0以外なら射影変換(遠近付き)、それ以外はアフィン変換
  bool place(Image* dst, const Placement& pl) const;
  // 自身の四隅(左上,右上,左下,右下)をdst上の任意の4点corners[4]へ射影変換して合成する(AviUtl obj.drawpoly相当)
  bool drawquad(Image* dst, const Vec2 corners[4], float alpha_mul = 1.0f, BlendType blend = Blend_Alpha) const;
  bool drawpoly(Image* dst, const Vec2d corners[4], float alpha_mul = 1.0f, BlendType blend = Blend_Alpha) const;

  // 現在の不透明部分の外側にborder_widthピクセル分border_colorで縁取りを描く(塗り部分は上書きしない)
  void outline(const Vec4b& border_color, int border_width);

  void resize(const Vec2d& size) {
    MU_ASSERT(size[0] > 0 && size[1] > 0);
    width  = size[0];
    height = size[1];
    data_.resize(size_in_bytes());
  }
  void resize(const int _w, const int _h) { resize({_w, _h}); }

  template <typename T> T at(int x, int y) const {
    MU_ASSERT(x >= 0 && x < (int)width && y >= 0 && y < (int)height);
    auto ptr = &data_[(y * width + x) * sizeof(T)];
    return *(T*)ptr;
  }

  const Vec4b& operator[](size_t i) const {
    MU_ASSERT(i < size());
    return data_[i];
  }
  Vec4b& operator[](size_t i) {
    MU_ASSERT(i < size());
    return data_[i];
  }

  Vec4b rgba(const size_t x, const size_t y) const {
    MU_ASSERT(x < width);
    MU_ASSERT(y < height);
    return data_[y * width + x];
  }

  const Vec4b& operator()(const size_t x, const size_t y) const {
    MU_ASSERT(x * y < size());
    return data_[y * width + x];
  }
  Vec4b& operator()(const size_t x, const size_t y) {
    MU_ASSERT(x * y < size());
    return data_[y * width + x];
  }

  void set_cv_img(const cv::Mat* cv_img);
  void to_cv_img(cv::Mat* cv_img) const;
  void imshow(const char* name = "img") const;
  bool empty() const { return width == 0 || height == 0; }

  int channels() const {
    switch(fmt) {
      case ImageFormatRGB: return 3;
      case ImageFormatRGBA: return 4;
      case ImageFormatGRAYSCALE: return 1;
      default: MU_ASSERT(false);
    }
  }

  virtual bool render(Composition* cmp, Image* target, int frame) override;
  virtual bool source_size(Vec2& size, Vec2& origin_offset) const override;
  virtual EntityType getType() const override { return EntityType_Image; }

  static Ref<Image> Create(const char* name, const char* path = "");
  static Ref<Image> Create(const char* name, int w, int h, ImageFormat format = ImageFormatRGBA, bool add_to_pj = true);
  bool load_file(const char* path);
  virtual void reload_asset() override {
    if(!path.empty()) load_file(path.c_str());
  }

  virtual const cutil::PropInfo* getPropsInfo() const override; // MUFUNC_AUTOGEN
  virtual cutil::Prop getProps() const override;                // MUFUNC_AUTOGEN
  virtual void setProps(const cutil::Prop& props) override;     // MUFUNC_AUTOGEN
};

void cv_waitkey(int time = 0);

} // namespace mu
