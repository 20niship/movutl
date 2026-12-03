#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <movutl/paint/paint_document.hpp>
#include <movutl/paint/paint_image.hpp>
#include <movutl/raster/blend.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace mu {
namespace {

namespace fs         = std::filesystem;
constexpr int T      = TiledImage::kTile;
constexpr int kLimit = 16384; // 全面バッファを確保するので、表示できる大きさ(PaintEditorState::kMaxCanvasSize)に揃える

std::string lower_extension(const std::string& path) {
  std::string e = fs::path(path).extension().string();
  for(char& c : e) c = (char)std::tolower((unsigned char)c);
  return e;
}

// srcの左上を(x,y)に置く。画像の外と透明な画素は書かない
void paste(TiledImage& img, const PixelBuffer8& src, int x, int y) {
  const int x0 = std::max(x, 0), y0 = std::max(y, 0), x1 = std::min(x + src.width(), img.width()), y1 = std::min(y + src.height(), img.height());
  if(x0 >= x1 || y0 >= y1) return;
  for(int ty = y0 / T; ty * T < y1; ty++)
    for(int tx = x0 / T; tx * T < x1; tx++) {
      PixelBuffer8* t = nullptr;
      for(int py = std::max(y0, ty * T); py < std::min(y1, (ty + 1) * T); py++)
        for(int px = std::max(x0, tx * T); px < std::min(x1, (tx + 1) * T); px++) {
          const Vec4b& s = src(px - x, py - y);
          if(!s[3]) continue;
          if(!t) t = &img.writable_tile(tx, ty);
          (*t)(px - tx * T, py - ty * T) = s;
        }
    }
}

// w x hの新しい画像へ、(ox,oy)ずらして写す
TiledImage moved(const TiledImage& src, int w, int h, int ox, int oy) {
  TiledImage out(w, h);
  for(const auto& [k, tile] : src.tiles()) paste(out, tile, TiledImage::key_tx(k) * T + ox, TiledImage::key_ty(k) * T + oy);
  return out;
}

// w x hへ拡大縮小する。透明な画素の色が混ざらないように、乗算済み(16bit)にしてから補間する
TiledImage scaled(const TiledImage& src, int w, int h, int flag) {
  TiledImage out(w, h);
  if(!src.tile_count()) return out;
  cv::Mat pre(src.height(), src.width(), CV_16UC4, cv::Scalar::all(0));
  for(const auto& [k, tile] : src.tiles()) {
    const int ox = TiledImage::key_tx(k) * T, oy = TiledImage::key_ty(k) * T;
    for(int y = 0; y < std::min(T, src.height() - oy); y++)
      for(int x = 0; x < std::min(T, src.width() - ox); x++) {
        const Vec4b& p                    = tile(x, y);
        pre.at<cv::Vec4w>(oy + y, ox + x) = cv::Vec4w(p[0] * p[3], p[1] * p[3], p[2] * p[3], p[3] * 255);
      }
  }
  cv::Mat dst;
  cv::resize(pre, dst, cv::Size(w, h), 0, 0, flag);
  PixelBuffer8 buf(w, h);
  for(int y = 0; y < h; y++)
    for(int x = 0; x < w; x++) {
      const cv::Vec4w& p = dst.at<cv::Vec4w>(y, x);
      const int a        = (p[3] + 127) / 255;
      if(!a) continue;
      Vec4b& o = buf(x, y);
      // 色はアルファとの比。補間のはみ出し(色>アルファ)は切り詰める
      for(int c = 0; c < 3; c++) o[c] = (unsigned char)std::min(255, (int)((p[c] * 255.0f) / p[3] + 0.5f));
      o[3] = (unsigned char)a;
    }
  paste(out, buf, 0, 0);
  return out;
}

// 文書の大きさに配置した画像(ライトテーブルの参考画像)をレイヤーと同じ方法で作り直す
template <class F> std::shared_ptr<const PixelBuffer8> remapped(const PixelBuffer8& src, const F& f) {
  TiledImage in(src.width(), src.height());
  paste(in, src, 0, 0);
  const TiledImage tiles = f(in);
  auto out               = std::make_shared<PixelBuffer8>(tiles.width(), tiles.height());
  for(int y = 0; y < out->height(); y++)
    for(int x = 0; x < out->width(); x++) (*out)(x, y) = tiles.get(x, y);
  return out;
}

// 全レイヤーの画素とマスクをfで作り直す
template <class F> void remap(PaintLayer& L, const F& f) {
  if(L.kind == LayerKind::Raster) L.img = f(L.img);
  if(L.mask) L.mask = f(*L.mask);
  for(auto& c : L.children) remap(c, f);
}

} // namespace

bool is_jpeg_path(const std::string& path) {
  const std::string e = lower_extension(path);
  return e == ".jpg" || e == ".jpeg";
}
bool is_image_path(const std::string& path) { return is_jpeg_path(path) || lower_extension(path) == ".png"; }

PixelBuffer8 load_image(const std::string& path, int max_size) try {
  // IMREAD_COLORはEXIFの向きを反映する。透明を持てる形式はUNCHANGEDで読む
  cv::Mat m = cv::imread(path, is_jpeg_path(path) ? cv::IMREAD_COLOR : cv::IMREAD_UNCHANGED);
  if(m.empty() || m.cols > max_size || m.rows > max_size) return {};
  if(m.depth() == CV_16U) m.convertTo(m, CV_8U, 1.0 / 257.0);
  if(m.depth() != CV_8U) return {};
  cv::Mat rgba;
  switch(m.channels()) {
    case 1: cv::cvtColor(m, rgba, cv::COLOR_GRAY2RGBA); break;
    case 3: cv::cvtColor(m, rgba, cv::COLOR_BGR2RGBA); break;
    case 4: cv::cvtColor(m, rgba, cv::COLOR_BGRA2RGBA); break;
    default: return {};
  }
  PixelBuffer8 out(rgba.cols, rgba.rows);
  for(int y = 0; y < rgba.rows; y++) std::copy_n(rgba.ptr<Vec4b>(y), rgba.cols, &out(0, y));
  return out;
} catch(const std::exception&) { // 壊れたファイルや大きすぎる確保
  return {};
}

bool write_image(const std::string& path, const PixelBuffer8& img, int jpeg_quality) try {
  if(!is_image_path(path) || img.empty()) return false;
  const cv::Mat rgba(img.height(), img.width(), CV_8UC4, const_cast<Vec4b*>(img.data()));
  cv::Mat out;
  if(is_jpeg_path(path)) {
    out.create(img.height(), img.width(), CV_8UC3);
    for(int y = 0; y < img.height(); y++)
      for(int x = 0; x < img.width(); x++) {
        const Vec4b& p = img(x, y);
        auto& o        = out.at<cv::Vec3b>(y, x);
        for(int c = 0; c < 3; c++) o[2 - c] = (unsigned char)(div255(p[c] * p[3]) + 255 - p[3]);
      }
  } else {
    cv::cvtColor(rgba, out, cv::COLOR_RGBA2BGRA);
  }
  std::vector<uchar> bytes;
  if(!cv::imencode(lower_extension(path), out, bytes, {cv::IMWRITE_JPEG_QUALITY, std::clamp(jpeg_quality, 1, 100)})) return false;
  const std::string tmp = path + ".tmp";
  std::ofstream f(tmp, std::ios::binary);
  if(!f) return false;
  f.write((const char*)bytes.data(), (std::streamsize)bytes.size());
  f.close();
  std::error_code ec;
  if(f) fs::rename(tmp, path, ec);
  if(f && !ec) return true;
  fs::remove(tmp, ec);
  return false;
} catch(const std::exception&) {
  return false;
}

// ---- 文書の操作 ----
std::unique_ptr<PaintEdit> PaintDocument::insert_image(LayerId parent, int index, const std::string& name, const PixelBuffer8& px, int x, int y) {
  const auto guard = lock();
  auto edit        = insert_layer(parent, index, name);
  if(!edit) return nullptr;
  // 画素はレイヤーの追加と1回のundoにまとまる(undoはレイヤーごと外して預かる)
  paste(find(parent)->children[index].img, px, x, y);
  mark_changed();
  return edit;
}

std::unique_ptr<PaintEdit> PaintDocument::insert_adjustment(LayerId parent, int index, const std::string& name, const Adjustment& a) {
  const auto guard = lock();
  auto edit        = insert_layer(parent, index, name, LayerKind::Adjustment);
  if(!edit) return nullptr;
  const LayerId id = find(parent)->children[index].id;
  find(id)->adjust = a;
  add_mask(id); // 選択範囲があればその外を隠す。undoは追加とまとめるので戻り値は使わない
  mark_changed();
  return edit;
}

// 大きさと全レイヤーを入れ替える。選択範囲は解除する(undoで戻る)。キャンバス座標pは p*scale+offset へ移る
std::unique_ptr<PaintEdit> PaintDocument::replace_canvas(const char* name, int w, int h, const std::function<TiledImage(const TiledImage&)>& f, const Vec2& scale, const Vec2& offset) {
  PaintLayer next = root;
  remap(next, f);
  // 2Dカメラの位置はキャンバス中央基準なので、絵との相対位置が保たれるように直す。
  // 一度も動かしていないカメラ(全キーがキャンバス全体)は、新しいキャンバス全体を映し続ける
  std::optional<PaintTimeline> timeline = timeline_;
  if(timeline && timeline->camera) {
    auto& keys       = timeline->camera->clip.keys;
    const auto whole = [](const auto& k) { return k.value_[0] == 0 && k.value_[1] == 0 && k.value_[2] == 1 && k.value_[3] == 0; };
    if(!std::all_of(keys.begin(), keys.end(), whole))
      for(auto& k : keys) {
        k.value_[0] = (w_ * 0.5f + k.value_[0]) * scale[0] + offset[0] - w * 0.5f;
        k.value_[1] = (h_ * 0.5f + k.value_[1]) * scale[1] + offset[1] - h * 0.5f;
      }
  }
  // ライトテーブルは表示だけの状態で後から変えられるので、一覧ではなく参考画像を1枚ずつ入れ替える
  std::vector<std::pair<std::shared_ptr<const PixelBuffer8>, std::shared_ptr<const PixelBuffer8>>> light; // 今の画像, 入れ替える画像
  for(const auto& item : light_)
    if(item.image) light.emplace_back(item.image, remapped(*item.image, f));

  auto toggle = [w, h, held = std::move(next.children), sel = SelectionPtr(), timeline = std::move(timeline), light = std::move(light)](PaintDocument& d) mutable {
    std::swap(d.w_, w);
    std::swap(d.h_, h);
    std::swap(d.root.children, held);
    std::swap(d.timeline_, timeline);
    for(auto& item : d.light_)
      for(const auto& [from, to] : light)
        if(item.image == from) {
          item.image = to;
          break;
        }
    for(auto& [from, to] : light) std::swap(from, to);
    SelectionPtr current = d.sel_;
    d.apply_selection(std::move(sel));
    sel = std::move(current);
  };
  toggle(*this);
  mark_changed();
  return std::make_unique<LayerEdit>(*this, name, std::move(toggle));
}

std::unique_ptr<PaintEdit> PaintDocument::resize_canvas(int w, int h, int ox, int oy, const char* name) {
  const auto guard = lock();
  if(busy() || w <= 0 || h <= 0 || w > kLimit || h > kLimit || (w == w_ && h == h_ && !ox && !oy)) return nullptr;
  return replace_canvas(name, w, h, [&](const TiledImage& img) { return moved(img, w, h, ox, oy); }, Vec2(1, 1), Vec2((float)ox, (float)oy));
}

std::unique_ptr<PaintEdit> PaintDocument::resize_image(int w, int h, Resample r) {
  const auto guard = lock();
  if(busy() || w <= 0 || h <= 0 || w > kLimit || h > kLimit || (w == w_ && h == h_)) return nullptr;
  const int flags[] = {w < w_ && h < h_ ? cv::INTER_AREA : cv::INTER_CUBIC, cv::INTER_NEAREST, cv::INTER_LINEAR, cv::INTER_CUBIC}; // Resampleの順
  return replace_canvas("画像解像度", w, h, [&](const TiledImage& img) { return scaled(img, w, h, flags[(int)r]); }, Vec2((float)w / w_, (float)h / h_), Vec2(0, 0));
}

} // namespace mu
