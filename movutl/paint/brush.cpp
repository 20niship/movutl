#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <movutl/core/anim.hpp>
#include <movutl/core/filesystem.hpp>
#include <movutl/paint/brush.hpp>
#include <mutex>
#include <stb_image.h>

namespace mu {

float eval_brush_curve(const BrushCurve& c, float t) {
  if(c[0] == c[1] && c[2] == c[3]) return t;
  return std::clamp((float)detail::eval_cubic_bezier(c[0], c[1], c[2], c[3], t), 0.0f, 1.0f);
}

void CircleTip::render(const TipParams& p, int w, int h, float* mask) const {
  // 見た目の太さが変わらないように、ぼかし幅の増減は外周の内と外へ半分ずつ振り分ける
  const float outer = aa_ > 0 ? p.radius + (aa_ - 1.0f) * 0.5f : std::max(p.radius, 0.71f); // ぼかさない時も1px以上は塗る
  const float inner = p.radius * std::clamp(hardness_, 0.0f, 1.0f);
  const float edge  = std::max({outer - inner, aa_, 0.001f}); // 最低aa_pxはぼかしてアンチエイリアスにする
  for(int j = 0; j < h; j++) {
    for(int i = 0; i < w; i++) {
      const float d = std::hypot(i + 0.5f - p.cx, j + 0.5f - p.cy);
      if(d < outer) mask[j * w + i] = std::clamp((outer - d) / edge, 0.0f, 1.0f);
    }
  }
}

void ImageTip::render(const TipParams& p, int w, int h, float* mask) const {
  if(!img_ || img_->empty() || p.radius <= 0) return;
  const float ca = std::cos(p.angle), sa = std::sin(p.angle);
  const int iw = img_->width(), ih = img_->height();
  for(int j = 0; j < h; j++) {
    for(int i = 0; i < w; i++) {
      // 画面座標 → 先端ローカル座標(-1〜1)。angleだけ逆回転する
      const float dx = (i + 0.5f - p.cx) / p.radius, dy = (j + 0.5f - p.cy) / p.radius;
      const float u = dx * ca + dy * sa, v = -dx * sa + dy * ca;
      if(u < -1 || u >= 1 || v < -1 || v >= 1) continue;
      const Vec4b& c  = (*img_)((int)((u + 1) * 0.5f * iw), (int)((v + 1) * 0.5f * ih));
      const float lum = (0.299f * c[0] + 0.587f * c[1] + 0.114f * c[2]) / 255.0f;
      mask[j * w + i] = (1.0f - lum) * c[3] / 255.0f;
    }
  }
}

std::shared_ptr<PixelBuffer8> load_brush_image(const std::string& path) {
  int w = 0, h = 0, n = 0;
  unsigned char* d = stbi_load(path.c_str(), &w, &h, &n, 4);
  if(!d) return nullptr;
  auto img = std::make_shared<PixelBuffer8>(w, h);
  for(size_t i = 0; i < img->size(); i++) img->data()[i] = Vec4b{d[i * 4], d[i * 4 + 1], d[i * 4 + 2], d[i * 4 + 3]};
  stbi_image_free(d);
  return img;
}

namespace {
std::filesystem::path brush_dir() { return std::filesystem::path(fs_get_asset_path()) / "brushes"; }
} // namespace

std::shared_ptr<const PixelBuffer8> brush_asset(const std::string& file) {
  // 読み込んだ設定ファイルから任意のパスを開かないように、名前だけを受け付ける
  if(file.empty() || file.find_first_of("/\\:") != std::string::npos || file.find("..") != std::string::npos) return nullptr;
  static std::mutex mutex;
  static std::map<std::string, std::shared_ptr<const PixelBuffer8>> cache;
  const std::lock_guard lock(mutex);
  const auto it = cache.find(file);
  if(it != cache.end()) return it->second;
  std::shared_ptr<const PixelBuffer8> img = load_brush_image((brush_dir() / file).string());
  if(img) cache.emplace(file, img);
  return img;
}

std::vector<std::string> list_brush_assets() {
  std::vector<std::string> v;
  std::error_code ec;
  for(std::filesystem::directory_iterator it(brush_dir(), ec), end; !ec && it != end; it.increment(ec)) {
    const auto ext = it->path().extension();
    if(ext == ".png" || ext == ".jpg" || ext == ".bmp") v.push_back(it->path().filename().string());
  }
  std::sort(v.begin(), v.end());
  return v;
}

float BrushTexture::sample(int x, int y) const {
  if(!img || img->empty() || depth <= 0) return 1.0f;
  const float s = std::max(scale, 0.01f);
  auto wrap     = [](float v, int n) {
    int i = (int)std::floor(v) % n;
    return i < 0 ? i + n : i;
  };
  const Vec4b& c  = (*img)(wrap(x / s, img->width()), wrap(y / s, img->height()));
  const float lum = (0.299f * c[0] + 0.587f * c[1] + 0.114f * c[2]) / 255.0f;
  return 1.0f - depth * (1.0f - lum);
}

} // namespace mu
