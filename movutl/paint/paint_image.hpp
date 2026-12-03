#pragma once

#include <movutl/raster/pixel_buffer.hpp>
#include <string>

// 画像ファイル(PNG/JPEG)とペイント層の橋渡し。画素はRGBAのストレートアルファ

namespace mu {

bool is_image_path(const std::string& path); // 拡張子がpng/jpg/jpeg
bool is_jpeg_path(const std::string& path);
// 8bit RGBAに変換して読む(JPEGはEXIFの向きを反映)。失敗かmax_sizeを超える大きさは空
PixelBuffer8 load_image(const std::string& path, int max_size);
// 拡張子の形式で書く。JPEGは透明部分を白地にする。失敗しても既存のファイルは壊さない
bool write_image(const std::string& path, const PixelBuffer8& img, int jpeg_quality = 92);

} // namespace mu
