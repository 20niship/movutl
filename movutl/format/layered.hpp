#pragma once

#include <memory>
#include <movutl/paint/paint_document.hpp>
#include <string>
#include <vector>

// レイヤーを保つ交換形式(PSD / OpenRaster)の読み書き

namespace mu {

struct LayeredImport {
  std::unique_ptr<PaintDocument> doc; // 失敗時はnullptr。保存先(path)は未定で、変更なしの状態
  std::string error;                  // 失敗の理由
  std::vector<std::string> warnings;  // 読み込めたが落ちた/変わった情報
};

struct LayeredExport {
  bool ok = false;
  std::string error;
  std::vector<std::string> warnings; // 書き出せたが落ちた/変わった情報
};

bool is_layered_path(const std::string& path); // 拡張子が.psdか.ora(大文字小文字は区別しない)

// 形式は拡張子で選ぶ
LayeredImport import_layered(const std::string& path);
// docの保存先と変更状態は変えない。ストローク/変形の途中では失敗する
LayeredExport export_layered(const PaintDocument& doc, const std::string& path);

} // namespace mu
