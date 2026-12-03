#pragma once

#include <memory>
#include <string>

namespace mu {

class PaintDocument;

// ペイント画面の編集をコンポの描画へ反映するため、同じ.mupは1つの文書を共有する(読めなければnullptr、ignoreは開き直し用)
std::shared_ptr<PaintDocument> open_paint_document(const std::string& path, const PaintDocument* ignore = nullptr);
// 保存して、以後pathを開くとこの文書が返るようにする。失敗時は何も変えない
bool save_paint_document(const std::shared_ptr<PaintDocument>& d, const std::string& path);

std::string paint_normalize_path(const std::string& path);
// 基準はprojectのあるフォルダー(未保存のプロジェクトでは作業ディレクトリ)
std::string paint_absolute_path(const std::string& path, const std::string& project);
std::string paint_relative_path(const std::string& path, const std::string& project);

} // namespace mu
