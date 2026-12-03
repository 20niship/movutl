#include <filesystem>
#include <movutl/paint/paint_cache.hpp>
#include <movutl/paint/paint_document.hpp>
#include <mutex>
#include <vector>

namespace mu {
namespace {

namespace fs = std::filesystem;

std::mutex cache_mtx;
std::vector<std::weak_ptr<PaintDocument>> cache;

fs::path project_dir(const std::string& project) {
  std::error_code ec;
  const fs::path p = fs::absolute(project.empty() ? fs::path("x") : fs::path(project), ec);
  return p.parent_path();
}

} // namespace

std::string paint_normalize_path(const std::string& path) {
  if(path.empty()) return {};
  std::error_code ec;
  const fs::path abs   = fs::absolute(path, ec);
  const fs::path canon = fs::weakly_canonical(abs, ec); // シンボリックリンク越しでも同じ文書にする
  return (ec ? abs.lexically_normal() : canon).string();
}

std::string paint_absolute_path(const std::string& path, const std::string& project) {
  if(path.empty() || fs::path(path).is_absolute()) return path;
  return (project_dir(project) / path).lexically_normal().string();
}

std::string paint_relative_path(const std::string& path, const std::string& project) {
  if(path.empty()) return {};
  const fs::path abs = paint_normalize_path(paint_absolute_path(path, project));
  const fs::path rel = abs.lexically_relative(paint_normalize_path(project_dir(project).string()));
  return rel.empty() ? abs.string() : rel.string(); // ドライブが違う等
}

std::shared_ptr<PaintDocument> open_paint_document(const std::string& path, const PaintDocument* ignore) {
  const std::string key = paint_normalize_path(path);
  if(key.empty()) return nullptr;
  std::lock_guard<std::mutex> guard(cache_mtx);
  std::erase_if(cache, [](const auto& w) { return w.expired(); });
  for(const auto& w : cache) {
    auto d = w.lock();
    if(!d || d.get() == ignore) continue;
    const auto lock = d->lock();
    if(d->path == key) return d;
  }
  std::shared_ptr<PaintDocument> d = PaintDocument::load(key);
  if(!d) return nullptr;
  d->path = key;
  d->mark_saved();
  cache.push_back(d);
  return d;
}

bool save_paint_document(const std::shared_ptr<PaintDocument>& d, const std::string& path) {
  const std::string key = paint_normalize_path(path);
  if(!d || key.empty() || !d->save(key)) return false;
  std::lock_guard<std::mutex> guard(cache_mtx);
  std::erase_if(cache, [](const auto& w) { return w.expired(); });
  bool found = false;
  for(const auto& w : cache) {
    auto other = w.lock();
    if(!other) continue;
    if(other == d) {
      found = true;
      continue;
    }
    const auto lock = other->lock();
    if(other->path == key) other->path.clear(); // 上書きされたファイルを指していた文書は、もうそのファイルではない
  }
  {
    const auto lock = d->lock();
    d->path         = key;
    d->mark_saved();
  }
  if(!found) cache.push_back(d);
  return true;
}

} // namespace mu
