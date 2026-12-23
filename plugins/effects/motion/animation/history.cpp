#include "history.hpp"
#include <map>
#include <mutex>

namespace anim {
namespace {

using Key = std::pair<const void*, uint64_t>;
std::mutex mtx;
std::map<std::pair<Key, int>, std::pair<uint64_t, cv::Mat>> frames; // (フィルタ, オブジェクト, frame) -> (使用順, 画像)
uint64_t tick              = 0;
size_t total_bytes         = 0;
constexpr size_t MAX_BYTES = 384u << 20; // 全体の上限。超えたら使っていないものから捨てる

Key key_of(const void* key, const FilterInData* f) { return {key, f->entt ? f->entt->guid_ : 0}; }

} // namespace

void history_push(const void* key, const FilterInData* f) {
  const cv::Mat copy = fx::view(f->img).clone();
  std::lock_guard<std::mutex> lock(mtx);
  auto& slot = frames[{key_of(key, f), f->frame}];
  total_bytes -= slot.second.total() * 4;
  slot = {++tick, copy};
  total_bytes += copy.total() * 4;
  while(total_bytes > MAX_BYTES && frames.size() > 1) {
    auto old = frames.begin();
    for(auto it = frames.begin(); it != frames.end(); ++it)
      if(it->second.first < old->second.first) old = it;
    total_bytes -= old->second.second.total() * 4;
    frames.erase(old);
  }
}

cv::Mat history_get(const void* key, const FilterInData* f, int frame) {
  std::lock_guard<std::mutex> lock(mtx);
  auto it = frames.find({key_of(key, f), frame});
  if(it == frames.end() || it->second.second.cols != (int)f->img->width || it->second.second.rows != (int)f->img->height) return {};
  it->second.first = ++tick;
  return it->second.second;
}

} // namespace anim
