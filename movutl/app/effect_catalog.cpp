#include <algorithm>
#include <cctype>
#include <fstream>
#include <map>
#include <movutl/app/effect_catalog.hpp>

namespace mu {

namespace {
std::string ascii_lower(std::string_view s) {
  std::string r(s);
  for(char& c : r) c = (char)std::tolower((unsigned char)c);
  return r;
}
} // namespace

bool effect_matches(const FilterPluginTable& t, std::string_view query) {
  const std::string text = ascii_lower(std::string(t.name.c_str()) + '\n' + t.info.c_str() + '\n' + t.category);
  const std::string q    = ascii_lower(query);
  size_t pos             = 0;
  while(pos < q.size()) {
    const size_t end = std::min(q.find(' ', pos), q.size());
    if(end > pos && text.find(q.substr(pos, end - pos)) == std::string::npos) return false;
    pos = end + 1;
  }
  return true;
}

std::vector<EffectGroup> group_effects(const std::deque<FilterPluginTable>& filters, bool audio, std::string_view query) {
  std::map<std::string, std::vector<const FilterPluginTable*>> by_category;
  for(const auto& t : filters) {
    // 音声専用フィルタを映像に付けると描画スレッドで音声処理関数が呼ばれ落ちるため出し分ける
    if((t.flag == FilterAudioOnly) != audio || !effect_matches(t, query)) continue;
    by_category[t.category].push_back(&t);
  }
  std::vector<EffectGroup> groups;
  for(auto& [category, items] : by_category)
    if(!category.empty()) groups.push_back({category, std::move(items)});
  if(auto it = by_category.find(""); it != by_category.end()) groups.push_back({"", std::move(it->second)});
  return groups;
}

EffectHistory::EffectHistory(std::string path) : path_(std::move(path)) {
  if(path_.empty()) return;
  std::ifstream in(path_);
  std::string kind;
  uint64_t guid = 0;
  while(in >> kind >> guid) {
    if(kind == "favorite") favorites_.push_back(guid);
    if(kind == "recent" && recent_.size() < kMaxRecent) recent_.push_back(guid);
  }
}

EffectHistory& EffectHistory::Get() {
  static EffectHistory history("effect_history.txt");
  return history;
}

bool EffectHistory::is_favorite(uint64_t guid) const { return std::find(favorites_.begin(), favorites_.end(), guid) != favorites_.end(); }

void EffectHistory::toggle_favorite(uint64_t guid) {
  if(std::erase(favorites_, guid) == 0) favorites_.push_back(guid);
  save();
}

void EffectHistory::add_recent(uint64_t guid) {
  std::erase(recent_, guid);
  recent_.insert(recent_.begin(), guid);
  if(recent_.size() > kMaxRecent) recent_.resize(kMaxRecent);
  save();
}

void EffectHistory::save() const {
  if(path_.empty()) return;
  std::ofstream out(path_);
  for(uint64_t g : favorites_) out << "favorite " << g << '\n';
  for(uint64_t g : recent_) out << "recent " << g << '\n';
}

} // namespace mu
