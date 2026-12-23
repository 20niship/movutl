// エフェクト追加UI向けの分類・検索・お気に入り/最近使ったもの。プラグインが宣言した情報だけで並べる(個々の名前や分類名は持たない)
#pragma once
#include <cstdint>
#include <deque>
#include <string>
#include <string_view>
#include <vector>

#include <movutl/plugin/filter.hpp>

namespace mu {

struct EffectGroup {
  std::string category; // 空 = 分類を宣言していないもの
  std::vector<const FilterPluginTable*> items;
};

// 空白区切りの全ての語が、名前・説明・分類のどれかに含まれるか(ASCIIは大文字小文字を区別しない)
bool effect_matches(const FilterPluginTable& t, std::string_view query);

// audioに合う種類のエフェクトをqueryで絞り、分類ごとにまとめる。分類は名前順(分類なしは最後)、分類内は登録順
std::vector<EffectGroup> group_effects(const std::deque<FilterPluginTable>& filters, bool audio, std::string_view query);

// お気に入りと最近使ったエフェクト(guidで記録)。変更のたびにpathへ保存する(pathが空なら保存しない)
class EffectHistory {
public:
  static constexpr size_t kMaxRecent = 8;

  explicit EffectHistory(std::string path = "");
  static EffectHistory& Get(); // 作業フォルダの effect_history.txt を使う

  bool is_favorite(uint64_t guid) const;
  void toggle_favorite(uint64_t guid);
  void add_recent(uint64_t guid); // 先頭へ。重複は移動する
  const std::vector<uint64_t>& favorites() const { return favorites_; }
  const std::vector<uint64_t>& recent() const { return recent_; }

private:
  void save() const;
  std::string path_;
  std::vector<uint64_t> favorites_, recent_;
};

} // namespace mu
