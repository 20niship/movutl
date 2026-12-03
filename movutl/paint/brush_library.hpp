#pragma once

#include <map>
#include <movutl/paint/brush.hpp>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace mu {

// サブツール1つ。操作で変わるのはcurrentで、reset()で初期値(initial)に戻せる
struct BrushPreset {
  std::string name;
  std::string group;        // サブツールパレットのタブ名
  std::string tool;         // ToolのID
  std::string pattern_file; // "pattern"で貼る画像(assets/brushes/内のファイル名)。BrushSettings::patternはここから読む
  BrushSettings initial, current;
  std::optional<std::set<std::string>> shown; // ツールプロパティに表示する項目のid。無ければ標準の項目
  void reset() { current = initial; }
  void set_pattern(const std::string& file); // pattern_fileと画像を差し替える
  bool shows(const std::string& item) const;
  void set_shown(const std::string& item, bool show);
};

std::vector<Vec4b> default_color_set();

// サブツール一覧と、ツールごとの選択状態
class BrushLibrary {
public:
  std::vector<BrushPreset> presets;
  std::vector<Vec4b> color_set = default_color_set(); // カラーセットの色。ブラシ設定と一緒に保存する

  static BrushLibrary standard(); // 標準サブツール

  std::vector<BrushPreset*> of_tool(const std::string& tool);
  BrushPreset* selected(const std::string& tool); // 未選択なら最初のもの。そのツールのプリセットが無ければnullptr
  bool select(const std::string& tool, const std::string& name);

  // サブツールの編集。呼ぶとBrushPreset*は無効になる
  bool duplicate(const std::string& tool, const std::string& name);                     // 直後に複製して選ぶ
  bool remove(const std::string& tool, const std::string& name);                        // ツール最後の1つは消せない
  bool move(const std::string& tool, const std::string& name, int dir);                 // 同じグループ内で1つ前(dir<0)/後(dir>0)へ
  bool rename(const std::string& tool, const std::string& name, const std::string& to); // 空とツール内の重複はfalse

  // サブツール1つの書き出し(JSON)
  bool export_preset(const std::string& tool, const std::string& name, const std::string& path) const;
  // 書き出したファイルをtoolのgroup(空ならファイルのグループ)へ追加して選ぶ。追加した名前を返す(重複は番号を付ける)。
  // 読めないファイルは何も変えずに空文字。範囲外の値は範囲内に丸める
  std::string import_preset(const std::string& path, const std::string& tool, const std::string& group = "");

  // JSON保存/読込。読込に失敗した場合はfalseで内容は変わらない。描画色と画像(tip, texture.img)は保存しない(画像はファイル名で持つ)
  std::string dump() const; // save()が書くJSON。変更の検出にも使う
  bool save(const std::string& path) const;
  bool load(const std::string& path);

private:
  std::map<std::string, std::string> selected_; // tool → preset name
};

} // namespace mu
