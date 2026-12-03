#pragma once

#include <imgui.h>
#include <map>
#include <memory>
#include <movutl/gui/gui.hpp>
#include <movutl/gui/paint/editor_state.hpp>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace mu {

// ペイントの基本パレット。共有状態はpaint_editor()

// 全パレットを登録し、ブラシ設定を読み込む(detail::init_workspaces()より後に呼ぶ)
void register_paint_palettes();

// ブラシ設定の保存先。起動時に読み込み、変更があれば書き戻す
struct BrushStore {
  std::string path;
  std::string saved; // ファイルと一致している内容
  // 読めないファイルは上書きで失わないように<path>.bakへ退避する
  void load(BrushLibrary& lib);
  bool flush(const BrushLibrary& lib); // 変更があれば保存する。保存したらtrue
};

// 次の幅wの部品が右端に収まるなら同じ行に置く(直前の部品の直後に呼ぶ)
inline void flow_same_line(float w) {
  const float right = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
  if(ImGui::GetItemRectMax().x + ImGui::GetStyle().ItemSpacing.x + w <= right) ImGui::SameLine();
}

// 8bit色とImGuiの色の変換
inline ImVec4 to_imvec4(const Vec4b& c) { return ImVec4(c[0] / 255.0f, c[1] / 255.0f, c[2] / 255.0f, c[3] / 255.0f); }

struct ToolPanel final : UIPanel {
  void Update() override;
};
struct SubToolPanel final : UIPanel {
  void Update() override;
  std::string shown_;    // タブを合わせ済みの"ツール/グループ"
  std::string scrolled_; // スクロールを合わせ済みの選択
  std::string renaming_; // 名前を変更中のサブツール
  char name_[256] = {};
};
struct ToolPropertyPanel final : UIPanel {
  void Update() override;
};
struct BrushSizePanel final : UIPanel {
  void Update() override;
};
struct ColorPanel final : UIPanel {
  void Update() override;
  float rgb_[3] = {0, 0, 0}; // ピッカー操作中の色。8bitへ丸めると色相がずれるので保持する
  float hsv_[3] = {0, 0, 0}; // スライダー用。灰色や黒でも色相と彩度を失わないように保持する

private:
  void sliders(PaintEditorState& st);
  void color_set(PaintEditorState& st);
};
// あとの操作の対象として覚えるレイヤー
struct LayerTarget {
  std::weak_ptr<PaintDocument*> doc;
  LayerId id = 0;
};

// 不透明度などのドラッグ中は直接書き換えて表示に反映し、操作が終わった時に1回分のundoにする
class LayerLiveEdit {
public:
  void preview(PaintDocument& d, LayerId id, const LayerProps& p);
  void commit(); // 操作中の部品が無くなったら呼ぶ

private:
  std::optional<LayerTarget> target_;
  LayerProps before_;
};

struct LayerPanel final : UIPanel {
  void Update() override;

private:
  struct Thumb {
    int w = 0, h = 0;
    std::vector<ImU32> image, mask; // w x hのマス。画素の無いマスは0。maskはマスクが無ければ空
  };
  const Thumb& thumbnail(const PaintDocument& d, const PaintLayer& L);

  LayerLiveEdit live_;
  std::optional<LayerTarget> rename_; // 名前変更は終わるまで対象を覚えておく
  char name_[256]    = {};
  bool focus_rename_ = false;
  std::set<LayerId> closed_; // 閉じているフォルダー
  std::map<LayerId, Thumb> thumbs_;
  uint64_t thumbs_revision_ = 0;
  LayerTarget shown_active_; // アクティブレイヤーが変わったら、そのフォルダーを開く
};
struct LayerPropertyPanel final : UIPanel {
  void Update() override;

private:
  LayerLiveEdit live_;
  std::optional<LayerTarget> rename_;
  char name_[256] = {};
};
struct NavigatorPanel final : UIPanel {
  void Update() override;

private:
  struct Texture; // GLのテクスチャと縮小画像
  std::shared_ptr<Texture> tex_;
};
struct HistoryPanel final : UIPanel {
  void Update() override;
  int last_applied_ = -1;
  size_t last_size_ = 0;
};
struct CommandBarPanel final : UIPanel {
  void Update() override;
};

} // namespace mu
