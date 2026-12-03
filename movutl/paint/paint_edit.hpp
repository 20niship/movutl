#pragma once

#include <functional>
#include <memory>
#include <movutl/paint/paint_timeline.hpp>
#include <movutl/raster/tiled_image.hpp>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace mu {

class PaintDocument;

// ペイント文書への1操作分のundo/redo。操作を適用した後の状態で作られる
// 文書は弱参照なので、文書が先に破棄されてもundo/redoは何もしないだけで安全
class PaintEdit {
public:
  virtual ~PaintEdit() = default;
  virtual void undo()  = 0;
  virtual void redo()  = 0;
  const std::string& name() const { return name_; } // 履歴に出す名前
  bool expired() const { return doc_.expired(); }   // 対象の文書が破棄された

protected:
  PaintEdit(const PaintDocument& d, std::string name);
  // 書き換える直前に呼ぶ。途中の操作(ストローク/変形)は中止する。文書が破棄済みならnullptr
  PaintDocument* document() const;

private:
  std::weak_ptr<PaintDocument*> doc_;
  std::string name_;
};

// 選択範囲の変更(nullptrは選択なし)
using SelectionChange = std::pair<std::shared_ptr<const Selection>, std::shared_ptr<const Selection>>; // 前, 後

// 画素の変更(ストローク/塗りつぶし/消去/変形): 触ったタイルの変更前後
class PixelEdit final : public PaintEdit {
public:
  struct Target {
    uint32_t layer; // LayerId
    bool mask;
    std::vector<TilePatch> patches;
  };
  PixelEdit(const PaintDocument& d, std::string name, std::vector<Target> targets, std::optional<SelectionChange> selection = std::nullopt) : PaintEdit(d, std::move(name)), targets_(std::move(targets)), selection_(std::move(selection)) {}
  void undo() override { apply(false); }
  void redo() override { apply(true); }

private:
  void apply(bool after);
  std::vector<Target> targets_;
  std::optional<SelectionChange> selection_;
};

// レイヤーの追加/削除/並べ替え/属性/マスク/結合。どれも「もう一度呼ぶと元に戻る」入れ替え操作1つで表せる
class LayerEdit final : public PaintEdit {
public:
  LayerEdit(const PaintDocument& d, std::string name, std::function<void(PaintDocument&)> toggle) : PaintEdit(d, std::move(name)), toggle_(std::move(toggle)) {}
  void undo() override { run(); }
  void redo() override { run(); }

private:
  void run() {
    if(auto* d = document()) apply(*d);
  }
  void apply(PaintDocument& d);
  std::function<void(PaintDocument&)> toggle_;
};

// タイムライン(fps、フレーム数、セル指定)の変更。持っている値と入れ替える
class TimelineEdit final : public PaintEdit {
public:
  TimelineEdit(const PaintDocument& d, std::string name, std::optional<PaintTimeline> before) : PaintEdit(d, std::move(name)), held_(std::move(before)) {}
  void undo() override { swap(); }
  void redo() override { swap(); }

private:
  void swap();
  std::optional<PaintTimeline> held_;
};

// 選択範囲だけの変更。画素は変わらないので文書は未保存にならない
class SelectionEdit final : public PaintEdit {
public:
  SelectionEdit(const PaintDocument& d, SelectionChange c) : PaintEdit(d, "選択範囲"), change_(std::move(c)) {}
  void undo() override { apply(change_.first); }
  void redo() override { apply(change_.second); }

private:
  void apply(const std::shared_ptr<const Selection>& s);
  SelectionChange change_;
};

} // namespace mu
