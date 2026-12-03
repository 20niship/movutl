#pragma once
#include <atomic>
#include <memory>
#include <movutl/asset/entity.hpp>
#include <movutl/asset/image.hpp>
#include <mutex>
#include <string>

namespace mu {

class PaintDocument;

// ペイント文書(.mup)をコンポに置くEntity。アニメの時間は文書のタイムラインが持つ
class PaintEntt final : public Entity {
public:
  PaintEntt()  = default;
  ~PaintEntt() = default;

  std::string path_;        // MPROPERTY(name="ファイル(.mup)", type="path")
  int32_t start_frame_ = 0; // MPROPERTY(name="開始フレーム", desc="クリップの先頭で表示するペイントのフレーム(0始まり)", min=0)

  static Ref<PaintEntt> Create(const char* name);
  // 透明な新しい文書を持たせる(アニメーションフォルダーとセル1枚)。framesはタイムラインの長さ
  void new_document(int w, int h, int frames);

  // path_の文書(ペイント画面と共有する)。無ければnullptr。どのスレッドからでも呼べる
  std::shared_ptr<PaintDocument> document();
  void share_document(const PaintEntt& src); // 複製元と同じ文書を使う

  // 未保存なら文書を保存する。保存先が未定ならprojectの隣に作る。失敗時false
  bool save_document(const char* project);
  bool unsaved();      // 文書に保存していない変更がある
  bool poll_changed(); // 前回の呼び出し以降に絵が変わった。GUIスレッドから呼ぶ

  int paint_frame(int comp_frame, float comp_fps); // コンポのフレームで表示する文書のフレーム
  int comp_frame(int paint_frame, float comp_fps); // 文書のフレームが最初に映るコンポのフレーム

  virtual EntityType getType() const override { return EntityType_Paint; }
  virtual bool render(Composition* cmp, Image* target, int frame) override;
  virtual bool source_size(Vec2& size, Vec2& origin_offset) const override;

  virtual const cutil::PropInfo* getPropsInfo() const override; // MUFUNC_AUTOGEN
  virtual cutil::Prop getProps() const override;                // MUFUNC_AUTOGEN
  virtual void setProps(const cutil::Prop& props) override;     // MUFUNC_AUTOGEN

private:
  mutable std::mutex doc_mtx_;
  mutable std::shared_ptr<PaintDocument> doc_;
  std::string warned_path_; // 読み込み失敗のログを繰り返さない
  Ref<Image> img_, filtered_;
  uint64_t img_revision_ = 0, seen_revision_ = 0;
  int img_frame_ = -1;
  std::atomic<bool> rendered_busy_{false}; // ストローク/変形の途中を描いた。中止でrevisionが戻ってもキャッシュを捨てる
};

// 絵が変わったPaintEnttの範囲の描画キャッシュを無効化する。GUIスレッドから毎フレーム呼ぶ
void invalidate_changed_paint();
bool has_unsaved_project_paint(); // プロジェクトのペイントに保存していない変更がある

} // namespace mu
