#pragma once

#include <memory>
#include <movutl/asset/paint.hpp>
#include <movutl/gui/paint/canvas_view.hpp>
#include <movutl/input/pen_input.hpp>
#include <movutl/paint/brush_library.hpp>
#include <movutl/paint/paint_document.hpp>
#include <movutl/paint/tools/tool_manager.hpp>
#include <string>
#include <vector>

namespace mu {

enum class PaintColorSlot { Main, Sub, Transparent };

// レイヤー一覧でドロップした位置(対象の上、フォルダーの中、対象の下)
enum class DropZone { Above, Into, Below };

// ペイント画面の状態(キャンバスと各パレットが共有する)。ImGuiに依存しない。GUIスレッドから使う
class PaintEditorState {
public:
  static constexpr int kMaxCanvasSize     = 16384;
  static constexpr float kMaxBrushSize    = kBrushSizeMax;
  static constexpr float kMinBrushOpacity = 0.01f;
  static constexpr float kHandleRadius    = 8.0f; // 変形のハンドルを掴める距離(screen px)

  ToolManager tools;
  BrushLibrary brushes = BrushLibrary::standard();

  Vec4b main_color{0, 0, 0, 255};
  Vec4b sub_color{255, 255, 255, 255};
  PaintColorSlot color_slot = PaintColorSlot::Main;
  std::vector<Vec4b> color_history; // 描画に使った色(新しい順、重複なし)
  static constexpr size_t kMaxColorHistory = 32;

  CanvasView view; // キャンバスの表示位置。view_pos/view_size/canvas_sizeはキャンバスパネルが毎フレーム設定する

  // ---- 文書 ----
  PaintDocument* doc() const { return doc_.get(); }                         // 未作成ならnullptr
  bool new_document(int w, int h);                                          // レイヤー1枚の文書を作る。大きさが不正ならfalse
  bool open(const std::string& path);                                       // 失敗時は今の文書のまま
  void adopt(std::shared_ptr<PaintDocument> d, const std::string& source) { // sourceから読み込んだ文書(PSD/ORA)を編集する
    set_document(std::move(d));
    image_source = source; // 保存と書き出しの初期のファイル名に使う
  }
  bool save(); // 保存先が未定(pathが空)ならfalse
  bool save_as(const std::string& path);
  const std::string& path() const {
    static const std::string none;
    return doc_ ? doc_->path : none;
  }
  bool modified() const { return doc_ && doc_->modified(); }         // 破棄する前の確認はGUIで行う
  bool shared() const { return doc_ && doc_.use_count() > 1; }       // プロジェクトも持っているので、置き換えても失われない
  std::shared_ptr<PaintDocument> shared_doc() const { return doc_; } // 書き出し中も文書を生かす
  // PaintEnttの文書を編集し、閉じるまでクリップのコンポとフレーム位置を共有する
  bool attach(const Ref<Entity>& e);

  // ---- アニメ(タイムライン。変更はundoできる) ----
  OnionSkin onion; // 表示だけの設定
  bool set_timeline(int fps, int frames);
  LayerId animation_folder() const; // 操作の対象: 選択中のレイヤーを含むもの。無ければ唯一のアニメーションフォルダー。それも無ければ0
  bool add_animation_folder();      // タイムラインが無ければ作る
  bool add_cel();                   // 現在のフレームに新しいセルを作る
  bool expose_cel(LayerId folder, LayerId cel);
  bool erase_exposure(LayerId folder);
  bool move_exposure(LayerId folder, int from, int to);
  bool set_frame(int frame); // 操作中は変えられない
  bool step_frame(int dir) { return doc_ && set_frame(doc_->frame() + dir); }
  bool playing() const { return playing_; }
  bool toggle_play(); // タイムラインが無ければfalse
  void stop() { playing_ = false; }

  // ---- レイヤー(undoできる)。対象はアクティブレイヤー ----
  LayerId active_layer() const; // 文書にレイヤーがあれば常に有効なid。無ければ0
  void set_active_layer(LayerId id) { prev_layer_ = std::exchange(layer_, id); }
  bool edit_mask = false;                             // trueでマスクがあれば、描画/塗りつぶし/消去はマスクに行う
  bool editing_mask() const;                          // 実際にマスクが編集対象か
  bool add_layer(LayerKind kind = LayerKind::Raster); // 上に追加して選ぶ
  bool remove_layer();
  bool duplicate_layer();
  bool merge_down();
  bool move_layer(LayerId parent, int index);                    // PaintDocument::move_layerと同じ指定
  bool shift_layer(int dir);                                     // 同じフォルダー内で上(+1)か下(-1)へ
  bool move_layer_to(LayerId id, LayerId target, DropZone zone); // idをtargetの上/中(一番上)/下へ移して選ぶ
  bool set_layer_props(LayerId id, const LayerProps& p);
  bool add_mask();
  bool remove_mask();
  bool apply_mask();

  // ---- 画像と色調補正(editor_image.cpp) ----
  static constexpr int kChannelRGB = 7, kChannelAlpha = 8;
  int channel_view = kChannelRGB;                                    // 表示するチャンネル(表示だけの状態)。R=1,G=2,B=4の組み合わせか、アルファだけ
  std::string image_source;                                          // 画像を開いて作った文書の元ファイル。上書きの確認に使う
  bool open_image(const std::string& path);                          // 画像1枚を背景レイヤーにした新しい文書(保存先は未定)
  bool place_image(const std::string& path);                         // 画像を新しいレイヤーとして中央に置く。大きければ収まるように縮める(undoできる)
  bool export_image(const std::string& path, int jpeg_quality = 92); // 表示中の絵を下描き抜きで書き出す
  bool pristine() const;                                             // 何も描いていない新規文書(画像を開いても失うものが無い)
  bool add_adjustment(AdjustType type);                              // 選択中レイヤーの上に色調補正レイヤーを追加して選ぶ
  bool resize_canvas(int w, int h, int ox, int oy);
  bool resize_image(int w, int h, PaintDocument::Resample r = PaintDocument::Resample::Auto);
  bool crop_to_selection(); // 選択範囲を囲む矩形に切り抜く
  bool commit_crop();       // 切り抜きツールの枠で切り抜く。枠が無ければfalse
  bool cancel_crop();

  // ---- 選択範囲と編集(undoできる) ----
  SelectOp select_op = SelectOp::Replace; // 選択系ツールで次に押した時の組み合わせ方
  bool select_all();
  bool deselect();
  bool invert_selection();
  bool clear();            // 消去
  bool fill();             // 選択範囲(無ければレイヤー全体)を描画色で塗る(透明色なら消去)
  bool begin_transform();  // 変形ツールに切り替えて始める。確定/中止で元のツールに戻る
  bool commit_transform(); // 変形中でなければfalse
  bool cancel_transform();

  // ---- ブラシと色 ----
  BrushPreset* preset();          // 使用中ツールの選択サブツール。ブラシを使わないツールならnullptr
  BrushSettings brush_settings(); // preset()の現在値に描画色を反映したもの(透明色なら消しゴムになる)
  bool step_brush_size(int dir);  // dir>0で大きく。ブラシを使わないツールならfalse
  bool step_brush_opacity(int dir);
  Vec4b color() const { return color_slot == PaintColorSlot::Sub ? sub_color : main_color; } // 透明色の時はメインカラー
  void set_color(const Vec4b& c);                                                            // 選択中の色を変える。透明色の時はメインカラーに入れてメインを選ぶ
  void swap_color();                                                                         // X: メイン⇔サブ(透明色からはメインへ)
  void toggle_transparent();                                                                 // C: 透明色⇔直前の色

  // ---- 入力 ----
  bool pointer(const PenEvent& e); // sampleはキャンバス座標。Downで操作を開始できなければfalse
  void tick(float dt) {            // 毎フレーム呼ぶ
    sync_transform();
    tools.tick(dt);
    tick_anim(dt);
  }
  void cancel() { finish(false); } // 操作中のドラッグ/ストロークを破棄する(Esc)

private:
  void set_document(std::shared_ptr<PaintDocument> d);
  void tick_anim(float dt);
  void sync_link();                          // クリップのコンポと現在のフレームを合わせる
  void follow_cel();                         // フレームやセル指定が変わったら、表示中のセルを編集レイヤーにする
  bool can_edit(bool brush) const;           // 編集レイヤーが現在のフレームで描けるか。描けなければ理由を知らせる
  bool edit_canvas();                        // 大きさを変える前に、途中の操作を終える
  bool commit(std::unique_ptr<PaintEdit> e); // 共通の履歴へ積む。nullptrならfalse
  void finish(bool apply);                   // 操作を終える
  void sync_transform();                     // 別のツールに持ち替えたら変形を確定し、変形が終わったら元のツールに戻す

  std::shared_ptr<PaintDocument> doc_;
  Ref<Entity> link_;           // PaintEntt
  int linked_comp_frame_ = -1; // 最後に合わせたコンポのフレーム
  bool playing_          = false;
  float play_time_       = 0;
  int followed_frame_    = -1;
  PaintTimeline followed_;
  LayerId layer_ = 0, prev_layer_ = 0;              // 選んでいたレイヤーが無くなったら、その前のレイヤーに戻る
  std::string return_tool_;                         // 変形が終わったら戻るツール
  PaintColorSlot prev_slot_ = PaintColorSlot::Main; // 透明色にする前の色
  bool pen_eraser_          = false;                // ペンの消しゴム側で一時切替中
};

PaintEditorState& paint_editor(); // GUIとコマンドが共有するインスタンス

} // namespace mu
