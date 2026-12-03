#pragma once

#include <array>
#include <atomic>
#include <functional>
#include <memory>
#include <movutl/paint/paint_edit.hpp>
#include <movutl/paint/paint_layer.hpp>
#include <movutl/paint/paint_timeline.hpp>
#include <movutl/paint/stroke.hpp>
#include <mutex>
#include <string>
#include <vector>

namespace mu {

// レイヤーの位置。indexはparentのchildren内(0が一番下)
struct LayerPos {
  LayerId parent = kRootLayer;
  int index      = 0;
};
// 一覧表示の1行
struct LayerRow {
  LayerId id;
  int depth; // rootの直下が0
};

// 塗りつぶし・自動選択が色を調べる対象
enum class LayerRef {
  Current,   // 編集レイヤー
  Reference, // 参照レイヤー(無ければ編集レイヤー)
  All,       // 表示中の全レイヤー(下描きを除く)
};
struct RegionOptions : FloodOptions {
  LayerRef refer = LayerRef::Current;
};
struct FillOptions : RegionOptions {
  float opacity = 1.0f;
};

// 変形。変形元の矩形の中心cについて p' = c + (dx,dy) + R(angle) * S(sx,sy) * (p - c)
struct PaintTransform {
  float dx = 0, dy = 0;
  float sx = 1, sy = 1;                             // 負で反転
  float angle                                  = 0; // ラジアン、時計回りが正
  bool operator==(const PaintTransform&) const = default;
};

// 静止画のペイント文書(Compositionとは独立)。レイヤーのツリー + 選択範囲 + ストローク/塗りつぶし/変形 + 合成 + 保存
// 変更する操作はPaintEditを返す(不正・変化なし・busy()中はnullptr)。undoしたい場合はapp/paint_commandsのpush_paint_edit()で共通の履歴へ積む
class PaintDocument {
public:
  PaintDocument(int w, int h);
  ~PaintDocument();
  PaintDocument(const PaintDocument&)            = delete; // PaintEditがアドレスを参照するのでコピー/ムーブ不可
  PaintDocument& operator=(const PaintDocument&) = delete;

  int width() const { return w_; }
  int height() const { return h_; }

  // ---- レイヤー ----
  PaintLayer root; // 一番外側のフォルダー(id 0)。直接書き換えた場合はmark_changed()を呼ぶ

  // ポインタはレイヤーの追加/削除/移動(undo/redoを含む)で無効になるので、保持せずidから引き直す
  PaintLayer* find(LayerId id); // kRootLayerはroot。無ければnullptr
  const PaintLayer* find(LayerId id) const;
  std::optional<LayerPos> locate(LayerId id) const; // rootと無いidはnullopt
  std::vector<LayerRow> rows() const;               // 一覧の表示順(上から。フォルダーの次にその中身)
  LayerId top_raster() const;                       // 一覧で一番上のラスター。無ければ一番上のレイヤー、レイヤーが無ければ0

  // parentの一番上へ追加する。undoしない(新規作成・読込用)。parentがフォルダーでなければ0
  LayerId add_layer(const std::string& name, LayerKind kind = LayerKind::Raster, LayerId parent = kRootLayer);

  // undoできるレイヤー操作。適用してから取り消し用のEditを返す
  std::unique_ptr<PaintEdit> insert_layer(LayerId parent, int index, const std::string& name, LayerKind kind = LayerKind::Raster); // index: 0〜children.size()
  std::unique_ptr<PaintEdit> remove_layer(LayerId id);                                                                             // rootの最後の1枚は消せない
  std::unique_ptr<PaintEdit> move_layer(LayerId id, LayerId parent, int index);                                                    // indexは抜いた後のparent内の位置
  std::unique_ptr<PaintEdit> set_layer_props(LayerId id, const LayerProps& props);                                                 // 描画中でも変えられる
  std::unique_ptr<PaintEdit> duplicate_layer(LayerId id);                                                                          // すぐ上に複製(中身のidは新規)
  // すぐ下のラスターへ結合する。上はラスターかフォルダーかクリッピングした色調補正、両方とも表示中であること。結果は下のidと属性(不透明度は焼き込んで100%)
  std::unique_ptr<PaintEdit> merge_down(LayerId id);
  bool can_merge_down(LayerId id) const; // merge_downできる構成か(busy()は見ない)
  // 画像をindexへ新しいラスターとして置く(左上がx,y。はみ出した分は捨てる)
  std::unique_ptr<PaintEdit> insert_image(LayerId parent, int index, const std::string& name, const PixelBuffer8& px, int x = 0, int y = 0);
  // 色調補正レイヤーを追加する。選択範囲があればその外を隠すマスクを持つ(無ければ全面にかかるマスク)
  std::unique_ptr<PaintEdit> insert_adjustment(LayerId parent, int index, const std::string& name, const Adjustment& a);
  // ---- 大きさの変更(全レイヤーとマスク。選択範囲は解除する) ----
  enum class Resample { Auto, Nearest, Bilinear, Bicubic };
  // 今の(x,y)を(x+ox, y+oy)へ移してw x hにする(切り抜きとキャンバスサイズ)。外に出た画素は捨てる
  std::unique_ptr<PaintEdit> resize_canvas(int w, int h, int ox, int oy, const char* name = "キャンバスサイズ");
  std::unique_ptr<PaintEdit> resize_image(int w, int h, Resample r = Resample::Auto); // 画像解像度
  std::unique_ptr<PaintEdit> add_mask(LayerId id);                                    // 選択範囲があればその外を隠すマスク、無ければ全部見えるマスク
  std::unique_ptr<PaintEdit> remove_mask(LayerId id);
  std::unique_ptr<PaintEdit> apply_mask(LayerId id); // ラスターのみ。画素に焼き込んでマスクを消す

  // ---- 選択範囲 ----
  const Selection* selection() const { return sel_.get(); }           // nullptrは選択なし(全面が対象)
  uint64_t selection_revision() const { return sel_revision_; }       // 選択範囲が変わるたびに増える(値は文書をまたいで重複しない)
  std::unique_ptr<PaintEdit> set_selection(Selection s);              // 何も選ばれていなければ解除。大きさは文書と同じであること
  std::unique_ptr<PaintEdit> select(const Selection& s, SelectOp op); // 今の選択範囲と組み合わせる
  std::unique_ptr<PaintEdit> select_all();
  std::unique_ptr<PaintEdit> deselect() { return set_selection(Selection(w_, h_)); }
  std::unique_ptr<PaintEdit> invert_selection(); // 選択なしでは何もしない
  // (x,y)と色が近い領域(自動選択)。limitはその内側に限る時に指定する
  Selection find_region(LayerId layer, int x, int y, const RegionOptions& o, const Selection* limit = nullptr) const;

  // ---- 塗りつぶし・消去(選択範囲に従う。on_mask=trueはマスクを編集し、塗る=見せる/消す=隠す) ----
  std::unique_ptr<PaintEdit> fill(LayerId layer, int x, int y, const Vec4b& color, const FillOptions& o = {}, bool erase = false, bool on_mask = false);
  std::unique_ptr<PaintEdit> clear(LayerId layer, bool on_mask = false); // 消去。選択範囲が無ければレイヤー全体
  // 選択範囲(無ければレイヤー全体)をcolorで塗る。erase=trueは透明色(消去)
  std::unique_ptr<PaintEdit> fill_all(LayerId layer, const Vec4b& color, bool erase = false, bool on_mask = false) { return paint_region("塗りつぶし", layer, sel_.get(), color, 1.0f, erase, on_mask); }

  // ---- ストローク(begin〜endの間にadd_sample()。ラスターか、on_maskならマスクを持つレイヤーだけ) ----
  bool begin_stroke(LayerId layer, const BrushSettings& s, bool on_mask = false);
  void add_sample(const PenSample& p);
  void tick(float dt);                     // ストローク中に時間を進める(エアブラシ等。ペンが止まっていても呼ぶ)
  std::unique_ptr<PaintEdit> end_stroke(); // 画素が変わらなければnullptrで、revisionも開始前に戻る
  void cancel_stroke();                    // 描画中のストロークを無かったことにする(revisionも開始前に戻る)
  bool stroking() const { return stroke_ != nullptr; }

  // 変形対象は選択範囲の画素(無ければマスクごと全体、フォルダーは中の全ラスター)。画素が無ければfalse
  bool begin_transform(LayerId layer);
  // 変形を反映して表示する。smooth=falseは操作中の速い表示(最近傍)
  void set_transform(const PaintTransform& t, bool smooth = true);
  std::unique_ptr<PaintEdit> commit_transform(); // 確定(選択範囲も一緒に変形)。変化が無ければnullptr
  void cancel_transform();
  bool transforming() const { return transform_ != nullptr; }
  PaintTransform transform() const;              // 変形中の値
  PaintRect transform_source() const;            // 変形元の矩形。変形中でなければ空
  std::array<Vec2, 4> transform_corners() const; // 変形後の枠(元の左上、右上、右下、左下の順。キャンバス座標)

  bool busy() const { return stroke_ || transform_; }
  void cancel_pending() { // 途中の操作を無かったことにする
    cancel_stroke();
    cancel_transform();
  }

  // ---- タイムライン(変更はundoできる。フレームは0始まり) ----
  const PaintTimeline* timeline() const { return timeline_ ? &*timeline_ : nullptr; }
  std::unique_ptr<PaintEdit> set_timeline(int fps, int frame_count);                      // 無ければ作る。セル指定は残る
  std::unique_ptr<PaintEdit> edit_timeline(const char* name, PaintTimeline next);         // タイムライン全体の差し替え(カメラ、音声等)
  std::unique_ptr<PaintEdit> expose_cel(LayerId folder, int frame, LayerId cel);          // celはfolderの直下
  std::unique_ptr<PaintEdit> erase_exposure(LayerId folder, int frame);                   // frameから始まる指定を消す
  std::unique_ptr<PaintEdit> move_exposure(LayerId folder, int from, int to);             // 移動先の指定は置き換える
  std::unique_ptr<PaintEdit> add_cel(LayerId folder, int frame, const std::string& name); // 新しいラスターをfolderに作って指定する
  LayerId animation_folder_of(LayerId id) const;                                          // idを含む(かid自身の)アニメーションフォルダー。無ければ0
  bool hidden_by_timeline(LayerId id) const;                                              // 現在のフレームに指定されていないセル(の中身)
  // 表示中のフレームとオニオンスキンは表示だけの状態(保存もundoもしない)
  int frame() const { return timeline_ ? std::min(frame_, timeline_->frame_count - 1) : 0; }
  void set_frame(int f);
  void set_onion(const OnionSkin& o);
  // ライトテーブル。これも表示だけの状態
  const std::vector<LightItem>& light_table() const { return light_; }
  void set_light_table(std::vector<LightItem> items);
  void show_light_table(bool show); // 再生中は隠す
  void invalidate_display() {       // 別の文書を表示した後に表示し直す
    all_dirty_      = true;
    frame_revision_ = ++last_revision_;
  }

  // 表示内容が変わるたびに増える。値は文書をまたいで重複しないので、前回と比べるだけで表示の更新を判定できる
  uint64_t revision() const { return std::max(revision_, frame_revision_); }
  uint64_t content_revision() const { return revision_; } // 保存や書き出しの内容が変わるたびに変わる
  void mark_changed() {
    const auto guard  = lock();
    all_dirty_        = true;
    pending_revision_ = 0; // 途中の操作以外の変更があるので、中止しても開始前の値へは戻せない
    bump_revision();
  }

  // 可視レイヤーを下から合成してoutへ書く(outはw x hにリサイズされる)。bgは下地色(既定は透明)。書き出しはdraft=falseにする
  void composite(PixelBuffer8& out, const Vec4b& bg = Vec4b(), bool draft = true) const { composite_frame(out, frame(), bg, draft); }
  void composite_frame(PixelBuffer8& out, int frame, const Vec4b& bg = Vec4b(), bool draft = true) const; // 描画ワーカーから呼べる
  // 表示用の差分合成。前回の呼び出し以降に変わった所だけoutを合成し直し、その矩形を返す。
  // 画素以外の変更があった場合とoutの大きさが違う場合は全面を合成して全体の矩形1つを返す。呼び出し元は1か所だけにする
  std::vector<PaintRect> composite_dirty(PixelBuffer8& out, const Vec4b& bg = Vec4b());
  Vec4b pick(int x, int y) const; // 合成結果の1画素。範囲外は透明

  // .mup形式(独自バイナリ: マジック+JSONヘッダ+未圧縮タイル)。タイムラインがあれば版3(2Dカメラか音声があれば4)、無ければ版2。版1も読める。失敗時false
  bool save(const std::string& path) const;
  static std::unique_ptr<PaintDocument> load(const std::string& path);

  std::weak_ptr<PaintDocument*> handle() const { return self_; } // PaintEdit用の生存確認つき参照

  // 文書を書き換えるのはGUIスレッドだけ。このロックは他スレッドの合成と書き換えを排他する(直接書き換える場合も取ること)
  std::unique_lock<std::recursive_mutex> lock() const { return std::unique_lock(mtx_); }

  std::string path; // 保存先。空は未保存(paint_cacheが管理する)
  bool modified() const { return revision_ != saved_revision_; }
  void mark_saved() { saved_revision_ = revision_; }

private:
  friend class SelectionEdit;
  friend class PixelEdit;
  friend class TimelineEdit;
  using SelectionPtr = std::shared_ptr<const Selection>;
  struct Transform;

  void bump_revision() { revision_ = ++last_revision_; } // 画素の変更だけ(変わったタイルはTiledImageが覚える)
  void revert_revision();                                // 画素が操作の開始前と同じになった時に呼ぶ
  TileArea tile_area(int tx, int ty, int x, int y, int w, int h, bool draft, int frame) const { return {tx, ty, x, y, w, h, draft, timeline(), frame}; }
  void composite_tile(PixelBuffer8& out, const TileArea& a, const Vec4b& bg, bool light = false) const;
  std::unique_ptr<PaintEdit> replace_canvas(const char* name, int w, int h, const std::function<TiledImage(const TiledImage&)>& f, const Vec2& scale, const Vec2& offset);
  void apply_selection(SelectionPtr s);
  TiledImage* image(LayerId id, bool mask); // 無ければnullptr
  PaintLayer make_layer(const std::string& name, LayerKind kind);
  PaintLayer* folder(LayerId id);
  // regionの範囲をcolorで塗る/消す。regionがnullptrなら全面
  std::unique_ptr<PaintEdit> paint_region(const char* name, LayerId id, const Selection* region, const Vec4b& color, float opacity, bool erase, bool on_mask);

  int w_, h_;
  bool all_dirty_ = true;
  static inline std::atomic<uint64_t> last_revision_{0}; // 文書は描画ワーカーが読み込むこともある
  uint64_t revision_         = ++last_revision_;
  uint64_t sel_revision_     = ++last_revision_;
  uint64_t pending_revision_ = 0; // 操作(ストローク/変形)開始前のrevision。0なら戻さない
  LayerId next_id_           = 1;
  SelectionPtr sel_;
  std::unique_ptr<Stroke> stroke_;
  SelectionPtr stroke_clip_; // ストロークが参照する間は保持する
  LayerId stroke_layer_ = 0;
  bool stroke_mask_ = false, stroke_lock_ = false;
  std::unique_ptr<Transform> transform_;
  std::shared_ptr<PaintDocument*> self_ = std::make_shared<PaintDocument*>(this);

  std::optional<PaintTimeline> timeline_;
  OnionSkin onion_;
  std::vector<LightItem> light_;
  bool light_shown_        = true;
  int frame_               = 0;
  uint64_t frame_revision_ = 0;
  uint64_t saved_revision_ = 0;
  mutable std::recursive_mutex mtx_;
};

} // namespace mu
