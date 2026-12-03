#pragma once

#include <limits>
#include <memory>
#include <movutl/paint/paint_camera.hpp>
#include <movutl/paint/paint_layer.hpp>
#include <nlohmann/json_fwd.hpp>
#include <string>
#include <vector>

namespace mu {

// 空セル(何も表示しないセル指定)。レイヤーのidには使われない
constexpr LayerId kEmptyCel = std::numeric_limits<LayerId>::max();

// セル指定: startフレームから次の指定の直前まで、アニメーションフォルダー直下のcelを表示する
struct CelExposure {
  int start                                 = 0;
  LayerId cel                               = 0;
  bool operator==(const CelExposure&) const = default;
};

// アニメーションフォルダー1つ分のセル指定。startの昇順で重複なし
struct CelTrack {
  LayerId folder = 0;
  std::vector<CelExposure> exposures;
  int index_at(int frame) const;   // frameで効いている指定の添字。最初の指定より前は-1
  LayerId cel_at(int frame) const; // 表示するセル。指定が無ければ0
  bool operator==(const CelTrack&) const = default;
};

// 音声ファイルのトラック。startは音声の先頭を置くフレーム
struct AudioTrack {
  std::string path; // 絶対パス(.mupには文書のフォルダーからの相対パスで保存する)
  int start                                = 0;
  float volume                             = 1.0f;
  bool operator==(const AudioTrack&) const = default;
};

// アニメーションのタイムライン。フレームは0始まり
struct PaintTimeline {
  static constexpr int kMaxFps    = 240;
  static constexpr int kMaxFrames = 10000;

  int fps         = 24;
  int frame_count = 24;
  std::vector<CelTrack> tracks;
  std::vector<AudioTrack> audio;
  std::optional<PaintCamera> camera; // 2Dカメラ。無ければキャンバス全体を映す

  const CelTrack* track(LayerId folder) const; // 指定が1つも無ければnullptr
  LayerId cel_at(LayerId folder, int frame) const;
  void set_exposure(LayerId folder, int frame, LayerId cel); // cel=0で指定を削除
  bool operator==(const PaintTimeline&) const = default;
};

// オニオンスキン(前後のセルを色を付けて薄く重ねる)。表示専用で、書き出しやpick()には含めない
struct OnionSkin {
  bool enabled = false;
  int before = 1, after = 1; // セルの枚数
  Vec4b before_color{60, 90, 255, 255};
  Vec4b after_color{30, 180, 60, 255};
  float opacity                           = 0.5f; // 隣のセルの濃さ。離れるほど薄くなる
  bool operator==(const OnionSkin&) const = default;
};

struct OnionCel {
  LayerId cel;
  Vec4b color;
  float opacity;
};
// 重ねる順(遠い方が先)。現在のセルと同じものは含めない
std::vector<OnionCel> onion_cels(const CelTrack& t, int frame, const OnionSkin& o);

// ライトテーブル(他のセルや参考画像を下に敷く)の1枚。表示専用で、保存や書き出し、pick()には含めない
struct LightItem {
  LayerId cel = 0;                           // 0なら参考画像
  std::shared_ptr<const PixelBuffer8> image; // 参考画像(文書の大きさに配置済み)
  std::string name;
  bool visible                            = true;
  float opacity                           = 0.5f;
  bool tint                               = false; // 黒をcolorに置き換える
  Vec4b color                             = Vec4b(60, 90, 255, 255);
  bool operator==(const LightItem&) const = default;
};
// 参考画像をw x hの中央に置く(はみ出す大きさは縮小する)
std::shared_ptr<const PixelBuffer8> place_light_image(const PixelBuffer8& src, int w, int h);
// itemsを順にdstへ重ねる。layers[i]はitems[i].celのレイヤー(参考画像や削除済みはnullptr)
void composite_light_table(const std::vector<LightItem>& items, const std::vector<const PaintLayer*>& layers, const TileArea& a, Vec4b* dst);

// .mupのtimelineのうちカメラと音声。mupは保存先(音声の相対パスの基準)
void timeline_extras_to_json(nlohmann::json& j, const PaintTimeline& t, const std::string& mup);
void timeline_extras_from_json(const nlohmann::json& j, PaintTimeline& t, const std::string& mup); // 型が違う値は例外

// startはクリップ先頭のペイントのフレーム。範囲外は端で止める(ループしない)
int paint_frame_from_comp(int elapsed, double comp_fps, int start, const PaintTimeline& t);
int comp_elapsed_from_paint(int frame, double comp_fps, int start, const PaintTimeline& t);

} // namespace mu
