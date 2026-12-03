#pragma once

#include <functional>
#include <memory>
#include <movutl/asset/audio.hpp>
#include <movutl/asset/composition.hpp>
#include <movutl/gui/gui.hpp>
#include <movutl/paint/paint_timeline.hpp>

namespace mu {

class PaintEditorState;

Ref<UIPanel> make_cel_timeline_panel(); // ウィンドウid cel_timeline
Ref<UIPanel> make_anim_cel_panel();     // ウィンドウid anim_cel(ライトテーブル)

// 編集中の文書のタイムラインをfnで書き換える(undoできる)。変化が無いか操作中はfalse
bool edit_paint_timeline(PaintEditorState& st, const char* name, const std::function<void(PaintTimeline&)>& fn);

// タイムラインの音声だけを持つコンポ(再生、波形、書き出し用)。clips[i]はaudio[i]で、読めなくてもnullにはならない
struct PaintAudio {
  Ref<Composition> comp;
  std::vector<Ref<AudioEntt>> clips;
};
std::shared_ptr<PaintAudio> make_paint_audio(const PaintTimeline& t);
const PaintAudio& paint_audio(const PaintTimeline& t); // 内容が変わるまで使い回す。GUIスレッドから呼ぶ

// 2Dカメラをキャンバス上で操作する状態
bool& paint_camera_editing();
// カメラ枠を描き、操作中はドラッグを処理する。キャンバスの当たり判定の直後に呼ぶ
void draw_paint_camera(PaintEditorState& st, ImDrawList* dl, bool hovered);

} // namespace mu
