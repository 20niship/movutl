#pragma once

#include <memory>
#include <movutl/gui/export_window.hpp>

namespace mu {

class PaintDocument;

// ペイントのタイムラインを書き出す(下描きを除き、2Dカメラと音声を反映)。透明が使えない形式は白地にする
ExportSource make_paint_export_source(std::shared_ptr<PaintDocument> d, bool keep_alpha);
// ファイルメニューのアニメ書き出し。open_pathはパス入力ポップアップを開く
void draw_paint_anim_menu(void (*open_path)(void (*on_confirm)(const char*)));

} // namespace mu
