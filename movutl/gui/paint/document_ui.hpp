#pragma once
#include <movutl/asset/entity.hpp>
#include <string>

namespace mu {

// 毎フレーム、ウィンドウの外(メニューバーの後)で呼ぶ
void draw_document_dialogs();
// ペイント系ワークスペースの「イメージ」「レイヤー」メニュー(メニューバーの中で呼ぶ)
void draw_paint_menus();
// D&Dされたファイルがペイント画面で扱う画像ならtrue(新規なら開き、作業中なら配置する)
bool drop_paint_file(const std::string& path);
// PaintEnttの文書をアニメ画面で開く(フレーム位置はクリップと共有する)
bool edit_paint_entity(const Ref<Entity>& e);
// 終了してよければtrue。未保存の文書があれば確認ダイアログを出してfalseを返し、続行が選ばれたら終了し直す
bool confirm_quit();

namespace detail {
void register_document_commands(); // キャンバスの新規/開く/保存と、動画編集の新規プロジェクト
}

} // namespace mu
