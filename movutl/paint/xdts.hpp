#pragma once

#include <memory>
#include <string>

namespace mu {

class PaintDocument;
class PaintEdit;

// XDTS(デジタルタイムシート交換形式)。アニメーションフォルダーを列(下のレイヤーから)、セル名をセル番号にする
bool export_xdts(const PaintDocument& d, const std::string& path);
// 同じ名前のフォルダーとセルを使い(無ければ作る)、読んだ列のセル指定と尺を置き換える。1回分のundoを返す。失敗や変化なしはnullptrでerrorに理由
std::unique_ptr<PaintEdit> import_xdts(PaintDocument& d, const std::string& path, std::string* error = nullptr);

} // namespace mu
