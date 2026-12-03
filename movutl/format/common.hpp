#pragma once

// format/内部の共通部品。外部のファイルは信用しないので、読み取りはReader、確保はBudgetを通す

#include <cstdint>
#include <cstring>
#include <movutl/format/layered.hpp>
#include <string_view>

namespace mu::format {

constexpr int kMaxCanvas          = 16384;      // ペイント画面で開ける上限と同じ
constexpr int kMaxLayerSize       = 30000;      // レイヤー1枚の幅と高さ(PSDの上限)
constexpr int kMaxLayers          = 8000;       // フォルダーを含むレイヤー数(Photoshopの上限と同じ)
constexpr uint64_t kMaxFileBytes  = 2ull << 30; // 読み込むファイルの大きさ
constexpr uint64_t kMaxPixelBytes = 4ull << 30; // 1回の読み込みで展開する画素の合計。ponytail: 固定値。足りなければ空きメモリから決める

struct Error {
  std::string msg;
};
[[noreturn]] inline void fail(std::string msg) { throw Error{std::move(msg)}; }

inline void warn(std::vector<std::string>& list, std::string msg) {
  for(const auto& w : list)
    if(w == msg) return;
  list.push_back(std::move(msg));
}

struct Budget {
  uint64_t left = kMaxPixelBytes;
  void take(uint64_t bytes) {
    if(bytes > left) fail("画像が大きすぎます(展開する画素が上限を超えます)");
    left -= bytes;
  }
};

// 範囲を確認しながら読む。足りなければ例外
class Reader {
public:
  explicit Reader(std::string_view d) : d_(d) {}
  size_t left() const { return d_.size(); }
  std::string_view bytes(size_t n) {
    if(n > d_.size()) fail("ファイルが壊れています(データが足りません)");
    const auto r = d_.substr(0, n);
    d_.remove_prefix(n);
    return r;
  }
  Reader sub(size_t n) { return Reader(bytes(n)); }
  void skip(size_t n) { bytes(n); }
  std::string_view peek(size_t n) const { return d_.substr(0, n); }
  // ビッグエンディアン(PSD)
  uint8_t u8() { return (uint8_t)bytes(1)[0]; }
  uint16_t u16() { return (uint16_t)be(2); }
  uint32_t u32() { return be(4); }
  int16_t i16() { return (int16_t)u16(); }
  int32_t i32() { return (int32_t)u32(); }
  // リトルエンディアン(zip)
  uint16_t le16() { return (uint16_t)le(2); }
  uint32_t le32() { return le(4); }

private:
  uint32_t be(int n) {
    uint32_t v = 0;
    for(const char c : bytes(n)) v = (v << 8) | (uint8_t)c;
    return v;
  }
  uint32_t le(int n) {
    const auto b = bytes(n);
    uint32_t v   = 0;
    for(int i = n - 1; i >= 0; i--) v = (v << 8) | (uint8_t)b[i];
    return v;
  }
  std::string_view d_;
};

std::string read_file(const std::string& path);
// 一時ファイルに書いてから置き換える(失敗しても既存のファイルを壊さない)
void write_file(const std::string& path, std::string_view data);

// 合成モードの対応表。PSDの4文字キーとORAのcomposite-op
struct BlendName {
  BlendType blend;
  const char* psd;
  const char* ora;
};
inline constexpr BlendName kBlendNames[] = {
  {Blend_Alpha, "norm", "svg:src-over"}, {Blend_Add, "lddg", "svg:plus"},        {Blend_Sub, "fsub", "krita:subtract"}, {Blend_Mul, "mul ", "svg:multiply"},    {Blend_Div, "fdiv", "krita:divide"},
  {Blend_Screen, "scrn", "svg:screen"},  {Blend_Overlay, "over", "svg:overlay"}, {Blend_Darken, "dark", "svg:darken"},  {Blend_Lighten, "lite", "svg:lighten"}, {Blend_HardLight, "hLit", "svg:hard-light"},
};
inline const BlendName& blend_name(BlendType b) {
  for(const auto& n : kBlendNames)
    if(n.blend == b) return n;
  return kBlendNames[0];
}

// 読み込み先の文書を作る
std::unique_ptr<PaintDocument> new_document(int64_t w, int64_t h);
// parentの一番上にレイヤーを足す。数と深さの上限を超えたら例外
PaintLayer& add_layer(PaintDocument& d, LayerKind kind, LayerId parent, int& count);
// 通常以外の合成モードのレイヤーを含むか(通過フォルダーを通常フォルダーにすると見た目が変わる)
bool has_blended_child(const PaintLayer& folder);
// 書き込み先のタイル。新しく確保する分はbudgetから引く
PixelBuffer8& tile_at(TiledImage& img, int tx, int ty, Budget& budget);
// 中身が全部0のタイルを捨てる
void drop_empty_tiles(TiledImage& img);

// 書き出すレイヤーの属性。ファイルに残せない状態(下描き、タイムライン)は表示/クリッピングに反映する
LayerProps export_props(const PaintDocument& d, const PaintLayer& parent, const PaintLayer& L, std::vector<std::string>& warnings);
// 書き出す画素。rはキャンバス内の矩形で、何も無ければ空。フォルダーは中身(マスク適用後)を1枚にする
PixelBuffer8 layer_pixels(const PaintDocument& d, const PaintLayer& L, PaintRect& r);

LayeredImport import_psd(std::string_view data);
LayeredImport import_ora(std::string_view data);
std::string export_psd(const PaintDocument& d, std::vector<std::string>& warnings);
std::string export_ora(const PaintDocument& d, std::vector<std::string>& warnings);

} // namespace mu::format
