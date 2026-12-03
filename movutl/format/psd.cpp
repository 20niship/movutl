// PSD(8bit RGB)の読み書き。仕様: Adobe Photoshop File Formats Specification

#include <algorithm>
#include <array>
#include <cmath>
#include <movutl/core/text_encoding.hpp>
#include <movutl/format/common.hpp>
#include <movutl/raster/blend.hpp>
#include <optional>

namespace mu::format {
namespace {

constexpr int T = TiledImage::kTile;

// レイヤーの区切り(追加情報lsct)
enum Section { SectionNone = 0, SectionOpen = 1, SectionClosed = 2, SectionEnd = 3 };

// チャンネルのid。0〜2はRGB
constexpr int kChAlpha = -1;
constexpr int kChMask  = -2;

struct Rect {
  int32_t top = 0, left = 0, bottom = 0, right = 0;
  int w() const { return right - left; }
  int h() const { return bottom - top; }
};

Rect read_rect(Reader& r) {
  Rect rc;
  rc.top                   = r.i32();
  rc.left                  = r.i32();
  rc.bottom                = r.i32();
  rc.right                 = r.i32();
  constexpr int32_t kLimit = 1 << 24; // 引き算が溢れない範囲
  for(const int32_t v : {rc.top, rc.left, rc.bottom, rc.right})
    if(v < -kLimit || v > kLimit) fail("PSD: レイヤーの位置が不正です");
  if(rc.w() < 0 || rc.h() < 0 || rc.w() > kMaxLayerSize || rc.h() > kMaxLayerSize) fail("PSD: レイヤーの大きさが不正です");
  return rc;
}

// ---- 文字コード ----
std::string utf16be_to_utf8(Reader& r, size_t n) {
  std::string out;
  for(size_t i = 0; i < n; i++) {
    uint32_t c = r.u16();
    if(c >= 0xD800 && c < 0xDC00 && i + 1 < n) {
      const uint32_t lo = r.u16();
      i++;
      c = lo >= 0xDC00 && lo < 0xE000 ? 0x10000 + ((c - 0xD800) << 10) + (lo - 0xDC00) : 0xFFFD;
    } else if(c >= 0xD800 && c < 0xE000) {
      c = 0xFFFD;
    }
    if(c == 0) continue; // 終端
    if(c < 0x80) {
      out += (char)c;
    } else {
      const int len = c < 0x800 ? 2 : c < 0x10000 ? 3 : 4;
      out += (char)(((0xF00 >> len) & 0xFF) | (c >> (6 * (len - 1))));
      for(int k = len - 2; k >= 0; k--) out += (char)(0x80 | ((c >> (6 * k)) & 0x3F));
    }
  }
  return out;
}

std::u16string utf8_to_utf16(const std::string& s) {
  std::u16string out;
  for(size_t i = 0; i < s.size();) {
    const uint8_t c = s[i];
    const int len   = c < 0x80 ? 1 : (c >> 5) == 0x6 ? 2 : (c >> 4) == 0xE ? 3 : (c >> 3) == 0x1E ? 4 : 0;
    uint32_t cp     = len == 1 ? c : len ? c & (0x7F >> len) : 0xFFFD;
    int k           = 1;
    for(; k < len && i + k < s.size() && ((uint8_t)s[i + k] >> 6) == 0x2; k++) cp = (cp << 6) | (s[i + k] & 0x3F);
    if(len && k < len) cp = 0xFFFD;
    i += k;
    if(cp >= 0x10000) {
      out += (char16_t)(0xD800 + ((cp - 0x10000) >> 10));
      out += (char16_t)(0xDC00 + ((cp - 0x10000) & 0x3FF));
    } else {
      out += (char16_t)cp;
    }
  }
  return out;
}

// ---- 圧縮(PackBits) ----
void unpack_row(std::string_view in, uint8_t* out, int w) {
  Reader r(in);
  int n = 0;
  while(n < w) {
    const int h = (int8_t)r.u8();
    if(h == -128) continue;
    const int len = h >= 0 ? h + 1 : 1 - h;
    if(len > w - n) fail("PSD: 圧縮データが壊れています");
    if(h >= 0)
      std::memcpy(out + n, r.bytes(len).data(), len);
    else
      std::memset(out + n, r.u8(), len);
    n += len;
  }
}

void pack_row(const uint8_t* in, int w, std::string& out) {
  for(int i = 0; i < w;) {
    int run = 1;
    while(i + run < w && run < 128 && in[i + run] == in[i]) run++;
    if(run >= 2) {
      out += (char)(1 - run);
      out += (char)in[i];
      i += run;
      continue;
    }
    // 同じ値が3つ続く所の手前までをそのまま書く
    int len = 1;
    while(i + len < w && len < 128 && !(i + len + 2 < w && in[i + len] == in[i + len + 1] && in[i + len] == in[i + len + 2])) len++;
    out += (char)(len - 1);
    out.append((const char*)in + i, len);
    i += len;
  }
}

// 圧縮された面(w x h)を行ごとに取り出す。fn(y, row)はkeep(y)がtrueの行だけ呼ぶ
class Plane {
public:
  // dataは圧縮形式から始まる1チャンネル分
  Plane(Reader data, int w, int h) : w_(w) {
    if(w == 0 || h == 0) return;
    const uint16_t compression = data.u16();
    if(compression == 0) {
      for(int y = 0; y < h; y++) rows_.push_back(data.bytes(w));
    } else if(compression == 1) {
      Reader counts = data.sub((size_t)h * 2);
      for(int y = 0; y < h; y++) rows_.push_back(data.bytes(counts.u16()));
      rle_ = true;
    } else {
      fail("PSD: 対応していない圧縮形式です(無圧縮とRLEのみ)");
    }
  }
  // 展開済みでない行の列から作る(統合画像用)
  Plane(std::vector<std::string_view> rows, int w, bool rle) : rows_(std::move(rows)), w_(w), rle_(rle) {}
  const uint8_t* row(int y, std::vector<uint8_t>& buf) const {
    if(!rle_) return (const uint8_t*)rows_[y].data();
    buf.resize(w_);
    unpack_row(rows_[y], buf.data(), w_);
    return buf.data();
  }

private:
  std::vector<std::string_view> rows_;
  int w_    = 0;
  bool rle_ = false;
};

// レイヤーの画素。chはRGBA(アルファが無ければ不透明)。キャンバスの外は捨てる
void place_pixels(TiledImage& img, const Rect& rc, const Plane* const rgb[3], const Plane* alpha, Budget& budget) {
  const int x0 = std::max<int>(rc.left, 0), x1 = std::min<int>(rc.right, img.width());
  const int y0 = std::max<int>(rc.top, 0), y1 = std::min<int>(rc.bottom, img.height());
  if(x0 >= x1 || y0 >= y1) return;
  std::array<std::vector<uint8_t>, 4> buf;
  for(int y = y0; y < y1; y++) {
    const uint8_t* a = alpha ? alpha->row(y - rc.top, buf[3]) : nullptr;
    const uint8_t* c[3];
    for(int i = 0; i < 3; i++) c[i] = rgb[i]->row(y - rc.top, buf[i]);
    for(int x = x0; x < x1;) {
      const int tx = x / T, end = std::min(x1, (tx + 1) * T);
      // 透明なだけの所はタイルを持たない(透明な画素の色は捨てる)
      if(!a || std::any_of(a + (x - rc.left), a + (end - rc.left), [](uint8_t v) { return v != 0; })) {
        PixelBuffer8& tile = tile_at(img, tx, y / T, budget);
        for(int px = x; px < end; px++) {
          const int i         = px - rc.left;
          const uint8_t value = a ? a[i] : 255;
          if(value) tile(px % T, y % T) = Vec4b{c[0][i], c[1][i], c[2][i], value};
        }
      }
      x = end;
    }
  }
}

// ---- 読み込み ----
struct Mask {
  Rect rc;
  uint8_t def   = 255; // 矩形の外の値(255が見える)
  uint8_t flags = 0;
};

struct Record {
  Rect rc;
  std::vector<std::pair<int, uint32_t>> channels; // idと長さ
  std::string blend;
  uint8_t opacity = 255, clipping = 0, flags = 0, fill = 255;
  std::optional<Mask> mask;
  std::string name;
  int section = SectionNone;
  std::string section_blend;
  bool lock       = false;
  bool adjustment = false;
};

// 追加情報のキー
bool one_of(std::string_view key, std::initializer_list<const char*> list) {
  return std::any_of(list.begin(), list.end(), [&](const char* k) { return key == k; });
}

Record read_record(Reader& r, std::vector<std::string>& warnings) {
  Record L;
  L.rc         = read_rect(r);
  const int nc = r.u16();
  if(nc > 60) fail("PSD: チャンネル数が不正です");
  for(int i = 0; i < nc; i++) {
    const int id = r.i16();
    L.channels.emplace_back(id, r.u32());
  }
  if(r.bytes(4) != "8BIM") fail("PSD: レイヤー情報が壊れています");
  L.blend    = r.bytes(4);
  L.opacity  = r.u8();
  L.clipping = r.u8();
  L.flags    = r.u8();
  r.skip(1);
  Reader extra = r.sub(r.u32());
  Reader mask  = extra.sub(extra.u32());
  if(mask.left() >= 18) {
    Mask m;
    m.rc    = read_rect(mask);
    m.def   = mask.u8();
    m.flags = mask.u8();
    L.mask  = m;
  }
  extra.skip(extra.u32()); // 合成範囲(Blend If)
  const size_t len = extra.u8();
  L.name           = to_utf8_guess(std::string(extra.bytes(len))); // luniが無い古いファイルはShift_JISのことがある
  extra.skip(std::min(extra.left(), (4 - (len + 1) % 4) % 4));
  while(extra.left() >= 12) {
    const auto sig = extra.peek(4);
    if(sig != "8BIM" && sig != "8B64") {
      extra.skip(1); // 長さに含まれない詰め物
      continue;
    }
    extra.skip(4);
    const std::string key(extra.bytes(4));
    Reader d     = extra.sub(extra.u32());
    const auto n = d.left();
    if(key == "luni") {
      const uint32_t count = d.u32();
      if(count > d.left() / 2) fail("PSD: レイヤー名が壊れています");
      L.name = utf16be_to_utf8(d, count);
    } else if(key == "lsct" || key == "lsdk") {
      L.section = (int)std::min<uint32_t>(d.u32(), 4);
      if(n >= 12) {
        d.skip(4);
        L.section_blend = d.bytes(4);
      }
    } else if(key == "lspf") {
      L.lock |= (d.u32() & 1) != 0;
    } else if(key == "iOpa") {
      L.fill = d.u8();
    } else if(key == "TySh" || key == "tySh") {
      warn(warnings, "テキストレイヤーは画像になります");
    } else if(one_of(key, {"SoLd", "SoLE", "PlLd"})) {
      warn(warnings, "スマートオブジェクトは画像になります");
    } else if(one_of(key, {"lrFX", "lfx2", "lmfx"})) {
      warn(warnings, "レイヤー効果は反映されません");
    } else if(one_of(key, {"vmsk", "vsms"})) {
      warn(warnings, "ベクトルマスクは編集できません");
    } else if(one_of(key, {"SoCo", "GdFl", "PtFl"})) {
      warn(warnings, "塗りつぶしレイヤーは内容が失われることがあります");
    } else if(one_of(key, {"levl", "curv", "brit", "blnc", "hue ", "hue2", "mixr", "clrL", "nvrt", "post", "thrs", "grdm", "selc", "expA", "vibA", "blwh", "phfl"})) {
      L.adjustment = true;
    }
  }
  return L;
}

BlendType blend_from_psd(const std::string& key, const std::string& name, std::vector<std::string>& warnings) {
  for(const auto& b : kBlendNames)
    if(key == b.psd) return b.blend;
  warn(warnings, "対応していない合成モードは通常になります: " + name);
  return Blend_Alpha;
}

void apply_record(PaintLayer& L, const Record& r, const std::string& blend, std::vector<std::string>& warnings) {
  L.name       = r.name;
  L.visible    = !(r.flags & 2);
  L.opacity    = r.opacity / 255.0f * (r.fill / 255.0f);
  L.clipping   = r.clipping != 0;
  L.lock_alpha = !L.is_folder() && (r.lock || (r.flags & 1));
  if(blend == "pass") {
    if(has_blended_child(L)) warn(warnings, "通過(パススルー)のフォルダーは通常の合成になります: " + r.name);
    L.blend = Blend_Alpha;
  } else {
    L.blend = blend_from_psd(blend, r.name, warnings);
  }
}

void read_mask(PaintLayer& L, const Record& r, Reader data, int w, int h, Budget& budget) {
  const Mask& m = *r.mask;
  L.mask.emplace(w, h);
  L.mask_enabled           = !(m.flags & 2);
  const uint8_t hide_other = 255 - m.def;
  if(hide_other) {
    for(int ty = 0; ty * T < h; ty++)
      for(int tx = 0; tx * T < w; tx++) tile_at(*L.mask, tx, ty, budget).fill(Vec4b{0, 0, 0, hide_other});
  }
  // flagsのbit0は、位置がレイヤーからの相対であることを表す
  Rect rc = m.rc;
  if(m.flags & 1) rc = {rc.top + r.rc.top, rc.left + r.rc.left, rc.bottom + r.rc.top, rc.right + r.rc.left};
  const Plane plane(data, rc.w(), rc.h());
  std::vector<uint8_t> buf;
  const int x0 = std::max<int>(rc.left, 0), x1 = std::min<int>(rc.right, w);
  for(int y = std::max<int>(rc.top, 0); x0 < x1 && y < std::min<int>(rc.bottom, h); y++) {
    const uint8_t* row = plane.row(y - rc.top, buf);
    for(int x = x0; x < x1;) {
      const int tx = x / T, end = std::min(x1, (tx + 1) * T);
      const bool needed = hide_other || std::any_of(row + (x - rc.left), row + (end - rc.left), [](uint8_t v) { return v != 255; });
      if(needed) {
        PixelBuffer8& tile = tile_at(*L.mask, tx, y / T, budget);
        for(int px = x; px < end; px++) tile(px % T, y % T)[3] = 255 - row[px - rc.left];
      }
      x = end;
    }
  }
  drop_empty_tiles(*L.mask);
}

// レイヤーの無いPSD(統合画像だけ)
void read_flat(Reader r, PaintDocument& doc, int channels, std::vector<std::string>& warnings) {
  const int w = doc.width(), h = doc.height();
  const uint16_t compression = r.u16();
  if(compression > 1) fail("PSD: 対応していない圧縮形式です(無圧縮とRLEのみ)");
  Reader counts = compression == 1 ? r.sub((size_t)channels * h * 2) : Reader(std::string_view());
  std::vector<Plane> planes;
  for(int c = 0; c < 3; c++) {
    std::vector<std::string_view> rows;
    for(int y = 0; y < h; y++) rows.push_back(r.bytes(compression == 1 ? counts.u16() : w));
    planes.emplace_back(std::move(rows), w, compression == 1);
  }
  if(channels > 3) warn(warnings, "アルファチャンネルは読み込みません");
  Budget budget;
  int count     = 0;
  PaintLayer& L = add_layer(doc, LayerKind::Raster, kRootLayer, count);
  L.name        = "背景";
  const Plane* rgb[3]{&planes[0], &planes[1], &planes[2]};
  place_pixels(L.img, {0, 0, h, w}, rgb, nullptr, budget);
}

} // namespace

LayeredImport import_psd(std::string_view data) {
  LayeredImport out;
  Reader r(data);
  if(r.left() < 26 || r.bytes(4) != "8BPS") fail("PSDファイルではありません");
  const uint16_t version = r.u16();
  if(version == 2) fail("PSB(大きなドキュメント形式)には対応していません");
  if(version != 1) fail("PSD: 対応していない版です");
  r.skip(6);
  const int channels = r.u16();
  const uint32_t h = r.u32(), w = r.u32();
  const int depth = r.u16(), mode = r.u16();
  if(depth != 8) fail("PSD: " + std::to_string(depth) + "bit/チャンネルには対応していません(8bit RGBのみ)");
  if(mode != 3) {
    const char* names[] = {"モノクロ2階調", "グレースケール", "インデックス", "RGB", "CMYK", "不明", "不明", "マルチチャンネル", "ダブルトーン", "Lab"};
    fail(std::string("PSD: ") + (mode >= 0 && mode < 10 ? names[mode] : "不明な") + "カラーには対応していません(8bit RGBのみ)");
  }
  if(channels < 3 || channels > 56) fail("PSD: チャンネル数が不正です");
  out.doc            = new_document(w, h);
  PaintDocument& doc = *out.doc;
  r.skip(r.u32()); // カラーモードデータ
  r.skip(r.u32()); // 画像リソース
  Reader section = r.sub(r.u32());
  Reader info    = section.left() >= 4 ? section.sub(section.u32()) : Reader(std::string_view());
  const int n    = info.left() >= 2 ? std::abs((int)info.i16()) : 0; // 負は統合画像が透明部分を持つ印
  if(n == 0) {
    read_flat(r, doc, channels, out.warnings);
    return out;
  }
  if(n > kMaxLayers) fail("レイヤーが多すぎます");
  std::vector<Record> records;
  for(int i = 0; i < n; i++) records.push_back(read_record(info, out.warnings));

  Budget budget;
  int count = 0;
  std::vector<LayerId> folders; // 開いているフォルダー
  for(const Record& rec : records) {
    // 画素はレコードと同じ順に並ぶ
    std::array<std::optional<Reader>, 5> ch; // R,G,B,アルファ,マスク
    for(const auto& [id, len] : rec.channels) {
      Reader d = info.sub(len);
      if(id >= 0 && id < 3)
        ch[id] = d;
      else if(id == kChAlpha)
        ch[3] = d;
      else if(id == kChMask)
        ch[4] = d;
    }
    const LayerId parent = folders.empty() ? kRootLayer : folders.back();
    if(rec.section == SectionEnd) { // フォルダーの下端。属性は上端のレコードが持つ
      folders.push_back(add_layer(doc, LayerKind::Folder, parent, count).id);
      continue;
    }
    PaintLayer* L = nullptr;
    if(rec.section == SectionOpen || rec.section == SectionClosed) {
      if(folders.empty()) fail("PSD: フォルダーの構成が壊れています");
      L = doc.find(folders.back());
      folders.pop_back();
      apply_record(*L, rec, rec.section_blend.empty() ? rec.blend : rec.section_blend, out.warnings);
    } else if(rec.adjustment) {
      warn(out.warnings, "調整レイヤーは読み込めません: " + rec.name);
      continue;
    } else {
      L = &add_layer(doc, LayerKind::Raster, parent, count);
      apply_record(*L, rec, rec.blend, out.warnings);
      const Rect& rc = rec.rc;
      if(rc.w() && rc.h()) {
        if(!ch[0] || !ch[1] || !ch[2]) fail("PSD: レイヤーの色チャンネルがありません");
        const Plane red(*ch[0], rc.w(), rc.h()), green(*ch[1], rc.w(), rc.h()), blue(*ch[2], rc.w(), rc.h());
        std::optional<Plane> alpha;
        if(ch[3]) alpha.emplace(*ch[3], rc.w(), rc.h());
        const Plane* rgb[3]{&red, &green, &blue};
        place_pixels(L->img, rc, rgb, alpha ? &*alpha : nullptr, budget);
        if(rc.left < 0 || rc.top < 0 || rc.right > (int)w || rc.bottom > (int)h) warn(out.warnings, "キャンバスの外の画素は読み込みません");
      }
    }
    if(rec.mask && ch[4]) read_mask(*L, rec, *ch[4], (int)w, (int)h, budget);
  }
  if(!folders.empty()) fail("PSD: フォルダーの構成が壊れています");
  return out;
}

// ---- 書き出し ----
namespace {

void put8(std::string& s, uint32_t v) { s += (char)v; }
void put16(std::string& s, uint32_t v) {
  put8(s, v >> 8);
  put8(s, v);
}
void put32(std::string& s, uint32_t v) {
  put16(s, v >> 16);
  put16(s, v);
}
// 長さを前に付けて書く
void put_block(std::string& s, const std::string& data) {
  if(data.size() > 0x7FFFFFFF) fail("PSD: ファイルが大きすぎます(PSDは2GBまで)");
  put32(s, (uint32_t)data.size());
  s += data;
}
void put_info(std::string& s, const char* key, const std::string& data) {
  s += "8BIM";
  s += key;
  put_block(s, data);
}

// RLEで圧縮した面。rows[y]を取り出すget(y)から作る。行ごとの長さの表と本体に分ける
template <class F> void pack_plane(int w, int h, const F& get, std::string& counts, std::string& body) {
  std::vector<uint8_t> row(w);
  for(int y = 0; y < h; y++) {
    get(y, row.data());
    const size_t before = body.size();
    pack_row(row.data(), w, body);
    put16(counts, (uint32_t)(body.size() - before));
  }
}
template <class F> std::string channel_data(int w, int h, const F& get) {
  std::string out, counts, body;
  if(w == 0 || h == 0) {
    put16(out, 0);
    return out;
  }
  pack_plane(w, h, get, counts, body);
  put16(out, 1);
  return out + counts + body;
}

struct Writer {
  const PaintDocument& doc;
  std::vector<std::string>& warnings;
  std::string records, data;
  int count = 0;

  void add(const LayerProps& p, int section, const PaintRect& rc, const PixelBuffer8& px, const std::optional<TiledImage>* mask) {
    if(++count > kMaxLayers) fail("レイヤーが多すぎます");
    std::vector<std::pair<int, std::string>> channels;
    for(const int id : {kChAlpha, 0, 1, 2}) {
      const int c = id == kChAlpha ? 3 : id;
      channels.emplace_back(id, channel_data(rc.w, rc.h, [&](int y, uint8_t* row) {
                              for(int x = 0; x < rc.w; x++) row[x] = px(x, y)[c];
                            }));
    }
    std::string mask_info;
    if(mask && *mask) {
      const TiledImage& m = **mask;
      const PaintRect b   = m.content_bounds(); // 隠している所
      put32(mask_info, b.y);
      put32(mask_info, b.x);
      put32(mask_info, b.y + b.h);
      put32(mask_info, b.x + b.w);
      put8(mask_info, 255); // 矩形の外は見える
      put8(mask_info, p.mask_enabled ? 0 : 2);
      put16(mask_info, 0);
      channels.emplace_back(kChMask, channel_data(b.w, b.h, [&](int y, uint8_t* row) {
                              for(int x = 0; x < b.w; x++) row[x] = 255 - m.get(b.x + x, b.y + y)[3];
                            }));
    }

    put32(records, rc.y);
    put32(records, rc.x);
    put32(records, rc.y + rc.h);
    put32(records, rc.x + rc.w);
    put16(records, (uint32_t)channels.size());
    for(const auto& [id, d] : channels) {
      put16(records, (uint16_t)id);
      put32(records, (uint32_t)d.size());
      data += d;
    }
    if(data.size() > 0x7FFFFFFF) fail("PSD: ファイルが大きすぎます(PSDは2GBまで)");
    const char* blend = blend_name(p.blend).psd;
    records += "8BIM";
    records += blend;
    put8(records, (uint32_t)std::lround(std::clamp(p.opacity, 0.0f, 1.0f) * 255));
    put8(records, p.clipping ? 1 : 0);
    put8(records, (p.lock_alpha ? 1 : 0) | (p.visible ? 0 : 2) | 8 | (section ? 16 : 0));
    put8(records, 0);

    std::string extra;
    put_block(extra, mask_info);
    put32(extra, 0); // 合成範囲
    // 古い形式の名前はASCIIだけにする(正しい名前はluni)
    std::u16string wide = utf8_to_utf16(p.name);
    std::string ascii;
    for(const char16_t c : wide)
      if(ascii.size() < 255) ascii += c < 0x80 ? (char)c : '?';
    put8(extra, (uint32_t)ascii.size());
    extra += ascii;
    extra.append((4 - (ascii.size() + 1) % 4) % 4, '\0');
    std::string uni;
    put32(uni, (uint32_t)wide.size());
    for(const char16_t c : wide) put16(uni, c);
    uni.append(uni.size() % 4, '\0');
    put_info(extra, "luni", uni);
    if(section) {
      std::string s;
      put32(s, section);
      s += "8BIM";
      s += blend;
      put_info(extra, "lsct", s);
    }
    if(p.lock_alpha) {
      std::string s;
      put32(s, 1);
      put_info(extra, "lspf", s);
    }
    put_block(records, extra);
  }

  void walk(const PaintLayer& parent) {
    for(const PaintLayer& L : parent.children) {
      const bool paper = L.kind == LayerKind::Paper;
      if(!L.is_folder() && !paper && L.kind != LayerKind::Raster) {
        warn(warnings, "色調補正レイヤーは書き出されません: " + L.name);
        continue;
      }
      const LayerProps p = export_props(doc, parent, L, warnings);
      if(L.is_folder()) {
        if(L.kind == LayerKind::AnimationFolder) warn(warnings, "アニメーションフォルダーは通常のフォルダーになります");
        add({"</Layer group>"}, SectionEnd, {}, {}, nullptr);
        walk(L);
        add(p, SectionOpen, {}, {}, &L.mask);
      } else {
        if(paper) warn(warnings, "用紙レイヤーは通常のレイヤーになります");
        PaintRect rc;
        const PixelBuffer8 px = layer_pixels(doc, L, rc);
        add(p, SectionNone, rc, px, &L.mask);
      }
    }
  }
};

} // namespace

std::string export_psd(const PaintDocument& d, std::vector<std::string>& warnings) {
  const int w = d.width(), h = d.height();
  Writer layers{d, warnings};
  layers.walk(d.root);

  std::string out = "8BPS";
  put16(out, 1);
  out.append(6, '\0');
  put16(out, 4); // RGB + 透明度
  put32(out, h);
  put32(out, w);
  put16(out, 8);
  put16(out, 3); // RGB
  put32(out, 0); // カラーモードデータ
  put32(out, 0); // 画像リソース
  std::string info;
  put16(info, (uint16_t)-layers.count); // 負: 統合画像の4番目のチャンネルは透明度
  info += layers.records;
  info += layers.data;
  if(info.size() % 2) info += '\0';
  std::string section;
  put_block(section, info);
  put32(section, 0); // 全体のマスク情報
  put_block(out, section);

  // 統合画像。透明な所はPhotoshopと同じく白と混ぜて保存する(読む側が戻す)
  PixelBuffer8 merged;
  d.composite_frame(merged, d.frame(), Vec4b(), false);
  std::string counts, body;
  for(int c = 0; c < 4; c++)
    pack_plane(
      w, h,
      [&](int y, uint8_t* row) {
        for(int x = 0; x < w; x++) {
          const Vec4b& p = merged(x, y);
          row[x]         = c == 3 ? p[3] : (uint8_t)(div255(p[c] * p[3]) + 255 - p[3]);
        }
      },
      counts, body);
  put16(out, 1);
  out += counts;
  out += body;
  return out;
}

} // namespace mu::format
