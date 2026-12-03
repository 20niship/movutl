// OpenRaster(.ora)の読み書き。zipとXMLは必要な範囲だけを自前で扱う(圧縮はzlib、PNGはOpenCV)

#include <zlib.h>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <locale>
#include <map>
#include <movutl/core/opencv_compat.hpp>
#include <movutl/format/common.hpp>
#include <sstream>

namespace mu::format {
namespace {

constexpr char kMimeType[]       = "image/openraster";
constexpr uint32_t kMaxStackXml  = 16u << 20;
constexpr uint32_t kMaxPngBytes  = 1u << 30;
constexpr uint32_t kEndSignature = 0x06054b50, kCentralSignature = 0x02014b50, kLocalSignature = 0x04034b50;

// ---- zip ----
struct ZipEntry {
  uint16_t flags = 0, method = 0;
  uint32_t crc = 0, packed = 0, size = 0, offset = 0;
};

class ZipReader {
public:
  explicit ZipReader(std::string_view data) : data_(data) {
    // 末尾の目次(コメントは最大65535バイト)
    size_t end = std::string_view::npos;
    for(size_t back = 22; back <= std::min(data.size(), (size_t)22 + 65535); back++) {
      if(Reader(data.substr(data.size() - back, 4)).le32() == kEndSignature) {
        end = data.size() - back;
        break;
      }
    }
    if(end == std::string_view::npos) fail("ORA: zipファイルではないか、壊れています");
    Reader r(data.substr(end + 4));
    r.skip(6);
    const uint16_t count = r.le16();
    const uint32_t size = r.le32(), offset = r.le32();
    if(count == 0xFFFF || offset == 0xFFFFFFFF) fail("ORA: ZIP64には対応していません");
    if(offset > data.size() || size > data.size() - offset) fail("ORA: zipの目次が壊れています");
    Reader c(data.substr(offset, size));
    for(int i = 0; i < count; i++) {
      if(c.le32() != kCentralSignature) fail("ORA: zipの目次が壊れています");
      c.skip(4);
      ZipEntry e;
      e.flags  = c.le16();
      e.method = c.le16();
      c.skip(4);
      e.crc               = c.le32();
      e.packed            = c.le32();
      e.size              = c.le32();
      const uint16_t name = c.le16(), extra = c.le16(), comment = c.le16();
      c.skip(8);
      e.offset = c.le32();
      entries_.emplace(std::string(c.bytes(name)), e);
      c.skip((size_t)extra + comment);
    }
  }

  bool has(const std::string& name) const { return entries_.count(name) != 0; }

  std::string get(const std::string& name, uint32_t limit) const {
    const auto it = entries_.find(name);
    if(it == entries_.end()) fail("ORA: ファイル内に " + name + " がありません");
    const ZipEntry& e = it->second;
    if(e.flags & 1) fail("ORA: 暗号化されたzipには対応していません");
    if(e.offset > data_.size()) fail("ORA: zipが壊れています");
    Reader r(data_.substr(e.offset));
    if(r.le32() != kLocalSignature) fail("ORA: zipが壊れています");
    r.skip(22);
    const uint16_t n = r.le16(), x = r.le16();
    r.skip((size_t)n + x);
    const std::string_view packed = r.bytes(e.packed);
    // deflateの圧縮率は約1032倍が上限なので、それを超える申告は確保の前に弾く
    if(e.size > limit || e.size > (uint64_t)e.packed * 1032 + 64) fail("ORA: " + name + " が大きすぎます");
    std::string out;
    if(e.method == 0) {
      if(e.size != e.packed) fail("ORA: zipが壊れています");
      out = packed;
    } else if(e.method == 8) {
      out.resize(e.size);
      z_stream z{};
      if(inflateInit2(&z, -MAX_WBITS) != Z_OK) fail("ORA: 展開を開始できません");
      z.next_in    = (Bytef*)packed.data();
      z.avail_in   = (uInt)packed.size();
      z.next_out   = (Bytef*)out.data();
      z.avail_out  = (uInt)out.size();
      const int rc = inflate(&z, Z_FINISH);
      inflateEnd(&z);
      if(rc != Z_STREAM_END || z.total_out != e.size) fail("ORA: " + name + " を展開できません");
    } else {
      fail("ORA: 対応していない圧縮方式です");
    }
    if(crc32(0, (const Bytef*)out.data(), (uInt)out.size()) != e.crc) fail("ORA: " + name + " が壊れています(CRC)");
    return out;
  }

private:
  std::string_view data_;
  std::map<std::string, ZipEntry> entries_;
};

// 無圧縮のzip(中身はPNGが主なので圧縮しない)
class ZipWriter {
public:
  void add(const std::string& name, std::string_view data) {
    if(data.size() > kMaxPngBytes || out_.size() + data.size() > kMaxFileBytes) fail("ORA: ファイルが大きすぎます");
    const uint32_t crc = (uint32_t)crc32(0, (const Bytef*)data.data(), (uInt)data.size());
    const uint32_t at  = (uint32_t)out_.size();
    put(out_, kLocalSignature, 4);
    header(out_, crc, data.size(), name.size());
    out_ += name;
    out_ += data;
    put(dir_, kCentralSignature, 4);
    put(dir_, 20, 2);
    header(dir_, crc, data.size(), name.size());
    put(dir_, 0, 2); // コメント長
    put(dir_, 0, 4); // ディスク番号と内部属性
    put(dir_, 0, 4); // 外部属性
    put(dir_, at, 4);
    dir_ += name;
    count_++;
  }
  std::string finish() {
    const uint32_t at = (uint32_t)out_.size();
    out_ += dir_;
    put(out_, kEndSignature, 4);
    put(out_, 0, 4);
    put(out_, count_, 2);
    put(out_, count_, 2);
    put(out_, (uint32_t)dir_.size(), 4);
    put(out_, at, 4);
    put(out_, 0, 2);
    return std::move(out_);
  }

private:
  static void put(std::string& s, uint32_t v, int n) {
    for(int i = 0; i < n; i++) s += (char)(v >> (8 * i));
  }
  // 版、フラグ、方式(無圧縮)、日時、CRC、大きさ、名前の長さ、追加情報の長さ
  static void header(std::string& s, uint32_t crc, size_t size, size_t name) {
    put(s, 20, 2);
    put(s, 0, 4);
    put(s, 0x00210000, 4); // 1980-01-01
    put(s, crc, 4);
    put(s, (uint32_t)size, 4);
    put(s, (uint32_t)size, 4);
    put(s, (uint32_t)name, 2);
    put(s, 0, 2);
  }
  std::string out_, dir_;
  uint32_t count_ = 0;
};

// ---- XML ----
struct XmlNode {
  std::string tag;
  std::map<std::string, std::string> attrs;
  std::vector<XmlNode> children;
  std::string attr(const char* name, const char* fallback = "") const {
    const auto it = attrs.find(name);
    return it == attrs.end() ? fallback : it->second;
  }
};

std::string xml_decode(std::string_view s) {
  std::string out;
  for(size_t i = 0; i < s.size(); i++) {
    if(s[i] != '&') {
      out += s[i];
      continue;
    }
    const size_t end = s.find(';', i + 1);
    if(end == std::string_view::npos || end - i > 12) fail("ORA: XMLの文字参照が不正です");
    const std::string_view e = s.substr(i + 1, end - i - 1);
    uint32_t c               = 0;
    if(e == "amp")
      c = '&';
    else if(e == "lt")
      c = '<';
    else if(e == "gt")
      c = '>';
    else if(e == "quot")
      c = '"';
    else if(e == "apos")
      c = '\'';
    else if(e.size() > 1 && e[0] == '#') {
      const int base    = e[1] == 'x' ? 16 : 10;
      const char* first = e.data() + (base == 16 ? 2 : 1);
      const auto r      = std::from_chars(first, e.data() + e.size(), c, base);
      if(r.ec != std::errc() || r.ptr != e.data() + e.size() || c == 0 || c > 0x10FFFF) fail("ORA: XMLの文字参照が不正です");
    } else {
      fail("ORA: XMLの文字参照が不正です");
    }
    if(c < 0x80) {
      out += (char)c;
    } else {
      const int len = c < 0x800 ? 2 : c < 0x10000 ? 3 : 4;
      out += (char)(((0xF00 >> len) & 0xFF) | (c >> (6 * (len - 1))));
      for(int k = len - 2; k >= 0; k--) out += (char)(0x80 | ((c >> (6 * k)) & 0x3F));
    }
    i = end;
  }
  return out;
}

// 要素と属性だけを読む。本文は捨て、DTD(実体の定義)は受け付けない
XmlNode parse_xml(std::string_view s) {
  constexpr size_t kMaxDepth = 64;
  XmlNode doc;
  std::vector<XmlNode*> open{&doc}; // 開いている要素の子だけを足すので、ポインタは無効にならない
  int nodes          = 0;
  const auto bad     = [] { fail("ORA: stack.xmlが壊れています"); };
  size_t i           = 0;
  const auto skip_to = [&](const char* mark) {
    const size_t p = s.find(mark, i);
    if(p == std::string_view::npos) bad();
    i = p + std::strlen(mark);
  };
  const auto space = [&] {
    while(i < s.size() && std::isspace((unsigned char)s[i])) i++;
  };
  const auto name = [&] {
    const size_t from = i;
    while(i < s.size() && !std::isspace((unsigned char)s[i]) && !std::strchr("/>=<", s[i])) i++;
    if(i == from) bad();
    return std::string(s.substr(from, i - from));
  };
  const auto next = [&](char c) {
    if(i >= s.size() || s[i] != c) return false;
    i++;
    return true;
  };
  while((i = s.find('<', i)) != std::string_view::npos) {
    const auto rest = s.substr(i);
    if(rest.starts_with("<!--")) {
      skip_to("-->");
    } else if(rest.starts_with("<![CDATA[")) {
      skip_to("]]>");
    } else if(rest.starts_with("<?")) {
      skip_to("?>");
    } else if(rest.starts_with("<!")) {
      bad();
    } else if(rest.starts_with("</")) {
      i += 2;
      const std::string tag = name();
      space();
      if(!next('>') || open.size() < 2 || open.back()->tag != tag) bad();
      open.pop_back();
    } else {
      i++;
      if(++nodes > kMaxLayers * 2 || open.size() > kMaxDepth) fail("ORA: 要素が多すぎるか、入れ子が深すぎます");
      XmlNode& n = open.back()->children.emplace_back();
      n.tag      = name();
      for(;;) {
        space();
        if(next('>')) {
          open.push_back(&n);
          break;
        }
        if(next('/')) {
          if(!next('>')) bad();
          break;
        }
        const std::string key = name();
        space();
        if(!next('=')) bad();
        space();
        const char quote = i < s.size() ? s[i] : 0;
        if(quote != '"' && quote != '\'') bad();
        const size_t end = s.find(quote, ++i);
        if(end == std::string_view::npos || n.attrs.size() >= 64) bad();
        n.attrs.emplace(key, xml_decode(s.substr(i, end - i)));
        i = end + 1;
      }
    }
  }
  if(open.size() != 1 || doc.children.size() != 1) bad();
  return std::move(doc.children[0]);
}

std::string xml_escape(const std::string& s) {
  std::string out;
  for(const char c : s) {
    if(c == '&')
      out += "&amp;";
    else if(c == '<')
      out += "&lt;";
    else if(c == '>')
      out += "&gt;";
    else if(c == '"')
      out += "&quot;";
    else if((unsigned char)c >= 0x20)
      out += c;
    else if(c == '\t' || c == '\n' || c == '\r')
      out += "&#" + std::to_string((int)c) + ";";
    // それ以外の制御文字はXMLに書けないので落とす
  }
  return out;
}

int64_t int_attr(const XmlNode& n, const char* name) {
  const std::string v = n.attr(name, "0");
  int64_t x           = 0;
  const auto r        = std::from_chars(v.data(), v.data() + v.size(), x);
  if(r.ec != std::errc() || r.ptr != v.data() + v.size() || x < -(1 << 24) || x > (1 << 24)) fail(std::string("ORA: ") + name + " の値が不正です");
  return x;
}

float opacity_attr(const XmlNode& n) {
  std::istringstream is(n.attr("opacity", "1"));
  is.imbue(std::locale::classic());
  float v = 1;
  if(!(is >> v) || !std::isfinite(v)) fail("ORA: opacity の値が不正です");
  return std::clamp(v, 0.0f, 1.0f);
}

// ---- PNG ----
std::string encode_png(const cv::Mat& m) {
  std::vector<uchar> buf;
  if(!cv::imencode(".png", m, buf)) fail("ORA: PNGを作れません");
  return std::string(buf.begin(), buf.end());
}
// RGBAの画素をPNGにする。空は透明な1x1
std::string encode_png(const PixelBuffer8& px) {
  if(px.empty()) return encode_png(cv::Mat(1, 1, CV_8UC4, cv::Scalar::all(0)));
  const cv::Mat rgba(px.height(), px.width(), CV_8UC4, (void*)px.data());
  cv::Mat bgra;
  cv::cvtColor(rgba, bgra, cv::COLOR_RGBA2BGRA);
  return encode_png(bgra);
}

// 8bit RGBAにして返す。大きさは展開の前にヘッダで確認する
cv::Mat decode_png(const std::string& png, Budget& budget, std::vector<std::string>& warnings) {
  Reader r(png);
  if(r.left() < 24 || r.bytes(8) != std::string_view("\x89PNG\r\n\x1a\n", 8) || r.u32() != 13 || r.bytes(4) != "IHDR") fail("ORA: レイヤーの画像がPNGではありません");
  const uint32_t w = r.u32(), h = r.u32();
  if(w == 0 || h == 0 || w > kMaxLayerSize || h > kMaxLayerSize || (uint64_t)w * h > (uint64_t)kMaxCanvas * kMaxCanvas) fail("ORA: レイヤーの画像の大きさが不正です");
  budget.take((uint64_t)w * h * 4);
  cv::Mat m = cv::imdecode(cv::Mat(1, (int)png.size(), CV_8U, (void*)png.data()), cv::IMREAD_UNCHANGED);
  if(m.empty() || m.cols != (int)w || m.rows != (int)h) fail("ORA: PNGを読み込めません");
  if(m.depth() == CV_16U) {
    m.convertTo(m, CV_8U, 1.0 / 257);
    warn(warnings, "16bitの画像は8bitになります");
  }
  if(m.depth() != CV_8U) fail("ORA: 対応していないPNGです");
  cv::Mat rgba;
  switch(m.channels()) {
    case 1: cv::cvtColor(m, rgba, cv::COLOR_GRAY2RGBA); break;
    case 3: cv::cvtColor(m, rgba, cv::COLOR_BGR2RGBA); break;
    case 4: cv::cvtColor(m, rgba, cv::COLOR_BGRA2RGBA); break;
    default: fail("ORA: 対応していないPNGです");
  }
  return rgba;
}

// ---- 読み込み ----
struct Loader {
  const ZipReader& zip;
  PaintDocument& doc;
  std::vector<std::string>& warnings;
  Budget budget;
  int count = 0;

  void props(PaintLayer& L, const XmlNode& n) {
    L.name               = n.attr("name", L.is_folder() ? "フォルダー" : "レイヤー");
    L.visible            = n.attr("visibility", "visible") != "hidden";
    L.opacity            = opacity_attr(n);
    const std::string op = n.attr("composite-op", "svg:src-over");
    L.clipping           = n.attr("movutl:clipping") == "true" || op == "svg:src-atop";
    L.lock_alpha         = !L.is_folder() && n.attr("movutl:lock-alpha") == "true";
    if(op == "svg:src-atop") return;
    for(const auto& b : kBlendNames) {
      if(op != b.ora) continue;
      L.blend = b.blend;
      return;
    }
    warn(warnings, "対応していない合成モードは通常になります: " + L.name);
  }

  void pixels(PaintLayer& L, const XmlNode& n, int64_t x, int64_t y) {
    const std::string src = n.attr("src");
    if(!src.ends_with(".png")) {
      warn(warnings, "PNG以外のレイヤーは読み込めません: " + L.name);
      return;
    }
    const cv::Mat m  = decode_png(zip.get(src, kMaxPngBytes), budget, warnings);
    constexpr int T  = TiledImage::kTile;
    const int64_t x0 = std::max<int64_t>(x, 0), x1 = std::min<int64_t>(x + m.cols, doc.width());
    const int64_t y0 = std::max<int64_t>(y, 0), y1 = std::min<int64_t>(y + m.rows, doc.height());
    for(int64_t py = y0; py < y1; py++) {
      const Vec4b* row = reinterpret_cast<const Vec4b*>(m.ptr((int)(py - y)));
      for(int64_t px = x0; px < x1; px++) {
        const Vec4b& c = row[px - x];
        if(c[3]) tile_at(L.img, (int)px / T, (int)py / T, budget)((int)px % T, (int)py % T) = c;
      }
    }
    if(x < 0 || y < 0 || x + m.cols > doc.width() || y + m.rows > doc.height()) warn(warnings, "キャンバスの外の画素は読み込みません");
  }

  // ORAは上のレイヤーから順に並ぶ
  void stack(const XmlNode& s, LayerId parent, int64_t x, int64_t y) {
    for(auto it = s.children.rbegin(); it != s.children.rend(); ++it) {
      const XmlNode& n = *it;
      const int64_t nx = x + int_attr(n, "x"), ny = y + int_attr(n, "y");
      if(n.tag == "stack") {
        PaintLayer& L = add_layer(doc, LayerKind::Folder, parent, count);
        props(L, n);
        const LayerId id = L.id;
        stack(n, id, nx, ny); // 深さはadd_layerが制限する
        const PaintLayer& done = *doc.find(id);
        if(n.attr("isolation", "auto") != "isolate" && done.blend == Blend_Alpha && done.opacity >= 1.0f && has_blended_child(done)) warn(warnings, "通過(非分離)のフォルダーは通常の合成になります: " + done.name);
      } else if(n.tag == "layer") {
        const bool paper = n.attr("movutl:kind") == "paper";
        PaintLayer& L    = add_layer(doc, paper ? LayerKind::Paper : LayerKind::Raster, parent, count);
        props(L, n);
        if(!paper) {
          pixels(L, n, nx, ny);
          continue;
        }
        std::istringstream is(n.attr("movutl:color"));
        is.imbue(std::locale::classic());
        for(int c = 0; c < 4; c++) {
          int v = 255;
          if(is >> v) L.color[c] = (unsigned char)std::clamp(v, 0, 255);
        }
      } else {
        warn(warnings, "対応していない要素は読み込みません: " + n.tag);
      }
    }
  }
};

// ---- 書き出し ----
std::string number(float v) {
  std::ostringstream os;
  os.imbue(std::locale::classic());
  os.precision(9);
  os << v;
  return os.str();
}

struct Writer {
  const PaintDocument& doc;
  std::vector<std::string>& warnings;
  ZipWriter& zip;
  std::string xml;
  int count = 0;

  void common(const LayerProps& p) {
    // クリッピングの標準の表現は無いので、通常はsrc-atopで近い見た目にする
    const bool atop = p.clipping && p.blend == Blend_Alpha;
    if(p.clipping) warn(warnings, "クリッピングは他のソフトでは見た目が変わることがあります");
    if(p.blend == Blend_Sub || p.blend == Blend_Div) warn(warnings, "減算と除算は他のソフトでは通常になることがあります");
    xml += " name=\"" + xml_escape(p.name) + "\" opacity=\"" + number(std::clamp(p.opacity, 0.0f, 1.0f)) + "\" visibility=\"" + (p.visible ? "visible" : "hidden") + "\"";
    xml += std::string(" composite-op=\"") + (atop ? "svg:src-atop" : blend_name(p.blend).ora) + "\"";
    if(p.clipping) xml += " movutl:clipping=\"true\"";
    if(p.lock_alpha) xml += " movutl:lock-alpha=\"true\"";
  }

  // parentの中身を上から書く
  void walk(const PaintLayer& parent) {
    for(auto it = parent.children.rbegin(); it != parent.children.rend(); ++it) {
      const PaintLayer& L = *it;
      const bool paper    = L.kind == LayerKind::Paper;
      if(!L.is_folder() && !paper && L.kind != LayerKind::Raster) {
        warn(warnings, "色調補正レイヤーは書き出されません: " + L.name);
        continue;
      }
      if(++count > kMaxLayers) fail("レイヤーが多すぎます");
      const LayerProps p = export_props(doc, parent, L, warnings);
      const bool masked  = L.mask && L.mask_enabled;
      if(L.mask && !L.mask_enabled) warn(warnings, "無効なマスクは書き出されません");
      if(L.is_folder() && !masked) {
        if(L.kind == LayerKind::AnimationFolder) warn(warnings, "アニメーションフォルダーは通常のフォルダーになります");
        xml += "<stack isolation=\"isolate\"";
        common(p);
        xml += ">\n";
        walk(L);
        xml += "</stack>\n";
        continue;
      }
      PaintRect rc;
      PixelBuffer8 px = layer_pixels(doc, L, rc);
      if(masked) {
        warn(warnings, L.is_folder() ? "ORAはマスクを持てないので、マスクのあるフォルダーは1枚に結合しました" : "ORAはマスクを持てないので、画素に焼き込みました");
        if(!L.is_folder()) { // フォルダーの中身はマスク適用済み
          for(int y = 0; y < rc.h; y++)
            for(int x = 0; x < rc.w; x++) {
              Vec4b& c = px(x, y);
              c[3]     = (unsigned char)div255(c[3] * (255 - L.mask->get(rc.x + x, rc.y + y)[3]));
            }
        }
      }
      const std::string src = "data/layer" + std::to_string(count) + ".png";
      zip.add(src, encode_png(px));
      xml += "<layer";
      common(p);
      xml += " src=\"" + src + "\" x=\"" + std::to_string(rc.x) + "\" y=\"" + std::to_string(rc.y) + "\"";
      if(paper && !masked) xml += " movutl:kind=\"paper\" movutl:color=\"" + std::to_string(L.color[0]) + " " + std::to_string(L.color[1]) + " " + std::to_string(L.color[2]) + " " + std::to_string(L.color[3]) + "\"";
      xml += "/>\n";
    }
  }
};

} // namespace

LayeredImport import_ora(std::string_view data) {
  LayeredImport out;
  const ZipReader zip(data);
  if(zip.has("mimetype") && !zip.get("mimetype", 256).starts_with(kMimeType)) fail("OpenRasterファイルではありません");
  const XmlNode image = parse_xml(zip.get("stack.xml", kMaxStackXml));
  if(image.tag != "image") fail("ORA: stack.xmlが壊れています");
  out.doc         = new_document(int_attr(image, "w"), int_attr(image, "h"));
  const auto root = std::find_if(image.children.begin(), image.children.end(), [](const XmlNode& n) { return n.tag == "stack"; });
  if(root == image.children.end()) fail("ORA: レイヤーの一覧がありません");
  Loader loader{zip, *out.doc, out.warnings};
  loader.stack(*root, kRootLayer, int_attr(*root, "x"), int_attr(*root, "y"));
  return out;
}

std::string export_ora(const PaintDocument& d, std::vector<std::string>& warnings) {
  ZipWriter zip;
  zip.add("mimetype", kMimeType); // 先頭に無圧縮で置く決まり
  Writer w{d, warnings, zip};
  w.walk(d.root);
  zip.add("stack.xml", "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<image version=\"0.0.3\" w=\"" + std::to_string(d.width()) + "\" h=\"" + std::to_string(d.height()) + "\" xmlns:movutl=\"urn:movutl:ora\">\n<stack>\n" + w.xml + "</stack>\n</image>\n");
  PixelBuffer8 merged;
  d.composite_frame(merged, d.frame(), Vec4b(), false);
  zip.add("mergedimage.png", encode_png(merged));
  const double scale = std::min(1.0, 256.0 / std::max(d.width(), d.height()));
  PixelBuffer8 thumb(std::max(1, (int)(d.width() * scale)), std::max(1, (int)(d.height() * scale)));
  const cv::Mat full(merged.height(), merged.width(), CV_8UC4, (void*)merged.data());
  cv::Mat small(thumb.height(), thumb.width(), CV_8UC4, thumb.data());
  cv::resize(full, small, small.size(), 0, 0, cv::INTER_AREA);
  zip.add("Thumbnails/thumbnail.png", encode_png(thumb));
  return zip.finish();
}

} // namespace mu::format
