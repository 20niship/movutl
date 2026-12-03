#include <doctest/doctest.h>
#include <filesystem>
#include <fstream>
#include <movutl/core/opencv_compat.hpp>
#include <movutl/format/common.hpp>
#include <random>

using namespace mu;
namespace fs = std::filesystem;

namespace {

std::string tmp(const char* name) { return (fs::temp_directory_path() / name).string(); }
std::string slurp(const std::string& path) { return format::read_file(path); }

void rect(TiledImage& img, int x, int y, int w, int h, const Vec4b& c) {
  for(int j = y; j < y + h; j++)
    for(int i = x; i < x + w; i++)
      if(img.in_range(i, j)) img.at(i, j) = c;
}

// タイル境界をまたぐ画素、フォルダー、マスク、全合成モード、日本語名を持つ文書
std::unique_ptr<PaintDocument> sample() {
  auto d         = std::make_unique<PaintDocument>(150, 100);
  const auto add = [&](const std::string& name, LayerKind kind = LayerKind::Raster, LayerId parent = kRootLayer) { return d->add_layer(name, kind, parent); };

  const LayerId paper   = add("用紙", LayerKind::Paper);
  d->find(paper)->color = Vec4b{240, 230, 220, 255};

  const LayerId base = add("下塗り");
  rect(d->find(base)->img, 10, 10, 100, 60, Vec4b{200, 40, 60, 255});
  rect(d->find(base)->img, 60, 40, 80, 55, Vec4b{20, 180, 90, 128});
  d->find(base)->lock_alpha = true;

  const LayerId clip = add("影 <\"&'> 𠮷");
  rect(d->find(clip)->img, 0, 0, 150, 50, Vec4b{30, 30, 120, 200});
  d->find(clip)->clipping = true;
  d->find(clip)->blend    = Blend_Mul;

  const LayerId folder     = add("フォルダー", LayerKind::Folder);
  d->find(folder)->opacity = 0.6f;
  d->find(folder)->blend   = Blend_Screen;
  const LayerId inner      = add("中のフォルダー", LayerKind::Folder, folder);
  int n                    = 0;
  for(const auto& b : format::kBlendNames) {
    const LayerId id = add("合成" + std::to_string(n), LayerKind::Raster, inner);
    rect(d->find(id)->img, n * 13, n * 7, 30, 25, Vec4b{(unsigned char)(n * 25), 100, (unsigned char)(255 - n * 20), (unsigned char)(255 - n * 10)});
    d->find(id)->blend = b.blend;
    n++;
  }
  const LayerId masked = add("マスク付き", LayerKind::Raster, folder);
  PaintLayer& m        = *d->find(masked);
  rect(m.img, 20, 20, 90, 70, Vec4b{250, 200, 0, 255});
  m.mask.emplace(150, 100);
  rect(*m.mask, 30, 30, 70, 20, Vec4b{0, 0, 0, 255});
  rect(*m.mask, 30, 60, 70, 10, Vec4b{0, 0, 0, 77});
  m.clipping = false;
  m.opacity  = 0.8f;

  const LayerId hidden = add("非表示");
  rect(d->find(hidden)->img, 140, 90, 10, 10, Vec4b{1, 2, 3, 4});
  d->find(hidden)->visible = false;
  add("空のレイヤー");
  d->mark_changed();
  return d;
}

void compare_images(const PaintLayer& a, const PaintLayer& b, int w, int h, bool mask) {
  int diff = 0;
  for(int y = 0; y < h; y++)
    for(int x = 0; x < w; x++) {
      if(mask)
        diff += a.mask->get(x, y)[3] != b.mask->get(x, y)[3];
      else {
        const Vec4b p = a.img.get(x, y), q = b.img.get(x, y);
        for(int c = 0; c < 4; c++) diff += p[c] != q[c];
      }
    }
  CHECK_MESSAGE(diff == 0, a.name << (mask ? " のマスク" : " の画素") << "が一致しない");
}

void compare_layers(const PaintLayer& a, const PaintLayer& b, int w, int h) {
  REQUIRE(a.children.size() == b.children.size());
  for(size_t i = 0; i < a.children.size(); i++) {
    const PaintLayer &x = a.children[i], &y = b.children[i];
    CHECK(x.name == y.name);
    CHECK(x.kind == y.kind);
    CHECK(x.visible == y.visible);
    CHECK(x.opacity == doctest::Approx(y.opacity).epsilon(0.003));
    CHECK(x.blend == y.blend);
    CHECK(x.clipping == y.clipping);
    CHECK(x.lock_alpha == y.lock_alpha);
    if(x.kind == LayerKind::Raster) compare_images(x, y, w, h, false);
    REQUIRE(x.mask.has_value() == y.mask.has_value());
    if(x.mask) {
      CHECK(x.mask_enabled == y.mask_enabled);
      compare_images(x, y, w, h, true);
    }
    compare_layers(x, y, w, h);
  }
}

int max_diff(const PaintDocument& a, const PaintDocument& b) {
  PixelBuffer8 p, q;
  a.composite(p, Vec4b(), false);
  b.composite(q, Vec4b(), false);
  REQUIRE(p.size() == q.size());
  int m = 0;
  for(size_t i = 0; i < p.size(); i++)
    for(int c = 0; c < 4; c++) m = std::max(m, std::abs(p.data()[i][c] - q.data()[i][c]));
  return m;
}

LayeredImport load_bytes(const std::string& data, const char* name) {
  const auto path = tmp(name);
  std::ofstream(path, std::ios::binary) << data;
  return import_layered(path);
}

// ビッグエンディアンの値を並べる
struct Be {
  std::string s;
  Be& u8(int v) {
    s += (char)v;
    return *this;
  }
  Be& u16(int v) { return u8(v >> 8).u8(v); }
  Be& u32(uint32_t v) { return u16(v >> 16).u16(v & 0xFFFF); }
  Be& str(const std::string& v) {
    s += v;
    return *this;
  }
};
Be psd_header(int w, int h, int channels = 3, int depth = 8, int mode = 3, int version = 1) {
  Be b;
  b.str("8BPS").u16(version).u32(0).u16(0).u16(channels).u32(h).u32(w).u16(depth).u16(mode).u32(0).u32(0);
  return b;
}

} // namespace

TEST_CASE("PSD: レイヤー構成と画素が往復で一致する") {
  auto d = sample();
  // 無効なマスクもPSDは保てる
  PaintLayer& off = d->root.children.back();
  off.mask.emplace(150, 100);
  rect(*off.mask, 0, 0, 20, 20, Vec4b{0, 0, 0, 200});
  off.mask_enabled = false;

  const auto path = tmp("movutl_format_test.psd");
  const auto w    = export_layered(*d, path);
  REQUIRE_MESSAGE(w.ok, w.error);
  CHECK(w.warnings == std::vector<std::string>{"用紙レイヤーは通常のレイヤーになります"});

  auto r = import_layered(path);
  REQUIRE_MESSAGE(r.doc, r.error);
  CHECK(r.warnings.empty());
  CHECK_FALSE(r.doc->modified());
  CHECK(r.doc->path.empty());
  // 用紙は通常レイヤーになる
  PaintLayer& paper = d->root.children.front();
  paper.kind        = LayerKind::Raster;
  paper.img         = TiledImage(150, 100);
  rect(paper.img, 0, 0, 150, 100, paper.color);
  compare_layers(d->root, r.doc->root, 150, 100);
  CHECK(max_diff(*d, *r.doc) <= 1); // 不透明度は1/255刻みになる

  // 2回目は完全に一致する
  const auto again = tmp("movutl_format_test2.psd");
  REQUIRE(export_layered(*r.doc, again).ok);
  CHECK(slurp(path).size() == slurp(again).size());
  auto r2 = import_layered(again);
  REQUIRE_MESSAGE(r2.doc, r2.error);
  compare_layers(r.doc->root, r2.doc->root, 150, 100);
  CHECK(max_diff(*r.doc, *r2.doc) == 0);
}

TEST_CASE("ORA: レイヤー構成と画素が往復で一致する") {
  auto d          = sample();
  const auto path = tmp("movutl_format_test.ora");
  // ORAはマスクを持てないので先に焼き込んでおく
  LayerId masked = 0;
  for(const auto& row : d->rows())
    if(d->find(row.id)->mask) masked = row.id;
  REQUIRE(d->apply_mask(masked));

  const auto w = export_layered(*d, path);
  REQUIRE_MESSAGE(w.ok, w.error);
  auto r = import_layered(path);
  REQUIRE_MESSAGE(r.doc, r.error);
  CHECK(r.warnings.empty());
  compare_layers(d->root, r.doc->root, 150, 100);
  CHECK(r.doc->root.children.front().color == Vec4b{240, 230, 220, 255});
  CHECK(max_diff(*d, *r.doc) == 0);
}

TEST_CASE("ORA: マスクは焼き込まれ、見た目は変わらない") {
  auto d = sample();
  // フォルダーのマスクは中身を1枚にする
  for(auto& L : d->root.children)
    if(L.is_folder()) {
      L.mask.emplace(150, 100);
      rect(*L.mask, 0, 0, 75, 100, Vec4b{0, 0, 0, 128});
    }
  d->mark_changed();
  const auto path = tmp("movutl_format_mask.ora");
  const auto w    = export_layered(*d, path);
  REQUIRE_MESSAGE(w.ok, w.error);
  CHECK(w.warnings.size() >= 1);
  auto r = import_layered(path);
  REQUIRE_MESSAGE(r.doc, r.error);
  CHECK(max_diff(*d, *r.doc) <= 1);
}

TEST_CASE("PSD/ORA: 下描きは非表示、タイムラインは現在のフレームで書き出す") {
  PaintDocument d(32, 32);
  const LayerId draft = d.add_layer("下描き");
  rect(d.find(draft)->img, 0, 0, 8, 8, Vec4b{1, 2, 3, 255});
  d.find(draft)->draft = true;
  const LayerId anim   = d.add_layer("A", LayerKind::AnimationFolder);
  REQUIRE(d.set_timeline(24, 4));
  REQUIRE(d.add_cel(anim, 0, "1"));
  REQUIRE(d.add_cel(anim, 2, "2"));
  d.set_frame(2);
  for(const char* name : {"movutl_format_anim.psd", "movutl_format_anim.ora"}) {
    const auto path = tmp(name);
    const auto w    = export_layered(d, path);
    REQUIRE_MESSAGE(w.ok, w.error);
    CHECK_FALSE(w.warnings.empty());
    auto r = import_layered(path);
    REQUIRE_MESSAGE(r.doc, r.error);
    CHECK_FALSE(r.doc->root.children[0].visible);
    const auto& cels = r.doc->root.children[1].children;
    REQUIRE(cels.size() == 2);
    CHECK_FALSE(cels[0].visible);
    CHECK(cels[1].visible);
  }
}

TEST_CASE("PSD: 無圧縮の統合画像とレイヤーを読む") {
  // レイヤーなし 2x1
  Be flat = psd_header(2, 1);
  flat.u32(0).u16(0).str(std::string("\x0a\x0b\x14\x15\x1e\x1f", 6));
  auto r = load_bytes(flat.s, "movutl_format_flat.psd");
  REQUIRE_MESSAGE(r.doc, r.error);
  CHECK(r.doc->root.children.size() == 1);
  CHECK(r.doc->root.children[0].img.get(1, 0) == Vec4b{11, 21, 31, 255});

  // レイヤー1枚(無圧縮、アルファなし、キャンバスから左にはみ出す、名前はShift_JIS)
  Be rec;
  rec.u32(0).u32((uint32_t)-1).u32(1).u32(2).u16(3);
  for(int c = 0; c < 3; c++) rec.u16(c).u32(2 + 3);
  rec.str("8BIMdiv ").u32(0xff000000);
  Be extra;
  extra.u32(0).u32(0).u8(2).str("\x90\xfc").u8(0); // 「線」
  rec.u32(extra.s.size()).str(extra.s);
  Be info;
  info.u16(1).str(rec.s);
  for(int c = 0; c < 3; c++) info.u16(0).u8(10 * c).u8(10 * c + 1).u8(10 * c + 2);
  Be psd = psd_header(2, 1);
  psd.u32(info.s.size() + 4).u32(info.s.size()).str(info.s);
  r = load_bytes(psd.s, "movutl_format_raw.psd");
  REQUIRE_MESSAGE(r.doc, r.error);
  const PaintLayer& L = r.doc->root.children[0];
  CHECK(L.name == "線");
  CHECK(L.blend == Blend_Alpha); // 未対応のdivは通常
  CHECK(L.img.get(0, 0) == Vec4b{1, 11, 21, 255});
  CHECK(L.img.get(1, 0) == Vec4b{2, 12, 22, 255});
  CHECK(r.warnings.size() == 2); // 合成モードとキャンバス外
}

TEST_CASE("PSD: 対応外の形式は理由を返して失敗する") {
  const auto error = [](const Be& b) {
    auto r = load_bytes(b.s, "movutl_format_bad.psd");
    CHECK_FALSE(r.doc);
    return r.error;
  };
  CHECK(error(psd_header(4, 4, 3, 16)).find("16bit") != std::string::npos);
  CHECK(error(psd_header(4, 4, 4, 8, 4)).find("CMYK") != std::string::npos);
  CHECK(error(psd_header(4, 4, 3, 8, 3, 2)).find("PSB") != std::string::npos);
  CHECK(error(psd_header(0, 4)).find("大きさ") != std::string::npos);
  CHECK(error(psd_header(30000, 30000)).find("大きさ") != std::string::npos);
  CHECK_FALSE(error(psd_header(0x7fffffff, 0x7fffffff)).empty());
  Be huge = psd_header(4, 4);
  huge.u32(0xffffffff); // 区画の長さがファイルを超える
  CHECK_FALSE(error(huge).empty());
  // 巨大なレイヤーを名乗り、データが無い
  Be rec;
  rec.u32(0).u32(0).u32(30000).u32(30000).u16(3);
  for(int c = 0; c < 3; c++) rec.u16(c).u32(2);
  rec.str("8BIMnorm").u32(0xff000000).u32(12).u32(0).u32(0).u32(0);
  Be info;
  info.u16(1).str(rec.s).u16(1).u16(1).u16(1);
  Be psd = psd_header(4, 4);
  psd.u32(info.s.size() + 4).u32(info.s.size()).str(info.s);
  CHECK_FALSE(error(psd).empty());
  CHECK_FALSE(import_layered(tmp("movutl_no_such_file.psd")).doc);
  CHECK_FALSE(import_layered(tmp("movutl_no_such_file.xyz")).doc);
}

namespace {
// stack.xmlと画像を差し替えた.oraを作る(zipは書き出し結果を土台にするより自前で組む方が短い)
std::string zip_of(const std::vector<std::pair<std::string, std::string>>& files, uint32_t claimed = 0) {
  std::string out, dir;
  const auto le = [](std::string& s, uint32_t v, int n) {
    for(int i = 0; i < n; i++) s += (char)(v >> (8 * i));
  };
  for(const auto& [name, data] : files) {
    uint32_t crc = 0xffffffff;
    for(const unsigned char c : data) {
      crc ^= c;
      for(int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xedb88320 & (0 - (crc & 1)));
    }
    crc                 = ~crc;
    const uint32_t size = claimed ? claimed : (uint32_t)data.size();
    const uint32_t at   = out.size();
    le(out, 0x04034b50, 4);
    le(out, 20, 2), le(out, 0, 4), le(out, 0, 4), le(out, crc, 4), le(out, data.size(), 4), le(out, size, 4), le(out, name.size(), 2), le(out, 0, 2);
    out += name + data;
    le(dir, 0x02014b50, 4);
    le(dir, 20, 2), le(dir, 20, 2), le(dir, 0, 4), le(dir, 0, 4), le(dir, crc, 4), le(dir, data.size(), 4), le(dir, size, 4), le(dir, name.size(), 2);
    le(dir, 0, 4), le(dir, 0, 4), le(dir, 0, 4), le(dir, at, 4);
    dir += name;
  }
  const uint32_t at = out.size();
  out += dir;
  le(out, 0x06054b50, 4), le(out, 0, 4), le(out, files.size(), 2), le(out, files.size(), 2), le(out, dir.size(), 4), le(out, at, 4), le(out, 0, 2);
  return out;
}
LayeredImport load_xml(const std::string& xml, const std::string& png = {}) { return load_bytes(zip_of({{"stack.xml", xml}, {"a.png", png}}), "movutl_format_xml.ora"); }
} // namespace

TEST_CASE("ORA: 他のソフトの書き方と壊れた中身") {
  std::vector<uchar> buf;
  cv::imencode(".png", cv::Mat(2, 2, CV_16UC3, cv::Scalar(0, 0, 65535)), buf); // BGRの赤
  const std::string png(buf.begin(), buf.end());
  auto r = load_xml("<?xml version='1.0'?><!-- c --><image w='8' h='8'><stack><stack name='g'><layer name='&#x7DDA;&amp;' src='a.png' x='-1' y='3' composite-op='svg:color-dodge'/></stack><text/></stack></image>", png);
  REQUIRE_MESSAGE(r.doc, r.error);
  const PaintLayer& L = r.doc->root.children.at(0).children.at(0);
  CHECK(L.name == "線&");
  CHECK(L.img.get(0, 3) == Vec4b{255, 0, 0, 255});
  CHECK(L.img.get(1, 3)[3] == 0);
  CHECK(r.warnings.size() == 4); // 未対応の要素、合成モード、16bit、キャンバス外

  const std::string head = "<image w='8' h='8'><stack>", tail = "</stack></image>";
  CHECK_FALSE(load_xml("<image w='8' h='8'>").doc);
  CHECK_FALSE(load_xml("<!DOCTYPE x [<!ENTITY a 'b'>]><image w='8' h='8'><stack/></image>").doc);
  CHECK_FALSE(load_xml("<image w='99999' h='8'><stack/></image>").doc);
  CHECK_FALSE(load_xml("<image w='8' h='-1'><stack/></image>").doc);
  CHECK_FALSE(load_xml(head + "<layer src='missing.png'/>" + tail).doc);
  CHECK_FALSE(load_xml(head + "<layer src='a.png'/>" + tail, "not a png").doc);
  CHECK_FALSE(load_xml(head + "<layer src='a.png' x='99999999999999999999'/>" + tail, png).doc);
  CHECK_FALSE(load_xml(head + "<layer src='a.png' opacity='nan'/>" + tail, png).doc);
  CHECK_FALSE(load_xml(head + "<layer name='&unknown;'/>" + tail).doc);

  std::string big = png; // IHDRの幅を巨大にする
  big[16]         = 0x7f;
  CHECK_FALSE(load_xml(head + "<layer src='a.png'/>" + tail, big).doc);

  std::string deep, close, many;
  for(int i = 0; i < 100000; i++) deep += "<stack>", close += "</stack>";
  CHECK_FALSE(load_xml(head + deep + close + tail).doc);
  for(int i = 0; i < format::kMaxLayers + 1; i++) many += "<layer/>";
  CHECK_FALSE(load_xml(head + many + tail).doc);

  // 展開後の大きさが不自然に大きいと名乗るzip
  CHECK_FALSE(load_bytes(zip_of({{"stack.xml", "<image/>"}}, 0x7fffffff), "movutl_format_bomb.ora").doc);
}

TEST_CASE("PSD/ORA: 途中で切れた/書き換えたファイルでも落ちない") {
  auto d = sample();
  for(const char* name : {"movutl_format_fuzz.psd", "movutl_format_fuzz.ora"}) {
    const auto path = tmp(name);
    REQUIRE(export_layered(*d, path).ok);
    const std::string data = slurp(path);
    for(size_t n = 0; n < data.size(); n += 97) {
      auto r = load_bytes(data.substr(0, n), name);
      if(!r.doc) CHECK_FALSE(r.error.empty());
    }
    std::mt19937 rng(1);
    for(int i = 0; i < 600; i++) {
      std::string broken = data;
      // 前半は先頭付近(ヘッダや目次)を重点的に壊す
      const size_t range = i % 2 ? broken.size() : std::min<size_t>(broken.size(), 3000);
      for(int k = 0; k < 1 + i % 4; k++) {
        const size_t at = rng() % range;
        if(i % 3 == 0)
          broken.replace(at, std::min<size_t>(4, broken.size() - at), "\xff\xff\xff\xff", std::min<size_t>(4, broken.size() - at));
        else
          broken[at] = (char)rng();
      }
      auto r = load_bytes(broken, name);
      if(!r.doc) CHECK_FALSE(r.error.empty());
    }
  }
}

TEST_CASE("PSD/ORA: 書き出しの失敗は文書もファイルも変えない") {
  auto d = sample();
  d->mark_saved();
  CHECK_FALSE(export_layered(*d, tmp("movutl_format.mup")).ok);
  CHECK_FALSE(export_layered(*d, tmp("movutl_no_dir/x.psd")).ok);
  const auto path = tmp("movutl_format_keep.psd");
  REQUIRE(export_layered(*d, path).ok);
  CHECK_FALSE(d->modified());
  CHECK(d->path.empty());
  CHECK(is_layered_path("a/B.PSD"));
  CHECK_FALSE(is_layered_path("psd"));
}
