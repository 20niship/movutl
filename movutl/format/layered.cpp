#include <algorithm>
#include <filesystem>
#include <fstream>
#include <movutl/format/common.hpp>

namespace mu {
namespace format {

namespace fs = std::filesystem;

std::string read_file(const std::string& path) {
  std::error_code ec;
  if(!fs::is_regular_file(path, ec)) fail("ファイルがありません");
  const auto size = fs::file_size(path, ec);
  if(ec || size > kMaxFileBytes) fail("ファイルが大きすぎるか、読めません");
  std::string data(size, '\0');
  std::ifstream f(path, std::ios::binary);
  if(!f || !f.read(data.data(), (std::streamsize)size)) fail("ファイルを読めません");
  return data;
}

void write_file(const std::string& path, std::string_view data) {
  const std::string tmp = path + ".tmp";
  std::ofstream f(tmp, std::ios::binary);
  if(!f) fail("ファイルを作れません");
  f.write(data.data(), (std::streamsize)data.size());
  f.close();
  std::error_code ec;
  if(f) fs::rename(tmp, path, ec);
  if(f && !ec) return;
  fs::remove(tmp, ec);
  fail("ファイルに書き込めません");
}

std::unique_ptr<PaintDocument> new_document(int64_t w, int64_t h) {
  if(w <= 0 || h <= 0 || w > kMaxCanvas || h > kMaxCanvas) fail("画像の大きさに対応していません(1〜" + std::to_string(kMaxCanvas) + " px)");
  return std::make_unique<PaintDocument>((int)w, (int)h);
}

PaintLayer& add_layer(PaintDocument& d, LayerKind kind, LayerId parent, int& count) {
  if(++count > kMaxLayers) fail("レイヤーが多すぎます");
  const LayerId id = d.add_layer("レイヤー", kind, parent);
  if(!id) fail("フォルダーの入れ子が深すぎます(最大" + std::to_string(kMaxLayerDepth) + "階層)");
  return *d.find(id);
}

bool has_blended_child(const PaintLayer& folder) {
  return std::any_of(folder.children.begin(), folder.children.end(), [](const PaintLayer& c) { return c.blend != Blend_Alpha || (c.is_folder() && has_blended_child(c)); });
}

PixelBuffer8& tile_at(TiledImage& img, int tx, int ty, Budget& budget) {
  if(!img.find(tx, ty)) budget.take(TiledImage::kTile * TiledImage::kTile * sizeof(Vec4b));
  return img.writable_tile(tx, ty);
}

void drop_empty_tiles(TiledImage& img) {
  std::vector<uint64_t> empty;
  for(const auto& [k, t] : img.tiles()) {
    const auto* p = reinterpret_cast<const uint8_t*>(t.data());
    if(std::all_of(p, p + t.size_in_bytes(), [](uint8_t v) { return v == 0; })) empty.push_back(k);
  }
  for(const uint64_t k : empty) img.set_tile(TiledImage::key_tx(k), TiledImage::key_ty(k), std::nullopt);
}

LayerProps export_props(const PaintDocument& d, const PaintLayer& parent, const PaintLayer& L, std::vector<std::string>& warnings) {
  LayerProps p = L;
  if(d.timeline()) warn(warnings, "タイムラインは書き出されません(現在のフレームの表示状態になります)");
  if(parent.kind == LayerKind::AnimationFolder && d.timeline()) {
    // セルは1枚ずつ表示されるので、兄弟へのクリッピングは効かない
    p.clipping = false;
    if(d.timeline()->cel_at(parent.id, d.frame()) != L.id) p.visible = false;
  }
  if(p.draft && p.visible) {
    p.visible = false;
    warn(warnings, "下描きレイヤーは非表示にして書き出しました");
  }
  if(p.reference) warn(warnings, "参照レイヤーの指定は書き出されません");
  return p;
}

PixelBuffer8 layer_pixels(const PaintDocument& d, const PaintLayer& L, PaintRect& r) {
  const int w = d.width(), h = d.height();
  constexpr int T = TiledImage::kTile;
  PixelBuffer8 out;
  if(L.kind == LayerKind::Paper) {
    r = {0, 0, w, h};
    out.resize(w, h);
    out.fill(L.color);
    return out;
  }
  const TiledImage* img = &L.img;
  TiledImage flat;
  if(L.kind != LayerKind::Raster) {
    flat = TiledImage(w, h);
    PixelBuffer8 tile(T, T);
    for(int ty = 0; ty * T < h; ty++) {
      for(int tx = 0; tx * T < w; tx++) {
        TileArea a{tx, ty, 0, 0, T, T, false, d.timeline(), d.frame()};
        tile.fill(Vec4b());
        if(render_layer(L, a, tile.data())) flat.set_tile(tx, ty, tile);
      }
    }
    img = &flat;
  }
  r = img->content_bounds(); // キャンバス内に収まる
  if(r.w <= 0 || r.h <= 0) {
    r = {};
    return out;
  }
  out.resize(r.w, r.h);
  for(const auto& [k, tile] : img->tiles()) {
    const int ox = TiledImage::key_tx(k) * T, oy = TiledImage::key_ty(k) * T;
    const int x0 = std::max(ox, r.x), x1 = std::min(ox + T, r.x + r.w);
    for(int y = std::max(oy, r.y); x0 < x1 && y < std::min(oy + T, r.y + r.h); y++) std::copy_n(&tile(x0 - ox, y - oy), x1 - x0, &out(x0 - r.x, y - r.y));
  }
  return out;
}

namespace {
std::string lower_extension(const std::string& path) {
  std::string e = fs::path(path).extension().string();
  std::transform(e.begin(), e.end(), e.begin(), [](unsigned char c) { return (char)std::tolower(c); });
  return e;
}
} // namespace
} // namespace format

bool is_layered_path(const std::string& path) {
  const auto e = format::lower_extension(path);
  return e == ".psd" || e == ".ora";
}

LayeredImport import_layered(const std::string& path) {
  LayeredImport r;
  try {
    if(!is_layered_path(path)) format::fail("対応していない形式です");
    const std::string data = format::read_file(path);
    r                      = format::lower_extension(path) == ".psd" ? format::import_psd(data) : format::import_ora(data);
    if(r.doc->root.children.empty()) r.doc->add_layer("レイヤー 1");
    r.doc->mark_changed();
    r.doc->mark_saved();
  } catch(const format::Error& e) {
    r = {nullptr, e.msg, {}};
  } catch(const std::bad_alloc&) {
    r = {nullptr, "メモリが足りません", {}};
  } catch(const std::exception& e) {
    r = {nullptr, std::string("読み込めません: ") + e.what(), {}};
  }
  return r;
}

LayeredExport export_layered(const PaintDocument& doc, const std::string& path) {
  LayeredExport r;
  try {
    if(!is_layered_path(path)) format::fail("拡張子は .psd か .ora にしてください");
    const auto guard = doc.lock();
    if(doc.busy()) format::fail("描画や変形を終えてから書き出してください");
    if(doc.width() > format::kMaxCanvas || doc.height() > format::kMaxCanvas) format::fail("キャンバスが大きすぎます");
    const std::string data = format::lower_extension(path) == ".psd" ? format::export_psd(doc, r.warnings) : format::export_ora(doc, r.warnings);
    format::write_file(path, data);
    r.ok = true;
  } catch(const format::Error& e) {
    r.error = e.msg;
  } catch(const std::bad_alloc&) {
    r.error = "メモリが足りません";
  } catch(const std::exception& e) {
    r.error = std::string("書き出せません: ") + e.what();
  }
  return r;
}

} // namespace mu
