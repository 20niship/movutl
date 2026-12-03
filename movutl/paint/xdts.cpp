#include <algorithm>
#include <filesystem>
#include <fstream>
#include <movutl/paint/paint_document.hpp>
#include <movutl/paint/xdts.hpp>
#include <nlohmann/json.hpp>
#include <unordered_set>

namespace mu {

namespace {

constexpr const char* kHeader = "exchangeDigitalTimeSheet Save Data";
constexpr const char* kNull   = "SYMBOL_NULL_CELL";
constexpr int kCellField      = 0; // fieldIdの0はセル(3はセリフ、5はカメラワーク)

struct Column {
  std::string name;
  std::vector<std::pair<int, std::string>> cels; // 開始フレーム, セル名(空は空セル)
};

class GroupEdit final : public PaintEdit {
public:
  GroupEdit(const PaintDocument& d, std::string name, std::vector<std::unique_ptr<PaintEdit>> edits) : PaintEdit(d, std::move(name)), edits_(std::move(edits)) {}
  void undo() override {
    for(auto it = edits_.rbegin(); it != edits_.rend(); ++it) (*it)->undo();
  }
  void redo() override {
    for(auto& e : edits_) e->redo();
  }

private:
  std::vector<std::unique_ptr<PaintEdit>> edits_;
};

// 読めなければ例外
std::vector<Column> parse(const std::string& text, int& duration) {
  const size_t body = text.find('{'); // 1行目の見出しを飛ばす
  const auto j      = nlohmann::json::parse(text.substr(std::min(body, text.size())));
  const auto& table = j.at("timeTables").at(0);
  duration          = std::clamp(table.at("duration").get<int>(), 1, PaintTimeline::kMaxFrames);
  std::vector<std::string> names;
  for(const auto& h : table.at("timeTableHeaders"))
    if(h.at("fieldId").get<int>() == kCellField) names = h.at("names").get<std::vector<std::string>>();
  std::vector<Column> out(names.size());
  for(size_t i = 0; i < names.size(); i++) out[i].name = names[i];
  for(const auto& field : table.at("fields")) {
    if(field.at("fieldId").get<int>() != kCellField) continue;
    for(const auto& track : field.at("tracks")) {
      const int no = track.at("trackNo").get<int>();
      if(no < 0 || no >= (int)out.size()) continue;
      for(const auto& f : track.at("frames")) {
        const int frame         = f.at("frame").get<int>();
        const std::string value = f.at("data").at(0).at("values").at(0).get<std::string>();
        if(frame < 0 || frame >= duration) continue;
        if(value == kNull)
          out[no].cels.push_back({frame, ""});
        else if(value.rfind("SYMBOL_", 0) != 0) // 継続や中割り記号はセル指定を変えない
          out[no].cels.push_back({frame, value});
      }
    }
  }
  return out;
}

} // namespace

bool export_xdts(const PaintDocument& d, const std::string& path) {
  const auto lock        = d.lock();
  const PaintTimeline* t = d.timeline();
  if(!t || path.empty()) return false;
  auto names  = nlohmann::json::array();
  auto tracks = nlohmann::json::array();
  auto rows   = d.rows();
  std::reverse(rows.begin(), rows.end()); // 下のレイヤーが左の列
  for(const auto& row : rows) {
    const PaintLayer* folder = d.find(row.id);
    if(folder->kind != LayerKind::AnimationFolder) continue;
    auto frames           = nlohmann::json::array();
    const auto add        = [&](int frame, const std::string& value) { frames.push_back({{"frame", frame}, {"data", {{{"id", 0}, {"values", {value}}}}}}); };
    const CelTrack* track = t->track(row.id);
    if(!track || track->exposures.front().start > 0) add(0, kNull);
    for(size_t i = 0; track && i < track->exposures.size(); i++) {
      const CelExposure& e = track->exposures[i];
      if(e.start >= t->frame_count) break;
      const auto pos        = d.locate(e.cel);
      const PaintLayer* cel = pos && pos->parent == row.id ? d.find(e.cel) : nullptr;
      add(e.start, cel ? cel->name : kNull);
    }
    tracks.push_back({{"trackNo", names.size()}, {"frames", std::move(frames)}});
    names.push_back(folder->name);
  }
  const nlohmann::json j = {
    {"header", {{"cut", "1"}, {"scene", "1"}}},
    {"timeTables", {{{"name", std::filesystem::path(path).stem().string()}, {"duration", t->frame_count}, {"timeTableHeaders", {{{"fieldId", kCellField}, {"names", names}}}}, {"fields", {{{"fieldId", kCellField}, {"tracks", tracks}}}}}}},
    {"version", 5},
  };
  std::ofstream f(path, std::ios::binary);
  f << kHeader << '\n' << j.dump(2, ' ', false, nlohmann::json::error_handler_t::replace) << '\n';
  f.close();
  return (bool)f;
}

std::unique_ptr<PaintEdit> import_xdts(PaintDocument& d, const std::string& path, std::string* error) {
  const auto fail = [&](const char* why) -> std::unique_ptr<PaintEdit> {
    if(error) *error = why;
    return nullptr;
  };
  std::ifstream f(path, std::ios::binary);
  if(!f) return fail("タイムシートを開けません");
  const std::string text((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  int duration = 0;
  std::vector<Column> columns;
  try {
    columns = parse(text, duration);
  } catch(const nlohmann::json::exception&) {
    return fail("XDTSとして読めません");
  }
  if(columns.empty()) return fail("セルの列がありません");
  const auto lock = d.lock();
  if(d.busy()) return fail("操作中は読み込めません");

  std::vector<std::unique_ptr<PaintEdit>> edits;
  const auto push = [&](std::unique_ptr<PaintEdit> e) {
    if(e) edits.push_back(std::move(e));
  };
  push(d.set_timeline(d.timeline() ? d.timeline()->fps : 24, duration));
  // parentの子からnameを探し、無ければ一番上に作る。作れなければ0
  const auto child = [&](LayerId parent, const std::string& name, LayerKind kind, const std::unordered_set<LayerId>& used) -> LayerId {
    for(const auto& c : d.find(parent)->children)
      if(c.name == name && !used.count(c.id) && (kind != LayerKind::AnimationFolder || c.kind == kind)) return c.id;
    const int top = (int)d.find(parent)->children.size();
    auto e        = d.insert_layer(parent, top, name, kind);
    if(!e) return 0;
    push(std::move(e));
    return d.find(parent)->children[top].id;
  };
  std::unordered_set<LayerId> used; // 同じ名前の列は別々のフォルダーにする
  std::vector<CelTrack> imported;
  for(const Column& c : columns) {
    // 入れ子のアニメーションフォルダーも名前で探す
    LayerId folder = 0;
    for(const auto& row : d.rows()) {
      const PaintLayer* L = d.find(row.id);
      if(L->kind == LayerKind::AnimationFolder && L->name == c.name && !used.count(row.id)) folder = row.id; // 下の方を先に使う
    }
    if(!folder) folder = child(kRootLayer, c.name, LayerKind::AnimationFolder, used);
    if(!folder) continue;
    used.insert(folder);
    PaintTimeline cels; // 昇順と重複の扱いはset_exposureに任せる
    for(const auto& [frame, name] : c.cels) {
      const LayerId cel = name.empty() ? kEmptyCel : child(folder, name, LayerKind::Raster, {});
      if(cel) cels.set_exposure(folder, frame, cel);
    }
    if(cels.tracks.empty()) cels.tracks.push_back({folder, {}});
    CelTrack track = std::move(cels.tracks.front());
    // 先頭の空セルは指定が無いのと同じ
    if(!track.exposures.empty() && track.exposures.front().start == 0 && track.exposures.front().cel == kEmptyCel) track.exposures.erase(track.exposures.begin());
    imported.push_back(std::move(track));
  }
  PaintTimeline next = *d.timeline();
  for(CelTrack& track : imported) {
    std::erase_if(next.tracks, [&](const CelTrack& t) { return t.folder == track.folder; });
    if(!track.exposures.empty()) next.tracks.push_back(std::move(track));
  }
  push(d.edit_timeline("タイムシートを読み込み", std::move(next)));
  if(edits.empty()) return fail("タイムシートの内容は今と同じです");
  return std::make_unique<GroupEdit>(d, "タイムシートを読み込み", std::move(edits));
}

} // namespace mu
