#include <algorithm>
#include <cmath>
#include <cutil/prop_io.hpp>
#include <filesystem>
#include <fstream>
#include <movutl/paint/brush_library.hpp>
#include <nlohmann/json.hpp>

namespace mu {

namespace {

// 保存するBrushSettingsの項目と読み込み時の範囲。dumpとloadで共有する
template <class S, class F> void for_each_field(S& s, F&& f) {
  f("engine", s.engine);
  f("size", s.size, 0.1, kBrushSizeMax);
  f("hardness", s.hardness, 0, 1);
  f("opacity", s.opacity, 0, 1);
  f("spacing", s.spacing, 0, 10);
  f("pressure_size", s.pressure_size);
  f("pressure_opacity", s.pressure_opacity);
  f("tip_name", s.tip_name);
  f("texture_scale", s.texture.scale, 0.01, 100);
  f("texture_depth", s.texture.depth, 0, 1);
  f("angle", s.angle, -100, 100);
  f("angle_follow", s.angle_follow);
  f("size_jitter", s.size_jitter, 0, 1);
  f("scatter", s.scatter, 0, 10);
  f("seed", s.seed, 0, 4294967295.0);
  f("stabilization", s.stabilization, 0, 100);
  f("airbrush_rate", s.airbrush_rate, 0, 100);
  f("pattern_scale", s.pattern_scale, 0.01, 100);
  f("tone_pitch", s.tone_pitch, 1, 1000);
  f("tone_angle", s.tone_angle, -100, 100);
  f("particle_count", s.particle_count, 0, 100);
  f("particle_size", s.particle_size, 0, 10);
  f("water_mix", s.water_mix, 0, 1);
  f("edge_darkening", s.edge_darkening, 0, 1);
  f("size_curve", s.size_curve, -1, 2);
  f("opacity_curve", s.opacity_curve, -1, 2);
  f("flow", s.flow, 0, 1);
  f("antialias", s.antialias, 0, 3);
  f("blend", s.blend, Blend_Alpha, Blend_HardLight);
  f("taper_in", s.taper_in, 0, 10000);
  f("taper_out", s.taper_out, 0, 10000);
  f("tip_file", s.tip_file);
  f("texture_file", s.texture_file);
}

nlohmann::json to_json(const BrushSettings& s) {
  nlohmann::json j;
  for_each_field(s, [&](const char* k, const auto& v, auto...) { j[k] = v; });
  std::string params;
  if(cutil::prop_dump_json(s.params, params)) j["params"] = params;
  return j;
}

// 無い項目は既定値。型が違えば例外、範囲外の数値は丸める
BrushSettings from_json(const nlohmann::json& j) {
  BrushSettings s;
  for_each_field(s, [&](const char* k, auto& v, auto... range) {
    using T = std::remove_reference_t<decltype(v)>;
    if constexpr(sizeof...(range) == 0) {
      v = j.value(k, v);
    } else {
      const auto [lo, hi] = std::pair<double, double>(range...);
      if constexpr(std::is_same_v<T, BrushCurve>) {
        const auto a = j.value(k, std::vector<double>());
        if(a.size() != v.size()) return;
        for(size_t i = 0; i < v.size(); i++) v[i] = (float)std::clamp(a[i], i % 2 ? lo : 0.0, i % 2 ? hi : 1.0); // xは0〜1
      } else if(j.contains(k)) {
        const double d = j.at(k).template get<double>(); // 整数型へ直接読むと範囲外が未定義動作になる
        if(!std::isfinite(d)) return;
        if constexpr(std::is_enum_v<T>)
          v = static_cast<T>((int)std::clamp(d, lo, hi));
        else
          v = static_cast<T>(std::clamp(d, lo, hi));
      }
    }
  });
  const std::string params = j.value("params", std::string());
  if(!params.empty()) cutil::prop_load_json(s.params, params);
  return s;
}

nlohmann::json to_json(const BrushPreset& p) {
  nlohmann::json j = {{"name", p.name}, {"group", p.group}, {"tool", p.tool}, {"pattern_file", p.pattern_file}, {"initial", to_json(p.initial)}, {"current", to_json(p.current)}};
  if(p.shown) j["shown"] = *p.shown;
  return j;
}

BrushPreset preset_from_json(const nlohmann::json& e) {
  BrushPreset p;
  p.name    = e.at("name").get<std::string>();
  p.tool    = e.at("tool").get<std::string>();
  p.group   = e.value("group", std::string());
  p.initial = from_json(e.at("initial"));
  p.current = from_json(e.at("current"));
  if(e.contains("shown")) p.shown = e.at("shown").get<std::set<std::string>>();
  p.set_pattern(e.value("pattern_file", std::string()));
  return p;
}

// 書き込みに失敗しても既存のファイルを壊さない
bool write_file(const std::string& path, const std::string& text) {
  const std::string tmp = path + ".tmp";
  std::ofstream f(tmp, std::ios::binary);
  if(!f) return false;
  f << text;
  f.close();
  std::error_code ec;
  if(f) std::filesystem::rename(tmp, path, ec);
  if(f && !ec) return true;
  std::filesystem::remove(tmp, ec);
  return false;
}

// UTF-8でないファイル名等が混ざっても例外にしない
std::string dump_text(const nlohmann::json& j) { return j.dump(2, ' ', false, nlohmann::json::error_handler_t::replace); }

// ツールプロパティに最初から出す項目
const std::set<std::string>& standard_items() {
  static const std::set<std::string> s = {"size", "hardness", "opacity", "spacing", "stabilization", "pressure_size", "pressure_opacity", "airbrush_rate", "water_mix", "edge_darkening", "tone_pitch", "tone_angle", "particle_count", "particle_size", "pattern_scale"};
  return s;
}

} // namespace

void BrushPreset::set_pattern(const std::string& file) {
  pattern_file    = file;
  initial.pattern = current.pattern = brush_asset(file);
}

bool BrushPreset::shows(const std::string& item) const { return (shown ? *shown : standard_items()).count(item) > 0; }

void BrushPreset::set_shown(const std::string& item, bool show) {
  if(shows(item) == show) return;
  if(!shown) shown = standard_items();
  if(show)
    shown->insert(item);
  else
    shown->erase(item);
}

std::vector<Vec4b> default_color_set() {
  std::vector<Vec4b> v;
  for(const uint32_t c : {0x000000, 0x404040, 0x808080, 0xbfbfbf, 0xffffff, 0xe60012, 0xf39800, 0xfff100, 0x8fc31f, 0x009944, 0x009e96, 0x00a0e9, 0x0068b7, 0x1d2088, 0x920783, 0xe4007f,
                          0xfbdac8, 0xf6b894, 0xd99066, 0xa0603c, 0x6a3b24, 0xf5b2b2, 0xfcd7a1, 0xfff9b1, 0xc8e2b1, 0xaadcd8, 0xa0d8ef, 0xa5aad4, 0xcfa7cd, 0x7d0000, 0x00480f, 0x001c58})
    v.push_back(Vec4b{(unsigned char)(c >> 16), (unsigned char)(c >> 8), (unsigned char)c, 255});
  return v;
}

BrushLibrary BrushLibrary::standard() {
  BrushLibrary lib;
  auto add = [&](const char* tool, const char* group, const char* name, const char* engine, float size, float hardness, float opacity) -> BrushPreset& {
    BrushPreset p;
    p.name             = name;
    p.group            = group;
    p.tool             = tool;
    p.initial.engine   = engine;
    p.initial.size     = size;
    p.initial.hardness = hardness;
    p.initial.opacity  = opacity;
    p.reset();
    lib.presets.push_back(std::move(p));
    return lib.presets.back();
  };
  // 初期値と現在値の両方に反映する
  auto both = [](BrushPreset& p, auto&& f) {
    f(p.initial);
    p.reset();
  };

  add("pen", "ペン", "Gペン", "paint", 10, 1.0f, 1.0f);
  both(add("pencil", "鉛筆", "鉛筆", "paint", 4, 0.6f, 0.8f), [](BrushSettings& s) {
    s.pressure_size    = false;
    s.pressure_opacity = true;
  });
  add("brush", "水彩", "水彩", "watercolor", 40, 0.6f, 0.8f);
  both(add("airbrush", "エアブラシ", "柔らか", "airbrush", 80, 0.0f, 0.15f), [](BrushSettings& s) { s.pressure_size = false; });
  both(add("airbrush", "エアブラシ", "スプレー", "particle", 60, 0.8f, 1.0f), [](BrushSettings& s) {
    s.spacing       = 0.3f;
    s.particle_size = 0.1f;
  });
  both(add("deco", "トーン", "トーン", "tone", 40, 0.8f, 0.5f), [](BrushSettings& s) { s.pressure_size = false; });
  {
    add("deco", "パターン", "パターン", "pattern", 40, 0.8f, 1.0f).set_pattern("pattern_dots.png");
  }
  both(add("eraser", "消しゴム", "硬め", "erase", 30, 1.0f, 1.0f), [](BrushSettings& s) { s.pressure_size = false; });
  return lib;
}

std::vector<BrushPreset*> BrushLibrary::of_tool(const std::string& tool) {
  std::vector<BrushPreset*> v;
  for(auto& p : presets)
    if(p.tool == tool) v.push_back(&p);
  return v;
}

BrushPreset* BrushLibrary::selected(const std::string& tool) {
  const auto v = of_tool(tool);
  if(v.empty()) return nullptr;
  const auto it = selected_.find(tool);
  if(it != selected_.end())
    for(auto* p : v)
      if(p->name == it->second) return p;
  return v.front();
}

bool BrushLibrary::select(const std::string& tool, const std::string& name) {
  for(auto* p : of_tool(tool)) {
    if(p->name != name) continue;
    selected_[tool] = name;
    return true;
  }
  return false;
}

bool BrushLibrary::duplicate(const std::string& tool, const std::string& name) {
  const auto v = of_tool(tool);
  for(auto* p : v) {
    if(p->name != name) continue;
    BrushPreset copy = *p;
    // 名前で選択を覚えるので、ツール内で重複しないようにする
    for(int n = 1;; n++) {
      copy.name = name + " のコピー" + (n > 1 ? " " + std::to_string(n) : "");
      if(std::none_of(v.begin(), v.end(), [&](const BrushPreset* o) { return o->name == copy.name; })) break;
    }
    selected_[tool] = copy.name;
    presets.insert(presets.begin() + (p - presets.data()) + 1, std::move(copy));
    return true;
  }
  return false;
}

bool BrushLibrary::remove(const std::string& tool, const std::string& name) {
  const auto v = of_tool(tool);
  for(size_t i = 0; i < v.size(); i++) {
    if(v[i]->name != name || v.size() <= 1) continue;
    if(selected(tool) == v[i]) selected_[tool] = v[i + 1 < v.size() ? i + 1 : i - 1]->name;
    presets.erase(presets.begin() + (v[i] - presets.data()));
    return true;
  }
  return false;
}

bool BrushLibrary::move(const std::string& tool, const std::string& name, int dir) {
  auto v = of_tool(tool);
  for(auto* p : v) {
    if(p->name != name) continue;
    std::erase_if(v, [&](const BrushPreset* o) { return o->group != p->group; });
    const auto i = std::find(v.begin(), v.end(), p) - v.begin() + (dir < 0 ? -1 : 1);
    if(dir == 0 || i < 0 || i >= (ptrdiff_t)v.size()) return false;
    if(selected_.count(tool) == 0) selected_[tool] = selected(tool)->name; // 未選択(先頭)のまま並びが変わると選択が移る
    std::swap(*p, *v[i]);
    return true;
  }
  return false;
}

bool BrushLibrary::rename(const std::string& tool, const std::string& name, const std::string& to) {
  const auto v = of_tool(tool);
  if(to.empty() || std::any_of(v.begin(), v.end(), [&](const BrushPreset* p) { return p->name == to; })) return false;
  for(auto* p : v) {
    if(p->name != name) continue;
    if(selected(tool) == p) selected_[tool] = to;
    p->name = to;
    return true;
  }
  return false;
}

bool BrushLibrary::export_preset(const std::string& tool, const std::string& name, const std::string& path) const {
  for(const auto& p : presets)
    if(p.tool == tool && p.name == name) return write_file(path, dump_text({{"movutl_subtool", 1}, {"preset", to_json(p)}}));
  return false;
}

std::string BrushLibrary::import_preset(const std::string& path, const std::string& tool, const std::string& group) try {
  std::ifstream f(path, std::ios::binary);
  if(!f) return "";
  const auto j = nlohmann::json::parse(f);
  if(j.at("movutl_subtool") != 1) return "";
  BrushPreset p = preset_from_json(j.at("preset"));
  if(p.name.empty()) return "";
  p.tool = tool;
  if(!group.empty()) p.group = group;
  const auto v           = of_tool(tool);
  const std::string base = p.name;
  for(int n = 2; std::any_of(v.begin(), v.end(), [&](const BrushPreset* o) { return o->name == p.name; }); n++) p.name = base + " " + std::to_string(n);
  presets.push_back(std::move(p));
  selected_[tool] = presets.back().name;
  return presets.back().name;
} catch(const std::exception&) {
  return "";
}

std::string BrushLibrary::dump() const {
  nlohmann::json j;
  j["version"]  = 1;
  j["selected"] = selected_;
  j["presets"]  = nlohmann::json::array();
  for(const auto& p : presets) j["presets"].push_back(to_json(p));
  j["color_set"] = nlohmann::json::array();
  for(const auto& c : color_set) j["color_set"].push_back({c[0], c[1], c[2]});
  return dump_text(j);
}

bool BrushLibrary::save(const std::string& path) const { return write_file(path, dump()); }

bool BrushLibrary::load(const std::string& path) try {
  std::ifstream f(path, std::ios::binary);
  if(!f) return false;
  const auto j = nlohmann::json::parse(f);
  std::vector<BrushPreset> loaded;
  for(const auto& e : j.at("presets")) loaded.push_back(preset_from_json(e));
  auto colors = default_color_set(); // カラーセットが無い版のファイル
  if(j.contains("color_set")) {
    colors.clear();
    for(const auto& c : j.at("color_set")) {
      const auto channel = [&](int i) { return (unsigned char)std::clamp(c.at(i).get<double>(), 0.0, 255.0); };
      colors.push_back(Vec4b{channel(0), channel(1), channel(2), 255});
    }
  }
  auto selected = j.value("selected", std::map<std::string, std::string>());
  presets       = std::move(loaded);
  color_set     = std::move(colors);
  selected_     = std::move(selected);
  return true;
} catch(const std::exception&) { // jsonの型違いや、paramsの壊れた値
  return false;
}

} // namespace mu
