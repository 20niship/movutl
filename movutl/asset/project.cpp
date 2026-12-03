#include <algorithm>
#include <cutil/prop_io.hpp>
#include <filesystem>
#include <fstream>
#include <movutl/asset/composition.hpp>
#include <movutl/asset/paint.hpp>
#include <movutl/asset/project.hpp>
#include <movutl/core/logger.hpp>
#include <movutl/core/prop_types.hpp>
#include <movutl/paint/paint_cache.hpp>
#include <set>
#include <sstream>
#include <stdexcept>

namespace mu {

void (*Project::quiesce_hook_)() = nullptr;

namespace {
// prop_info_of<T>()は初回呼び出し時にレジストリへ自動登録される(遅延)。JSONは型名で引き直すため、未登録の型のフィールドは黙って読み飛ばされ、
// 起動直後にLoadするとstd::string(動画のパス等)が復元されない。読み込み前に保存に現れる型を全て登録しておく
void register_saved_prop_types() {
  (void)cutil::prop_info_of<bool>();
  (void)cutil::prop_info_of<int32_t>();
  (void)cutil::prop_info_of<uint32_t>();
  (void)cutil::prop_info_of<uint8_t>();
  (void)cutil::prop_info_of<float>();
  (void)cutil::prop_info_of<std::string>();
  (void)cutil::prop_info_of<Vec2>();
  (void)cutil::prop_info_of<Vec3>();
  (void)cutil::prop_info_of<Vec4>();
  (void)cutil::prop_info_of<Vec4b>();
}

// cutilのパーサは途中で切れたJSONも読めた分だけ受け付けるので、文字列外の括弧が末尾でちょうど閉じることを先に確かめる
// (厳密なJSONパーサは旧ファイルに入り得るnanや不正なUTF-8を弾くので使わない)
bool is_complete_object(const std::string& s) {
  const size_t begin = s.find_first_not_of(" \t\r\n"), end = s.find_last_not_of(" \t\r\n");
  if(begin == std::string::npos || s[begin] != '{') return false;
  int depth      = 0;
  bool in_string = false;
  for(size_t i = begin; i <= end; i++) {
    const char c = s[i];
    if(in_string) {
      if(c == '\\')
        i++;
      else if(c == '"')
        in_string = false;
    } else if(c == '"') {
      in_string = true;
    } else if(c == '{' || c == '[') {
      depth++;
    } else if(c == '}' || c == ']') {
      if(--depth == 0) return i == end;
    }
  }
  return false;
}

// pj(空の状態)へjsの内容を読み込む。壊れていれば例外
void load_into(Project* pj, const cutil::Prop& js, const std::string& path) {
  pj->output_path   = cutil::get_or<std::string>(js, "output_path", "");
  pj->main_comp_idx = cutil::get_or<int32_t>(js, "main_comp_idx", 0);

  int32_t entity_count = cutil::get_or<int32_t>(js, "entity_count", 0);
  for(int32_t i = 0; i < entity_count; i++) Entity::fromSaveProps(js.get_child(("entity_" + std::to_string(i)).c_str()));

  for(auto& e : pj->entities)
    if(e->getType() == EntityType_Paint) {
      auto* paint  = static_cast<PaintEntt*>(e.get());
      paint->path_ = paint_absolute_path(paint->path_, path);
    }

  // 旧ファイルは画像のguidが全て0。0/重複のguidは、タイムラインに置かれたEntityを保存順に1回ずつ割り当てる
  // ponytail: 対応関係はファイルに残っていないので、削除済みの画像や未保存だった図形があるとレイヤーがずれ得る
  std::set<const Entity*> used;
  auto resolve = [&](int32_t guid) -> Ref<Entity> {
    const bool ambiguous = guid == 0 || std::count_if(pj->entities.begin(), pj->entities.end(), [&](auto& e) { return e->guid_ == (uint64_t)guid; }) > 1;
    for(auto& e : pj->entities) {
      if(e->guid_ != (uint64_t)guid) continue;
      if(ambiguous && (e->fstart_ < 0 || !used.insert(e.get()).second)) continue;
      return e;
    }
    return nullptr;
  };

  int32_t compo_count = cutil::get_or<int32_t>(js, "compo_count", 0);
  if(compo_count <= 0) throw std::runtime_error("コンポジションがありません");
  for(int32_t ci = 0; ci < compo_count; ci++) {
    const auto& cp = js.get_child(("compo_" + std::to_string(ci)).c_str());
    auto cmp       = cutil::make_ref<Composition>();
    if(cp.contains("props")) cmp->setProps(cp.get_child("props"));

    int32_t layer_count = cutil::get_or<int32_t>(cp, "layer_count", 0);
    for(int32_t li = 0; li < layer_count; li++) {
      const auto& lp = cp.get_child(("layer_" + std::to_string(li)).c_str());
      TrackLayer layer;
      if(lp.contains("props")) layer.setProps(lp.get_child("props"));

      int32_t entt_count = cutil::get_or<int32_t>(lp, "entt_count", 0);
      for(int32_t ei = 0; ei < entt_count; ei++) {
        if(auto e = resolve(cutil::get_or<int32_t>(lp, ("entt_guid_" + std::to_string(ei)).c_str(), 0))) layer.entts.push_back(e);
      }
      cmp->layers.push_back(layer);
    }
    pj->compos_.push_back(cmp);
  }
  if(pj->main_comp_idx < 0 || pj->main_comp_idx >= compo_count) pj->main_comp_idx = 0;

  std::set<uint64_t> seen; // 次の保存からは一意になるように振り直す
  for(auto& e : pj->entities)
    if(e->guid_ == 0 || !seen.insert(e->guid_).second) e->guid_ = Project::NextEntityGuid();
}
} // namespace

void Project::SetWorkerQuiesceHook(void (*fn)()) { quiesce_hook_ = fn; }

void Project::New(int width, int height, int fps) {
  if(quiesce_hook_) quiesce_hook_();
  auto pj = Project::Get();
  pj->compos_.clear();
  pj->entities.clear();
  pj->path.clear(); // 残すと次の保存で元のファイルを新規プロジェクトで上書きする
  pj->output_path.clear();

  pj->compos_.push_back(cutil::make_ref<Composition>("Main", width, height, fps));
  pj->main_comp_idx = 0;
}

Composition* Project::AddComposition(const char* name, int width, int height, int fps) {
  auto pj   = Project::Get();
  auto cmp  = cutil::make_ref<Composition>(name, width, height, fps);
  cmp->flag = (Composition::Flag)(cmp->flag | Composition::setting_dialog);
  pj->compos_.push_back(cmp);
  return cmp.get();
}

Composition* Project::GetActiveCompo() {
  auto pj = Project::Get();
  if(pj->main_comp_idx < 0 || pj->main_comp_idx >= pj->compos_.size()) return nullptr;
  return pj->compos_[pj->main_comp_idx].get();
}

void Project::SetActiveCompo(int idx) {
  auto pj           = Project::Get();
  pj->main_comp_idx = idx;
}

void Project::RemoveComposition(uint32_t guid) {
  auto pj = Project::Get();
  if(pj->compos_.size() <= 1) {
    LOG_F(WARNING, "Project::RemoveComposition: 最後の1個は削除できません(guid=%u)", guid);
    return;
  }
  for(int i = 0; i < (int)pj->compos_.size(); i++) {
    if(pj->compos_[i]->guid != guid) continue;
    if(i < pj->main_comp_idx)
      pj->main_comp_idx--;
    else if(i == pj->main_comp_idx)
      pj->main_comp_idx = 0;
    pj->compos_.erase(pj->compos_.begin() + i);
    return;
  }
}

uint64_t Project::NextEntityGuid() {
  uint64_t max = 0;
  for(auto& e : Project::Get()->entities) max = std::max(max, e->guid_);
  return max + 1;
}

void Project::AddEntity(const Ref<Entity>& e) {
  MU_ASSERT(e);
  e->guid_ = NextEntityGuid();
  Project::Get()->entities.push_back(e);
}

bool Project::Save(const char* path) {
  auto pj      = Project::Get();
  auto save_to = path ? std::string(path) : pj->path;
  if(save_to.empty()) {
    LOG_F(ERROR, "Project::Save: 保存先が未設定です");
    return false;
  }

  // 参照先の保存に失敗したまま、プロジェクトだけを保存しない
  for(auto& e : pj->entities)
    if(e->getType() == EntityType_Paint && !static_cast<PaintEntt*>(e.get())->save_document(save_to.c_str())) return false;

  cutil::Prop js;
  js.set<std::string>("output_path", pj->output_path);
  js.set<int32_t>("main_comp_idx", pj->main_comp_idx);

  js.set<int32_t>("entity_count", (int32_t)pj->entities.size());
  for(size_t i = 0; i < pj->entities.size(); i++) {
    cutil::Prop ep = pj->entities[i]->getSaveProps();
    if(pj->entities[i]->getType() == EntityType_Paint) {
      cutil::Prop props = ep.get_child("props");
      props.set<std::string>("path_", paint_relative_path(static_cast<PaintEntt*>(pj->entities[i].get())->path_, save_to));
      ep.set_child("props", props);
    }
    js.set_child(("entity_" + std::to_string(i)).c_str(), ep);
  }

  js.set<int32_t>("compo_count", (int32_t)pj->compos_.size());
  for(size_t ci = 0; ci < pj->compos_.size(); ci++) {
    const auto& cmp = *pj->compos_[ci];
    cutil::Prop cp;
    cp.set_child("props", cmp.getProps());

    cp.set<int32_t>("layer_count", (int32_t)cmp.layers.size());
    for(size_t li = 0; li < cmp.layers.size(); li++) {
      const auto& layer = cmp.layers[li];
      cutil::Prop lp;
      lp.set_child("props", layer.getProps());
      lp.set<int32_t>("entt_count", (int32_t)layer.entts.size());
      for(size_t ei = 0; ei < layer.entts.size(); ei++) lp.set<int32_t>(("entt_guid_" + std::to_string(ei)).c_str(), (int32_t)layer.entts[ei]->guid_);
      cp.set_child(("layer_" + std::to_string(li)).c_str(), lp);
    }
    js.set_child(("compo_" + std::to_string(ci)).c_str(), cp);
  }

  std::string out;
  cutil::prop_dump_json(js, out);
  // 保存先を直接truncateすると書込失敗でファイルが壊れるので、一時ファイルを書ききってから差し替える
  // ponytail: fsyncしないので電源断までは守れない。必要になったらOS別のfsyncを足す
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::path target = save_to;
  if(fs::is_symlink(target, ec)) target = fs::weakly_canonical(target, ec); // リンク自体を実ファイルに置き換えない
  fs::path tmp = target;
  tmp += ".tmp";
  std::ofstream ofs(tmp);
  ofs << out;
  ofs.close();
  bool ok = !ofs.fail();
  if(ok) {
    const auto st = fs::status(target, ec);
    if(fs::exists(st)) fs::permissions(tmp, st.permissions(), ec); // 元のパーミッションを引き継ぐ
    fs::rename(tmp, target, ec);
    ok = !ec;
  }
  if(!ok) {
    LOG_F(ERROR, "Project::Save: 書き込めませんでした: %s", save_to.c_str());
    fs::remove(tmp, ec);
    return false;
  }
  pj->path = save_to;
  return true;
}

bool Project::Load(const char* path) {
  MU_ASSERT(path != nullptr);
  register_saved_prop_types();
  std::ifstream ifs(path);
  std::stringstream ss;
  ss << ifs.rdbuf();
  const std::string text = ss.str();
  if(!ifs || !is_complete_object(text)) {
    LOG_F(ERROR, "Project::Load: 読み込めないか壊れたファイルです: %s", path);
    return false;
  }

  if(quiesce_hook_) quiesce_hook_();
  auto pj = Project::Get();
  // Entity::fromSaveProps()は現在のプロジェクトへ登録するので、退避してから読み込み、失敗したら戻す
  std::vector<Ref<Entity>> old_entities;
  std::vector<Ref<Composition>> old_compos;
  old_entities.swap(pj->entities);
  old_compos.swap(pj->compos_);
  const std::string old_output = pj->output_path;
  const int old_comp_idx       = pj->main_comp_idx;
  try {
    cutil::Prop js;
    if(!cutil::prop_load_json(js, text)) throw std::runtime_error("JSONを解釈できません");
    load_into(pj, js, path);
  } catch(const std::exception& e) {
    LOG_F(ERROR, "Project::Load: %s: %s", path, e.what());
    pj->entities.swap(old_entities);
    pj->compos_.swap(old_compos);
    pj->output_path   = old_output;
    pj->main_comp_idx = old_comp_idx;
    return false;
  }
  pj->path = path;
  return true;
}

Project* Project::singleton_ = nullptr;

} // namespace mu
