#include <movutl/app/effect_ops.hpp>
#include <movutl/asset/composition.hpp>
#include <mutex>
#include <numeric>

namespace mu {

namespace {
void invalidate(Entity& e) {
  if(auto* comp = e.get_comp()) comp->invalidate_cache_range(e.fstart_, e.fend_);
}
std::vector<int> identity_order(int count) {
  std::vector<int> order(count);
  std::iota(order.begin(), order.end(), 0);
  return order;
}
} // namespace

void add_effect(Entity& e, FilterPluginTable& plugin) {
  FilterParam f;
  f.plg_ = &plugin;
  f.props.add_props(plugin.defaults);
  {
    std::lock_guard<std::mutex> lock(e.mtx);
    e.filters_.push_back(std::move(f));
  }
  invalidate(e);
}

std::vector<int> effect_order_moved(int count, int from, int to) {
  auto order = identity_order(count);
  if(from < 0 || from >= count || to < 0 || to >= count) return order;
  order.erase(order.begin() + from);
  order.insert(order.begin() + to, from);
  return order;
}

std::vector<int> effect_order_duplicated(int count, int index) {
  auto order = identity_order(count);
  if(index >= 0 && index < count) order.insert(order.begin() + index + 1, index);
  return order;
}

std::vector<int> effect_order_removed(int count, int index) {
  auto order = identity_order(count);
  if(index >= 0 && index < count) order.erase(order.begin() + index);
  return order;
}

void reorder_effects(Entity& e, const std::vector<int>& order) {
  {
    std::lock_guard<std::mutex> lock(e.mtx);
    std::vector<FilterParam> next;
    std::vector<bool> used(e.filters_.size(), false);
    for(int i : order) {
      if(i < 0 || i >= (int)e.filters_.size()) continue;
      next.push_back(e.filters_[i]);
      if(used[i]) next.back().instance_state = nullptr; // 音声のDSP状態は複製元と共有しない
      used[i] = true;
    }
    e.filters_ = std::move(next);
  }
  invalidate(e);
}

void reset_effect(Entity& e, int index) {
  if(index < 0 || index >= (int)e.filters_.size()) return;
  {
    std::lock_guard<std::mutex> lock(e.mtx);
    auto& f = e.filters_[index];
    AnimProps props;
    props.add_props(f.plg_->defaults);
    f.props = std::move(props);
  }
  invalidate(e);
}

void reset_effect_param(FilterParam& f, const char* name) {
  AnimProps defaults;
  defaults.add_props(f.plg_->defaults);
  const int src = defaults.index_of(name), dst = f.props.index_of(name);
  if(src >= 0 && dst >= 0) f.props[dst] = defaults[src];
}

} // namespace mu
