#include <filesystem>
#include <movutl/app/app_impl.hpp>
#include <movutl/asset/config.hpp>
#include <movutl/core/logger.hpp>
#include <movutl/paint/stroke_registry.hpp>
#include <movutl/plugin/plugin.hpp>

#ifdef MOVUTL_PLATFORM_WINDOWS
#include <windows.h>
#elif defined(MOVUTL_PLATFORM_MACOS) or defined(MOVUTL_PLATFORM_LINUX)
#include <dlfcn.h>
#else
#error "Unsupported platform"
#endif

namespace mu {
namespace detail {

namespace fs = std::filesystem;

void activate_all_plugins() {
  auto app = AppMain::Get();
  for(auto& p : app->input_plugins)
    if(p.fn_init) p.fn_init();
  for(auto& p : app->filters)
    if(p.fn_init) p.fn_init(nullptr, nullptr, &p.props, &p.defaults);
  for(auto& p : app->output_plugins)
    if(p.fn_init) p.fn_init(&p.props, &p.defaults);
}

void init_external_plugins() {
  static bool loaded = false;
  if(loaded) return; // 複数箇所から呼ばれても二重ロードしない
  loaded = true;

  // xxx.mso ファイルを読み込む
  auto search_paths = Config::Get()->plugin_paths;
  for(const auto& path : search_paths) {
    if(!fs::exists(path) || !fs::is_directory(path)) continue;
    for(const auto& entry : fs::directory_iterator(path)) {
      if(!entry.is_regular_file() || !entry.path().string().ends_with(".mso")) continue;
      LOG_F(1, "Loading plugin: %s", entry.path().string().c_str());
      register_plugin(entry.path().string());
    }
  }
}

bool abi_register_input_plugin(const InputPluginTable* t) {
  if(t == nullptr) return false;
  AppMain::Get()->input_plugins.push_back(*t);
  return true;
}

bool abi_register_filter_plugin(const FilterPluginTable* t) {
  if(t == nullptr) return false;
  AppMain::Get()->add_filter(*t);
  return true;
}

bool abi_register_output_plugin(const OutputPluginTable* t) {
  if(t == nullptr) return false;
  AppMain::Get()->output_plugins.push_back(*t);
  return true;
}

bool abi_register_stroke_plugin(const StrokePluginTable* t) {
  if(t == nullptr) return false;
  if(t->abi != kStrokeAbi) { // 他のメンバーは読まない(古い配置かもしれない)
    LOG_F(WARNING, "ブラシプラグインのビルドが古いため登録しません。再ビルドしてください");
    return false;
  }
  StrokePluginTable copy = *t;
  if(copy.fn_init) copy.fn_init(&copy.props, &copy.defaults);
  return StrokeRegistry::Get().register_type(copy);
}

bool abi_register_tip_plugin(const TipPluginTable* t) {
  if(t == nullptr) return false;
  return TipRegistry::Get().register_type(*t);
}

} // namespace detail

bool register_plugin(const std::string& path) {
  // プラグインを読み込む
  AddonLibraryModuleT mod = nullptr;
#ifdef MOVUTL_PLATFORM_WINDOWS
  mod = LoadLibraryA(path.c_str());
#else
  mod = dlopen(path.c_str(), RTLD_LAZY);
#endif

  if(mod == nullptr) {
    // プラグインの読み込みに失敗
    LOG_F(ERROR, "Failed to load plugin: %s", path.c_str());
    return false;
  }

  // プラグインのエントリーポイントを取得
  detail::PluginEntryPointType entry = nullptr;
#ifdef MOVUTL_PLATFORM_WINDOWS
  entry = (PluginEntryPointType)GetProcAddress(mod, "plugin_entry");
#else
  entry = (detail::PluginEntryPointType)dlsym(mod, "plugin_entry");
#endif

  if(entry == nullptr) {
    LOG_F(ERROR, "Failed to find plugin entry point: %s", path.c_str());
    return false;
  }

  // プラグインのエントリーポイントを実行
  ABIContext abi = detail::make_abi();
  detail::PluginData data;
  entry(&abi, &data.table);
  if(data.table.plugin_init) data.table.plugin_init(&abi);
  data.mod   = mod;
  data.entry = entry;
  detail::AppMain::Get()->plugins.push_back(data);
  return true;
}

} // namespace mu
