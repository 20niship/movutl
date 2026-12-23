// エフェクトプラグイン(plugins/fx_*)の共通部品。1プラグイン=1つの.msoに複数のフィルタを入れる
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <initializer_list>
#include <opencv2/opencv.hpp>

#include <movutl/asset/composition.hpp>
#include <movutl/asset/entity.hpp>
#include <movutl/asset/image.hpp>
#include <movutl/plugin/abi.h>
#include <movutl/plugin/filter.hpp>
#include <movutl/plugin/plugin.hpp>

namespace fx {

using cutil::Prop;
using mu::FilterInData;
using mu::Image;
using mu::Vec4b;
using ProcFn = bool (*)(void* fp, FilterInData* fpip, const Prop& p);

// パラメータ1個の定義。num()=数値、color()=色(RGBA)
struct Param {
  const char* name;
  const char* label;
  bool is_color;
  float def, min, max, speed;
  Vec4b color;
};
inline Param num(const char* name, const char* label, float def, float min, float max, float speed = 1.0f) { return {name, label, false, def, min, max, speed, Vec4b(0, 0, 0, 0)}; }
inline Param color(const char* name, const char* label, uint8_t r, uint8_t g, uint8_t b, uint8_t a = 255) { return {name, label, true, 0, 0, 0, 1, Vec4b(r, g, b, a)}; }

inline float get(const Prop& p, const char* name, float def) { return cutil::get_or<float>(p, name, def); }
inline Vec4b get_color(const Prop& p, const char* name, Vec4b def) { return cutil::get_or<Vec4b>(p, name, def); }

// オブジェクト開始からの経過秒(時間で動くエフェクト用)
inline float time_sec(const FilterInData* f) {
  const float fps  = f->compo && f->compo->framerate > 0 ? f->compo->framerate : 30.0f;
  const int fstart = f->entt && f->entt->fstart_ >= 0 ? f->entt->fstart_ : 0;
  return (f->frame - fstart) / fps;
}

// Imageの画素を直接指すcv::Mat(RGBA, コピーなし)。サイズを変える場合はclone()してから set_cv_img すること
inline cv::Mat view(Image* img) { return cv::Mat((int)img->height, (int)img->width, CV_8UC4, img->data()); }

// 決定的な乱数(0..1)。同じ引数なら常に同じ値
inline float hash01(int x, int y = 0, int seed = 0) {
  uint32_t h = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u + (uint32_t)seed * 2246822519u;
  h          = (h ^ (h >> 13)) * 1274126177u;
  return (float)((h ^ (h >> 16)) & 0xffffff) / (float)0xffffff;
}

// フィルタを登録する。guidはプラグインごとに決めた範囲から重ならないように割り当てる
inline void add(mu::ABIContext* abi, uint64_t guid, const char* name, const char* info, std::initializer_list<Param> params, ProcFn proc) {
  static std::deque<mu::FilterPluginTable> tables;
  tables.emplace_back();
  auto& t   = tables.back();
  t.guid    = guid;
  t.flag    = mu::FilterDefault;
  t.name    = cutil::Str(name);
  t.info    = cutil::Str(info);
  t.fn_proc = proc;
  for(const auto& q : params) {
    if(q.is_color) {
      t.props.fields.push_back(cutil::PropInfo::Field(q.name, 0, cutil::prop_info_of<Vec4b>()));
      t.defaults.set<Vec4b>(q.name, q.color);
    } else {
      t.props.fields.push_back(cutil::PropInfo::Field(q.name, 0, cutil::prop_info_of<float>()));
      t.props.fields.back().min_value  = q.min;
      t.props.fields.back().max_value  = q.max;
      t.props.fields.back().drag_speed = q.speed;
      t.defaults.set<float>(q.name, q.def);
    }
    t.props.fields.back().set_label(q.label);
  }
  abi->register_filter_plugin(&t);
}

} // namespace fx

// プラグインの入口を定義する。init_fnは void(mu::ABIContext*) で、中で fx::add を呼ぶ
#define FX_PLUGIN(title, desc, init_fn)                                                                                                                                                                                                                                                                    \
  extern "C" void plugin_entry(mu::ABIContext*, mu::PluginTable* table) {                                                                                                                                                                                                                                  \
    std::memset(table, 0, sizeof(*table));                                                                                                                                                                                                                                                                 \
    std::strncpy(table->name, title, sizeof(table->name) - 1);                                                                                                                                                                                                                                             \
    std::strncpy(table->description, desc, sizeof(table->description) - 1);                                                                                                                                                                                                                                \
    table->plugin_init = &init_fn;                                                                                                                                                                                                                                                                         \
    table->plugin_exit = [](mu::ABIContext*) {};                                                                                                                                                                                                                                                           \
  }
