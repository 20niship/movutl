// エフェクトプラグイン(plugins/effects/)の共通部品。1プラグイン=1つの.msoに複数のフィルタを入れる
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

// パラメータ1個の定義。num()=数値、color()=色(RGBA)、check()=ON/OFF、choice()=選択肢("A|B|C"、値は0始まりの番号)
enum class Kind { Num, Color, Check, Choice };
struct Param {
  const char* name;
  const char* label;
  Kind kind;
  float def, min, max, speed;
  mu::Vec4b color;
  const char* items;
};
inline Param num(const char* name, const char* label, float def, float min, float max, float speed = 1.0f) { return {name, label, Kind::Num, def, min, max, speed, mu::Vec4b(0, 0, 0, 0), ""}; }
inline Param color(const char* name, const char* label, uint8_t r, uint8_t g, uint8_t b, uint8_t a = 255) { return {name, label, Kind::Color, 0, 0, 0, 1, mu::Vec4b(r, g, b, a), ""}; }
inline Param check(const char* name, const char* label, bool def) { return {name, label, Kind::Check, def ? 1.0f : 0.0f, 0, 1, 1, mu::Vec4b(0, 0, 0, 0), ""}; }
inline Param choice(const char* name, const char* label, int def, const char* items) { return {name, label, Kind::Choice, (float)def, 0, (float)std::count(items, items + std::strlen(items), '|'), 1, mu::Vec4b(0, 0, 0, 0), items}; }

inline float get(const Prop& p, const char* name, float def) { return cutil::get_or<float>(p, name, def); }
inline Vec4b get_color(const Prop& p, const char* name, Vec4b def) { return cutil::get_or<Vec4b>(p, name, def); }

inline bool get_check(const Prop& p, const char* name, bool def) { return cutil::get_or<bool>(p, name, def); }
inline int get_choice(const Prop& p, const char* name, int def) { return cutil::get_or<int32_t>(p, name, def); }

// このプラグインのフィルタの分類名。init関数の先頭で1回設定する
inline const char*& category() {
  static const char* c = "";
  return c;
}

// オブジェクト開始からの経過秒(時間で動くエフェクト用)
inline float time_sec(const FilterInData* f) {
  const float fps  = f->compo && f->compo->framerate > 0 ? f->compo->framerate : 30.0f;
  const int fstart = f->entt && f->entt->fstart_ >= 0 ? f->entt->fstart_ : 0;
  return (f->frame - fstart) / fps;
}

// Imageの画素を直接指すcv::Mat(RGBA, コピーなし)。サイズを変える場合は結果を store() で書き戻すこと
inline cv::Mat view(Image* img) { return cv::Mat((int)img->height, (int)img->width, CV_8UC4, img->data()); }

// CV_8UC4の結果を書き戻す(サイズが変わってもよい)。
// Image::set_cv_img はプラグインから呼ばない: image.cpp経由で非PICのTracyClientまで引き込まれ、.msoのリンクに失敗する
inline void store(Image* img, const cv::Mat& src) {
  cv::Mat keep = src.data == reinterpret_cast<uint8_t*>(img->data()) ? src.clone() : src; // 自分自身を指していたら退避
  img->resize(keep.cols, keep.rows);
  cv::Mat dst = view(img);
  keep.copyTo(dst);
  img->has_alpha = true;
  img->dirty();
}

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
  auto& t    = tables.back();
  t.guid     = guid;
  t.flag     = mu::FilterDefault;
  t.name     = cutil::Str(name);
  t.info     = cutil::Str(info);
  t.fn_proc  = proc;
  t.category = category();
  for(const auto& q : params) {
    auto field = [&](const cutil::PropInfo* type) -> cutil::PropInfo::Field& {
      t.props.fields.push_back(cutil::PropInfo::Field(q.name, 0, type));
      auto& f = t.props.fields.back();
      f.set_label(q.label);
      f.min_value  = q.min;
      f.max_value  = q.max;
      f.drag_speed = q.speed;
      return f;
    };
    switch(q.kind) {
      case Kind::Color:
        field(cutil::prop_info_of<mu::Vec4b>());
        t.defaults.set<mu::Vec4b>(q.name, q.color);
        break;
      case Kind::Num:
        field(cutil::prop_info_of<float>());
        t.defaults.set<float>(q.name, q.def);
        break;
      case Kind::Check:
        field(cutil::prop_info_of<bool>()).widget = cutil::PropWidget::Checkbox;
        t.defaults.set<bool>(q.name, q.def > 0.5f);
        break;
      case Kind::Choice: {
        auto& f  = field(cutil::prop_info_of<int32_t>());
        f.widget = cutil::PropWidget::Combo;
        f.set_desc(q.items);
        t.defaults.set<int32_t>(q.name, (int32_t)q.def);
        break;
      }
    }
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
