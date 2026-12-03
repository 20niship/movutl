#include <cstring>
#include <movutl/paint/stroke.hpp>
#include <movutl/paint/stroke_registry.hpp>
#include <movutl/paint/strokes.hpp>
#include <movutl/raster/blend.hpp>

namespace mu {

Stroke::Stroke(TiledImage* target, const BrushSettings& s) : target_(target), settings_(s), rng_(s.seed ? s.seed : 1) {
  tip_ = s.tip;
  if(!tip_ && !s.tip_file.empty())
    if(auto img = brush_asset(s.tip_file)) tip_ = std::make_shared<ImageTip>(std::move(img));
  if(!tip_ && !s.tip_name.empty()) tip_ = TipRegistry::Get().create(s.tip_name, s.params);
  static constexpr float kAaWidth[] = {0.0f, 0.5f, 1.0f, 2.0f};
  if(!tip_) tip_ = std::make_shared<CircleTip>(s.hardness, kAaWidth[std::clamp(s.antialias, 0, 3)]);
  if(!settings_.texture.img && !s.texture_file.empty()) settings_.texture.img = brush_asset(s.texture_file);
}

void Stroke::feed(const PenSample& p) {
  if(settings_.taper_out <= 0) return add(p);
  // ponytail: 抜きは末尾を遅らせて描く。遅れを見せたくなければ、描いた末尾を戻して描き直す方式にする
  float total = 0;
  if(!held_.empty()) total = held_.back().second + std::hypot(p.x - held_.back().first.x, p.y - held_.back().first.y);
  held_.emplace_back(p, total);
  while(total - held_.front().second >= settings_.taper_out) { // 最後の1点は残る(差が0)
    add(held_.front().first);
    held_.pop_front();
  }
}

void Stroke::finish() {
  if(!held_.empty()) length_ = held_.back().second;
  for(const auto& h : held_) add(h.first);
  held_.clear();
  end();
}

float Stroke::taper_at(float dist) const {
  float k = 1.0f;
  if(settings_.taper_in > 0) k = std::min(k, dist / settings_.taper_in);
  if(settings_.taper_out > 0 && length_ >= 0) k = std::min(k, (length_ - dist) / settings_.taper_out);
  return std::clamp(k, 0.0f, 1.0f);
}

void Stroke::put_blended(int x, int y, const Vec4b& c, float a) {
  if(a <= 0.0f) return;
  constexpr int T    = TiledImage::kTile;
  const uint64_t key = TiledImage::key(x / T, y / T);
  if(!last_under_ || key != last_key_) { // 同じタイルが続く間はハッシュを引かない(要素のアドレスは変わらない)
    last_under_ = &under_[last_key_ = key];
    if(last_under_->empty()) last_under_->resize((size_t)T * T);
  }
  Under& u = (*last_under_)[(size_t)(y % T) * T + x % T];
  Vec4b& d = target_->at(x, y);
  if(u.alpha < 0) u = {d, 0.0f};
  u.alpha += std::min(a, 1.0f) * (1.0f - u.alpha); // 通常の重ね塗りと同じ濃さの積み方
  // 下地が不透明なほど合成式の結果を使い、透明なら元の色のまま(レイヤーの合成モードと同じ)
  const float da = u.before[3] / 255.0f;
  Vec4b s        = c;
  with_blend(settings_.blend, [&](auto B) {
    for(int i = 0; i < 3; i++) s[i] = (unsigned char)(c[i] + (blend_channel<decltype(B)::value>(u.before[i], c[i]) - c[i]) * da + 0.5f);
  });
  d = u.before;
  blend_over_straight(d, s, u.alpha);
}

float Stroke::rnd01() {
  rng_ ^= rng_ << 13; // xorshift32
  rng_ ^= rng_ >> 17;
  rng_ ^= rng_ << 5;
  return (rng_ & 0xFFFFFF) / (float)0x1000000;
}

StampInfo Stroke::stamp_info(const PenSample& s, float dir_angle, float flow_mul) {
  const float pr = std::clamp(s.pressure, 0.0f, 1.0f);
  float size_mul = settings_.pressure_size ? std::max(eval_brush_curve(settings_.size_curve, pr), 0.05f) : 1.0f;
  if(settings_.size_jitter > 0) size_mul *= 1.0f - settings_.size_jitter * rnd01();
  StampInfo i;
  i.radius = 0.5f * settings_.size * size_mul;
  if(taper_ < 1.0f) i.radius = std::max(i.radius * taper_, std::min(i.radius, 0.75f)); // 先端も1px程度は残す(点を打っただけでも見える)
  i.flow     = settings_.opacity * (settings_.pressure_opacity ? eval_brush_curve(settings_.opacity_curve, pr) : 1.0f) * flow_mul * settings_.flow;
  i.pressure = pr;
  i.angle    = settings_.angle + (settings_.angle_follow ? dir_angle : 0.0f);
  i.x        = s.x;
  i.y        = s.y;
  if(settings_.scatter > 0) {
    const float r = settings_.scatter * settings_.size * std::sqrt(rnd01()), a = rnd01() * 6.2831853f;
    i.x += r * std::cos(a);
    i.y += r * std::sin(a);
  }
  return i;
}

bool Stroke::make_stamp(const StampInfo& i, Stamp& out) {
  if(i.radius <= 0.0f || i.flow <= 0.0f) return false;
  const int x0 = std::max(0, (int)std::floor(i.x - i.radius) - 1), x1 = std::min(target_->width() - 1, (int)std::ceil(i.x + i.radius) + 1);
  const int y0 = std::max(0, (int)std::floor(i.y - i.radius) - 1), y1 = std::min(target_->height() - 1, (int)std::ceil(i.y + i.radius) + 1);
  if(x1 < x0 || y1 < y0) return false;
  out.x0 = x0;
  out.y0 = y0;
  out.w  = x1 - x0 + 1;
  out.h  = y1 - y0 + 1;
  out.coverage.assign((size_t)out.w * out.h, 0.0f);
  tip_->render({i.radius, i.angle, i.x - x0, i.y - y0}, out.w, out.h, out.coverage.data());
  if(settings_.antialias <= 0)
    for(float& c : out.coverage) c = c >= 0.5f ? 1.0f : 0.0f;
  const bool tex = settings_.texture.img != nullptr;
  if(tex || clip_) {
    for(int j = 0; j < out.h; j++) {
      for(int k = 0; k < out.w; k++) {
        float& c = out.coverage[(size_t)j * out.w + k];
        if(c <= 0.0f) continue;
        if(tex) c *= settings_.texture.sample(x0 + k, y0 + j);
        if(clip_) c *= clip_->at(x0 + k, y0 + j);
      }
    }
  }
  return true;
}

// ---- StrokeRegistry / TipRegistry ----
namespace {
template <class T> StrokePluginTable builtin(const char* name, const char* label, const char* info) {
  StrokePluginTable t;
  std::strncpy(t.name, name, sizeof(t.name) - 1);
  std::strncpy(t.label, label, sizeof(t.label) - 1);
  std::strncpy(t.information, info, sizeof(t.information) - 1);
  t.create = [](TiledImage* i, const BrushSettings& s) -> Stroke* { return new T(i, s); };
  return t;
}
} // namespace

StrokeRegistry::StrokeRegistry() {
  register_type(builtin<PaintStroke>("paint", "ペン", "色を重ねて描く標準のブラシ"));
  register_type(builtin<EraseStroke>("erase", "消しゴム", "アルファを減らして消す"));
  register_type(builtin<AirbrushStroke>("airbrush", "エアブラシ", "止めている間も濃さが積もる"));
  register_type(builtin<PatternStroke>("pattern", "テクスチャ貼り", "パターン画像をなぞって貼る"));
  register_type(builtin<ToneStroke>("tone", "トーン", "濃さを網点で表現する"));
  register_type(builtin<ParticleStroke>("particle", "パーティクル", "小さな粒を撒く"));
  register_type(builtin<WatercolorStroke>("watercolor", "水彩", "下地と混ざり縁が濃くなる"));
}

StrokeRegistry& StrokeRegistry::Get() {
  static StrokeRegistry r;
  return r;
}

bool StrokeRegistry::register_type(const StrokePluginTable& t) {
  if(t.name[0] == '\0' || !t.create) return false;
  types_[t.name] = t;
  return true;
}

const StrokePluginTable* StrokeRegistry::find(const std::string& name) const {
  auto it = types_.find(name);
  return it == types_.end() ? nullptr : &it->second;
}

std::unique_ptr<Stroke> StrokeRegistry::create(const std::string& name, TiledImage* target, const BrushSettings& s) const {
  auto* t = find(name);
  if(!t) return nullptr;
  return std::unique_ptr<Stroke>(t->create(target, s)); // paramsが未設定の項目はプラグイン側がcutil::get_orの既定値で読む
}

std::vector<std::string> StrokeRegistry::list() const {
  std::vector<std::string> v;
  for(auto& [k, _] : types_) v.push_back(k);
  return v;
}

TipRegistry::TipRegistry() {
  TipPluginTable t;
  std::strncpy(t.name, "circle", sizeof(t.name) - 1);
  std::strncpy(t.label, "円形", sizeof(t.label) - 1);
  t.create = [](const cutil::Prop&) -> std::shared_ptr<BrushTip> { return std::make_shared<CircleTip>(); };
  register_type(t);
}

TipRegistry& TipRegistry::Get() {
  static TipRegistry r;
  return r;
}

bool TipRegistry::register_type(const TipPluginTable& t) {
  if(t.name[0] == '\0' || !t.create) return false;
  types_[t.name] = t;
  return true;
}

std::shared_ptr<BrushTip> TipRegistry::create(const std::string& name, const cutil::Prop& params) const {
  auto it = types_.find(name);
  return it == types_.end() ? nullptr : it->second.create(params);
}

std::vector<std::string> TipRegistry::list() const {
  std::vector<std::string> v;
  for(auto& [k, _] : types_) v.push_back(k);
  return v;
}

} // namespace mu
