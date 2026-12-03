#include <algorithm>
#include <cmath>
#include <movutl/paint/paint_cache.hpp>
#include <movutl/paint/paint_timeline.hpp>
#include <movutl/raster/blend.hpp>
#include <nlohmann/json.hpp>

namespace mu {

int CelTrack::index_at(int frame) const {
  const auto it = std::upper_bound(exposures.begin(), exposures.end(), frame, [](int f, const CelExposure& e) { return f < e.start; });
  return (int)(it - exposures.begin()) - 1;
}

LayerId CelTrack::cel_at(int frame) const {
  const int i = index_at(frame);
  return i < 0 ? 0 : exposures[i].cel;
}

const CelTrack* PaintTimeline::track(LayerId folder) const {
  for(const auto& t : tracks)
    if(t.folder == folder) return &t;
  return nullptr;
}

LayerId PaintTimeline::cel_at(LayerId folder, int frame) const {
  const CelTrack* t = track(folder);
  return t ? t->cel_at(frame) : 0;
}

void PaintTimeline::set_exposure(LayerId folder, int frame, LayerId cel) {
  auto t = std::find_if(tracks.begin(), tracks.end(), [&](const CelTrack& c) { return c.folder == folder; });
  if(t == tracks.end()) {
    if(!cel) return;
    t = tracks.insert(tracks.end(), CelTrack{folder, {}});
  }
  auto& v = t->exposures;
  auto it = std::lower_bound(v.begin(), v.end(), frame, [](const CelExposure& e, int f) { return e.start < f; });
  if(it != v.end() && it->start == frame) it = v.erase(it);
  if(cel) v.insert(it, {frame, cel});
  if(v.empty()) tracks.erase(t);
}

std::vector<OnionCel> onion_cels(const CelTrack& t, int frame, const OnionSkin& o) {
  std::vector<OnionCel> out;
  const int now         = t.index_at(frame);
  const LayerId current = t.cel_at(frame);
  const auto collect    = [&](int from, int step, int count, const Vec4b& color) {
    int k = 0;
    for(int i = from; k < count && i >= 0 && i < (int)t.exposures.size(); i += step) {
      const LayerId cel = t.exposures[i].cel;
      if(cel == current || cel == kEmptyCel || std::any_of(out.begin(), out.end(), [&](const OnionCel& c) { return c.cel == cel; })) continue;
      out.push_back({cel, color, o.opacity * (count - k) / count});
      k++;
    }
  };
  collect(now - 1, -1, o.before, o.before_color);
  collect(now + 1, +1, o.after, o.after_color);
  std::stable_sort(out.begin(), out.end(), [](const OnionCel& a, const OnionCel& b) { return a.opacity < b.opacity; });
  return out;
}

std::shared_ptr<const PixelBuffer8> place_light_image(const PixelBuffer8& src, int w, int h) {
  auto out = std::make_shared<PixelBuffer8>(w, h);
  if(src.width() <= 0 || src.height() <= 0) return out;
  const float s  = std::min({1.0f, (float)w / src.width(), (float)h / src.height()});
  const float x0 = (w - src.width() * s) * 0.5f, y0 = (h - src.height() * s) * 0.5f;
  // ponytail: 縮小は最近傍。参考画像の粗さが気になれば平均化する
  for(int y = std::max(0, (int)std::floor(y0)); y < h; y++) {
    const int v = (int)std::floor((y + 0.5f - y0) / s);
    if(v < 0 || v >= src.height()) continue;
    for(int x = std::max(0, (int)std::floor(x0)); x < w; x++) {
      const int u = (int)std::floor((x + 0.5f - x0) / s);
      if(u >= 0 && u < src.width()) (*out)(x, y) = src(u, v);
    }
  }
  return out;
}

void composite_light_table(const std::vector<LightItem>& items, const std::vector<const PaintLayer*>& layers, const TileArea& a, Vec4b* dst) {
  static thread_local std::vector<Vec4b> tmp;
  for(size_t i = 0; i < items.size(); i++) {
    const LightItem& item = items[i];
    if(!item.visible || item.opacity <= 0) continue;
    tmp.assign((size_t)a.w * a.h, Vec4b());
    if(item.image) { // 大きさを変えた後に足してundoすると文書より小さいことがあるので、重なる所だけ写す
      const int x = a.tx * TiledImage::kTile + a.x, y0 = a.ty * TiledImage::kTile + a.y, n = std::min(a.w, item.image->width() - x);
      for(int y = 0; n > 0 && y < std::min(a.h, item.image->height() - y0); y++) std::copy_n(&(*item.image)(x, y0 + y), n, &tmp[(size_t)y * a.w]);
    } else if(!layers[i] || !render_layer(*layers[i], a, tmp.data())) {
      continue;
    }
    for(int p = 0; p < a.w * a.h; p++) {
      Vec4b s = tmp[p];
      if(!s[3]) continue;
      if(item.tint) { // 暗い所ほど指定色、白は白のまま
        const int lum = (s[0] * 77 + s[1] * 150 + s[2] * 29) >> 8;
        for(int c = 0; c < 3; c++) s[c] = (unsigned char)(item.color[c] + (255 - item.color[c]) * lum / 255);
      }
      blend_over_straight(dst[p], s, s[3] / 255.0f * item.opacity);
    }
  }
}

void timeline_extras_to_json(nlohmann::json& j, const PaintTimeline& t, const std::string& mup) {
  if(t.camera) {
    auto keys = nlohmann::json::array();
    for(const auto& k : t.camera->clip.keys) keys.push_back({k.frame_, k.value_[0], k.value_[1], k.value_[2], k.value_[3], (int)k.type, k.ease_, k.ease2_, k.ease3_, k.ease4_});
    j["camera"] = std::move(keys);
  }
  if(!t.audio.empty()) {
    auto tracks = nlohmann::json::array();
    for(const auto& a : t.audio) tracks.push_back({{"path", paint_relative_path(a.path, mup)}, {"start", a.start}, {"volume", a.volume}});
    j["audio"] = std::move(tracks);
  }
}

void timeline_extras_from_json(const nlohmann::json& j, PaintTimeline& t, const std::string& mup) {
  if(j.contains("camera")) {
    PaintCamera c;
    c.clip.keys.clear();
    for(const auto& k : j.at("camera")) {
      const int frame = std::clamp(k.at(0).get<int>(), 0, PaintTimeline::kMaxFrames - 1);
      c.clip.add_keyframe((uint32_t)frame, Vec4(k.at(1).get<float>(), k.at(2).get<float>(), k.at(3).get<float>(), k.at(4).get<float>()), (AniInterpType)std::clamp(k.at(5).get<int>(), 0, (int)Custom));
      c.clip.set_ease_bezier((uint32_t)frame, {k.at(6).get<float>(), k.at(7).get<float>(), k.at(8).get<float>(), k.at(9).get<float>()});
    }
    if(!c.clip.keys.empty()) t.camera = std::move(c);
  }
  if(j.contains("audio")) {
    for(const auto& a : j.at("audio")) t.audio.push_back({paint_absolute_path(a.at("path").get<std::string>(), mup), std::clamp(a.value("start", 0), -PaintTimeline::kMaxFrames, PaintTimeline::kMaxFrames), std::clamp(a.value("volume", 1.0f), 0.0f, 2.0f)});
  }
}

// 誤差で1コマ手前にならないように少し足す(30fpsと24fps等は割り切れない)
int paint_frame_from_comp(int elapsed, double comp_fps, int start, const PaintTimeline& t) {
  const double f = start + std::floor(std::max(elapsed, 0) * (double)t.fps / std::max(comp_fps, 1.0) + 1e-6);
  return (int)std::clamp(f, 0.0, (double)t.frame_count - 1);
}

int comp_elapsed_from_paint(int frame, double comp_fps, int start, const PaintTimeline& t) { return std::max(0, (int)std::ceil((frame - start) * std::max(comp_fps, 1.0) / t.fps - 1e-6)); }

} // namespace mu
