// PaintEditorStateのアニメ(タイムライン、再生、動画編集とのフレーム共有)
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <movutl/app/paint_commands.hpp>
#include <movutl/asset/composition.hpp>
#include <movutl/audio/audio_mixer.hpp>
#include <movutl/audio/audio_player.hpp>
#include <movutl/core/status_log.hpp>
#include <movutl/gui/paint/cel_timeline_panel.hpp>
#include <movutl/gui/paint/editor_state.hpp>

namespace mu {

namespace {
constexpr int kDefaultFps = 24, kDefaultFrames = 24;

PaintEntt* paint(const Ref<Entity>& e) { return static_cast<PaintEntt*>(e.get()); }

// セルがフォルダーなら、描けるように中の一番上のラスターを返す
LayerId drawing_layer(const PaintDocument& d, LayerId cel) {
  const PaintLayer* L = d.find(cel);
  if(!L || L->kind == LayerKind::Raster) return cel;
  for(auto it = L->children.rbegin(); it != L->children.rend(); ++it)
    if(const LayerId id = drawing_layer(d, it->id); d.find(id)->kind == LayerKind::Raster) return id;
  return cel;
}

// usedに無い名前をname(0), name(1), ...から選ぶ
template <class F> std::string unused_name(const std::vector<PaintLayer>& used, const F& name) {
  for(int i = 0;; i++) {
    const std::string n = name(i);
    if(std::none_of(used.begin(), used.end(), [&](const PaintLayer& L) { return L.name == n; })) return n;
  }
}
// タイムラインの再生に合わせて音声を鳴らす。停止中はデバイスを持たない
// ponytail: キャンバスが非表示の間はtickされないので、鳴り始めた音声はタイムラインの末尾まで流れる
void sync_audio(const PaintDocument& d, bool playing) {
  struct Playback {
    std::vector<AudioTrack> tracks;
    std::shared_ptr<PaintAudio> audio;
    AudioMixWorker worker; // 破棄はplayer、workerの順(どちらもaudioのコンポを読む)
    AudioPlayer player;
  };
  static std::unique_ptr<Playback> now;
  const PaintTimeline* t = d.timeline();
  if(!playing || !t || t->audio.empty()) {
    now.reset();
    return;
  }
  const auto sample = [&] { return (int64_t)((double)d.frame() / t->fps * now->audio->comp->audio_sample_rate); };
  if(!now || now->tracks != t->audio || now->audio->comp->framerate != (float)t->fps) {
    now.reset();
    now         = std::make_unique<Playback>();
    now->tracks = t->audio;
    now->audio  = make_paint_audio(*t);
    now->audio->comp->audio_buf->seek(sample());
    now->worker.tick(now->audio->comp.get(), true);
    now->player.set_composition(now->audio->comp.get());
    now->player.start();
    return;
  }
  AudioRingBuffer& buf = *now->audio->comp->audio_buf;
  // 繰り返しや大きなずれの時だけ合わせる(毎回合わせると音が途切れる)
  if(std::llabs(sample() - buf.read_cursor()) > now->audio->comp->audio_sample_rate / 5) buf.seek(sample());
}
} // namespace

std::shared_ptr<PaintAudio> make_paint_audio(const PaintTimeline& t) {
  auto out  = std::make_shared<PaintAudio>();
  out->comp = cutil::make_ref<Composition>("paint_audio", 16, 16, t.fps);
  for(const auto& a : t.audio) {
    auto clip   = cutil::make_ref<AudioEntt>(a.path.c_str());
    const int n = clip->get_info().audio_n, rate = std::max(1, clip->get_info().audio_sample_rate);
    clip->fstart_ = a.start;
    clip->fend_   = a.start + std::max(1, (int)std::ceil((double)n / rate * t.fps)) - 1;
    clip->volume_ = a.volume * 100.0f;
    out->comp->insert_entity(clip, -1);
    out->clips.push_back(std::move(clip));
  }
  return out;
}

const PaintAudio& paint_audio(const PaintTimeline& t) {
  static std::vector<AudioTrack> tracks;
  static std::shared_ptr<PaintAudio> cache;
  if(!cache || tracks != t.audio || cache->comp->framerate != (float)t.fps) {
    tracks = t.audio;
    cache  = make_paint_audio(t);
  }
  return *cache;
}

bool edit_paint_timeline(PaintEditorState& st, const char* name, const std::function<void(PaintTimeline&)>& fn) {
  PaintDocument* d = st.doc();
  if(!d || !d->timeline() || st.tools.busy()) return false;
  st.commit_transform();
  PaintTimeline next = *d->timeline();
  fn(next);
  auto edit = d->edit_timeline(name, std::move(next));
  if(!edit) return false;
  push_paint_edit(std::move(edit));
  return true;
}

bool PaintEditorState::attach(const Ref<Entity>& e) {
  if(!e || e->getType() != EntityType_Paint) return false;
  auto d = paint(e)->document();
  if(!d || d->width() > kMaxCanvasSize || d->height() > kMaxCanvasSize) return false;
  if(d != doc_) set_document(std::move(d));
  link_              = e;
  linked_comp_frame_ = -1;
  followed_frame_    = -1;
  sync_link();
  follow_cel();
  return true;
}

bool PaintEditorState::set_timeline(int fps, int frames) { return doc_ && commit(doc_->set_timeline(fps, frames)); }

LayerId PaintEditorState::animation_folder() const {
  if(!doc_) return 0;
  if(const LayerId id = doc_->animation_folder_of(active_layer())) return id;
  LayerId only = 0;
  for(const auto& row : doc_->rows()) {
    if(doc_->find(row.id)->kind != LayerKind::AnimationFolder) continue;
    if(only) return 0;
    only = row.id;
  }
  return only;
}

bool PaintEditorState::add_animation_folder() {
  if(!doc_ || tools.busy()) return false;
  commit_transform();
  if(!doc_->timeline()) set_timeline(kDefaultFps, kDefaultFrames);
  // アニメーションフォルダーは入れ子にせず、選択中のレイヤーがある一番外側の項目の上に作る
  int index = (int)doc_->root.children.size();
  for(auto pos = doc_->locate(active_layer()); pos; pos = doc_->locate(pos->parent))
    if(pos->parent == kRootLayer) index = pos->index + 1;
  const std::string name = unused_name(doc_->root.children, [](int i) { return std::string(1, (char)('A' + i % 26)) + (i < 26 ? "" : std::to_string(i / 26 + 1)); });
  if(!commit(doc_->insert_layer(kRootLayer, index, name, LayerKind::AnimationFolder))) return false;
  set_active_layer(doc_->root.children[index].id);
  return true;
}

bool PaintEditorState::add_cel() {
  if(!doc_ || tools.busy()) return false;
  const LayerId folder = animation_folder();
  if(!folder) {
    push_status_log(StatusLevel::Warning, "アニメーションフォルダーを選んでください(無ければ「新規アニメーションフォルダー」)");
    return false;
  }
  commit_transform();
  if(!doc_->timeline()) set_timeline(kDefaultFps, kDefaultFrames);
  const std::string name = unused_name(doc_->find(folder)->children, [](int i) { return std::to_string(i + 1); });
  auto edit              = doc_->add_cel(folder, doc_->frame(), name);
  if(!edit) return false;
  const LayerId cel = doc_->timeline()->cel_at(folder, doc_->frame());
  commit(std::move(edit));
  set_active_layer(cel);
  follow_cel();
  return true;
}

bool PaintEditorState::expose_cel(LayerId folder, LayerId cel) {
  if(!doc_ || tools.busy()) return false;
  commit_transform();
  if(!commit(doc_->expose_cel(folder, doc_->frame(), cel))) return false;
  if(cel != kEmptyCel) set_active_layer(drawing_layer(*doc_, cel));
  follow_cel();
  return true;
}

bool PaintEditorState::erase_exposure(LayerId folder) {
  if(!doc_ || tools.busy()) return false;
  commit_transform();
  if(!commit(doc_->erase_exposure(folder, doc_->frame()))) return false;
  follow_cel();
  return true;
}

bool PaintEditorState::move_exposure(LayerId folder, int from, int to) {
  if(!doc_ || tools.busy()) return false;
  commit_transform();
  if(!commit(doc_->move_exposure(folder, from, to))) return false;
  follow_cel();
  return true;
}

bool PaintEditorState::set_frame(int frame) {
  if(!doc_ || !doc_->timeline() || tools.busy()) return false;
  commit_transform(); // 変形は始めたセルに確定する
  doc_->set_frame(frame);
  follow_cel();
  sync_link();
  return true;
}

bool PaintEditorState::toggle_play() {
  if(!doc_ || !doc_->timeline() || tools.busy()) return false;
  commit_transform();
  playing_   = !playing_;
  play_time_ = 0;
  return true;
}

void PaintEditorState::follow_cel() {
  if(!doc_ || !doc_->timeline() || tools.busy() || doc_->transforming()) return;
  const PaintTimeline& t = *doc_->timeline();
  if(doc_->frame() == followed_frame_ && t == followed_) return;
  followed_frame_      = doc_->frame();
  followed_            = t;
  const LayerId active = active_layer();
  const LayerId folder = doc_->animation_folder_of(active);
  if(!folder || folder == active || !doc_->hidden_by_timeline(active)) return;
  if(const LayerId cel = t.cel_at(folder, doc_->frame()); cel && doc_->find(cel)) set_active_layer(drawing_layer(*doc_, cel));
}

void PaintEditorState::sync_link() {
  if(!link_ || !doc_ || tools.busy()) return;
  Composition* comp = link_->get_comp();
  if(!comp || paint(link_)->document() != doc_) { // クリップが消えたか、別名で保存して別の文書になった
    link_.reset();
    return;
  }
  const int now = comp->frame.load();
  if(now != linked_comp_frame_) {
    doc_->set_frame(paint(link_)->paint_frame(now, comp->framerate));
  } else if(paint(link_)->paint_frame(now, comp->framerate) != doc_->frame()) {
    comp->frame = std::clamp(paint(link_)->comp_frame(doc_->frame(), comp->framerate), comp->fstart, comp->fend);
  }
  linked_comp_frame_ = comp->frame.load();
}

void PaintEditorState::tick_anim(float dt) {
  if(!doc_) return;
  const PaintTimeline* t = doc_->timeline();
  if(!t) playing_ = false; // undoでタイムラインが消えた
  if(playing_) {
    play_time_ += std::min(dt, 0.5f);
    const int steps = (int)(play_time_ * t->fps);
    if(steps > 0) {
      play_time_ -= (float)steps / t->fps;
      doc_->set_frame((doc_->frame() + steps) % t->frame_count); // 繰り返し再生
    }
  }
  sync_link();
  follow_cel();
  doc_->set_onion(playing_ ? OnionSkin{} : onion);
  doc_->show_light_table(!playing_);
  sync_audio(*doc_, playing_);
}

bool PaintEditorState::can_edit(bool brush) const {
  const LayerId id    = active_layer();
  const PaintLayer* L = doc_ ? doc_->find(id) : nullptr;
  if(!L || !doc_->timeline()) return true;
  if(!doc_->hidden_by_timeline(id) && !(brush && L->kind == LayerKind::AnimationFolder)) return true;
  push_status_log(StatusLevel::Warning, "表示されていないレイヤーには描けません。セルを作るか指定してください");
  return false;
}

} // namespace mu
