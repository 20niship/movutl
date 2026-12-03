#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <movutl/paint/brush.hpp>
#include <movutl/raster/blend.hpp>
#include <movutl/raster/tiled_image.hpp>
#include <unordered_map>
#include <vector>

namespace mu {

// 軌跡を spacing 間隔の点列に補間する部品
struct StampPoint {
  float x, y, pressure, angle; // angleは進行方向(ラジアン)
  float dist;                  // 描き始めからの道のり(px)
};
class StampPath {
public:
  bool started() const { return has_; }
  const PenSample& last() const { return last_; }
  float angle() const { return angle_; }
  template <class F> void add(const PenSample& p, float step, F&& emit) {
    if(!has_) {
      emit(StampPoint{p.x, p.y, p.pressure, angle_, 0.0f});
      last_  = p;
      has_   = true;
      carry_ = 0;
      return;
    }
    const float dx = p.x - last_.x, dy = p.y - last_.y;
    const float len = std::sqrt(dx * dx + dy * dy);
    if(len <= 0.0f) return;
    angle_         = std::atan2(dy, dx);
    float pos      = step - carry_; // 次のスタンプまでの線分上の距離
    float last_pos = -carry_;
    while(pos <= len) {
      const float t = pos / len;
      emit(StampPoint{last_.x + dx * t, last_.y + dy * t, last_.pressure + (p.pressure - last_.pressure) * t, angle_, dist_ + pos});
      last_pos = pos;
      pos += step;
    }
    carry_ = len - last_pos;
    dist_ += len;
    last_ = p;
  }

private:
  bool has_ = false;
  PenSample last_;
  float carry_ = 0, angle_ = 0, dist_ = 0;
};

// スタンプ1回分の位置・大きさ・濃さ(筆圧やばらつきを反映済み)
struct StampInfo {
  float x = 0, y = 0, radius = 0, angle = 0;
  float flow     = 1; // 濃さ(opacity x 筆圧 x 呼び出し側の倍率)
  float pressure = 1;
};
// スタンプ1回分の被覆率(形 x 紙目 x 選択範囲)。flowは含まない
struct Stamp {
  int x0 = 0, y0 = 0, w = 0, h = 0;
  std::vector<float> coverage;
};

// ペン/マウスの動きから画像を書き換える共通オブジェクト。継承して任意の描画方式を作れる
// (消しゴム・テクスチャ貼り・トーン・パーティクル・水彩・エアブラシ等)。add()の中で何をしてもよい
class Stroke {
public:
  Stroke(TiledImage* target, const BrushSettings& s);
  virtual ~Stroke()                    = default;
  virtual void add(const PenSample& p) = 0; // ペン/マウスの1サンプル
  virtual void tick(float dt) { (void)dt; } // ペンを下ろしている間の時間経過(エアブラシ等)
  virtual void end() {}                     // ペンを上げた(水彩の確定等)
  void set_clip(const Selection* s) { clip_ = s; }
  // 呼び出し側はadd()/end()の代わりにこちらを呼ぶ(抜きがある場合はその長さだけadd()を遅らせる)
  void feed(const PenSample& p);
  void finish();

protected:
  // 以下は部品。使わなくてもよい
  StampInfo stamp_info(const PenSample& s, float dir_angle, float flow_mul = 1.0f); // 筆圧・ばらつき・入り抜きを反映
  bool make_stamp(const StampInfo& info, Stamp& out);                               // 空ならfalse
  template <class F> void stamp_along(const PenSample& p, F&& f) {                  // 軌跡に沿って f(StampInfo) を呼ぶ
    path_.add(p, std::max(0.5f, settings_.spacing * settings_.size), [&](const StampPoint& sp) {
      taper_ = taper_at(sp.dist);
      f(stamp_info({sp.x, sp.y, sp.pressure}, sp.angle));
    });
  }
  // 画素に色cを濃さaで置く(ブラシの合成モードを反映)。(x,y)は画像の範囲内であること
  void put(int x, int y, const Vec4b& c, float a) {
    if(settings_.blend == Blend_Alpha)
      blend_over_straight(target_->at(x, y), c, a);
    else
      put_blended(x, y, c, a);
  }
  float rnd01(); // ストロークごとに決定的な乱数

  TiledImage* target_;
  BrushSettings settings_;
  const Selection* clip_ = nullptr;
  std::shared_ptr<const BrushTip> tip_;
  StampPath path_;

private:
  // 合成モードはスタンプごとではなくストローク全体を下の画素に掛ける(重なりが濃くならないように)
  struct Under {
    Vec4b before;
    float alpha = -1; // ストロークが積んだ濃さ。負は未接触
  };
  void put_blended(int x, int y, const Vec4b& c, float a);
  float taper_at(float dist) const; // 入り抜きによる太さの倍率(0〜1)

  uint32_t rng_;
  float taper_  = 1;
  float length_ = -1;                                      // ストローク全体の道のり。finish()まで不明(負)
  std::deque<std::pair<PenSample, float>> held_;           // 抜きのために遅らせている入力と道のり
  std::unordered_map<uint64_t, std::vector<Under>> under_; // タイルごと
  std::vector<Under>* last_under_ = nullptr;
  uint64_t last_key_              = 0;
};

} // namespace mu
