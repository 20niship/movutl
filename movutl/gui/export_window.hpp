#pragma once
#include <functional>
#include <movutl/asset/image.hpp>
#include <movutl/gui/gui.hpp>
#include <vector>

namespace mu {

// 書き出すもの。video/audioは書き出しスレッドから呼ぶ。音声が無ければaudioは空でsample_rate/channelsは0
struct ExportSource {
  int width = 0, height = 0;
  float framerate = 30;
  int fstart = 0, fend = 0, current = 0;
  int audio_sample_rate = 0, audio_channels = 0;
  std::function<bool(int frame, Ref<Image>& out)> video;
  std::function<void(int frame, std::vector<int16_t>& out)> audio; // outをフレーム分のインターリーブPCMにする
};
// 書き出し開始時に呼ぶ。引数は出力プラグインが連番画像か
using ExportSourceFactory = std::function<ExportSource(bool sequence)>;

// plugin_indexで指定したAppMain::Get()->output_plugins[plugin_index]を選択済みの状態でウィンドウを開く。sourceが空ならアクティブなコンポを書き出す
void open_export_window(int plugin_index, ExportSourceFactory source = {});

class ExportWindow final : public UIPanel {
public:
  virtual void Update() override;
  virtual bool always_enabled_during_export() const override;
};

} // namespace mu
