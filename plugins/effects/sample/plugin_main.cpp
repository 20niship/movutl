// プラグインの書き方の見本(色を付ける、時間で揺れる)
#include <fx_kit.hpp>

namespace {

bool proc_tint(void*, mu::FilterInData* f, const cutil::Prop& p) {
  const float amount = fx::get(p, "amount", 100) / 100.0f;
  const mu::Vec4b c  = fx::get_color(p, "color", mu::Vec4b(255, 160, 0, 255));
  cv::Mat m          = fx::view(f->img);
#pragma omp parallel for schedule(static)
  for(int y = 0; y < m.rows; y++) {
    auto* row = m.ptr<cv::Vec4b>(y);
    for(int x = 0; x < m.cols; x++) {
      const float l = (0.299f * row[x][0] + 0.587f * row[x][1] + 0.114f * row[x][2]) / 255.0f;
      for(int i = 0; i < 3; i++) row[x][i] = cv::saturate_cast<uint8_t>(row[x][i] + (l * c[i] - row[x][i]) * amount);
    }
  }
  return true;
}

void init(mu::ABIContext* abi) {
  fx::category() = "見本";
  fx::add(abi, 0x10000, "見本:色かぶせ", "明るさを保ったまま指定色にする", {fx::num("amount", "適用量", 100, 0, 100), fx::color("color", "色", 255, 160, 0)}, &proc_tint);
}

} // namespace

FX_PLUGIN("FX Sample", "エフェクトプラグインの見本", init)
