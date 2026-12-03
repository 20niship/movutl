#pragma once
#include <atomic>

namespace mu {

struct ExportProgress {
  std::atomic<bool> running{false};
  std::atomic<bool> cancel_requested{false};
  std::atomic<int> current_frame{0};
  std::atomic<int> total_frames{0};
};

ExportProgress& get_export_progress();
bool is_exporting();
void request_cancel_export();
void wait_export_finished(); // 書き出し中なら中止して、書き出しスレッドが終わるまで待つ(アプリの終了前に呼ぶ)

} // namespace mu
