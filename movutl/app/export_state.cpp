#include <chrono>
#include <movutl/app/export_state.hpp>
#include <thread>

namespace mu {

ExportProgress& get_export_progress() {
  static ExportProgress progress;
  return progress;
}

bool is_exporting() { return get_export_progress().running.load(); }

void request_cancel_export() { get_export_progress().cancel_requested.store(true); }

void wait_export_finished() {
  if(!is_exporting()) return;
  request_cancel_export();
  while(is_exporting()) std::this_thread::sleep_for(std::chrono::milliseconds(10)); // 書き出しは1フレームごとに中止を確かめる
}

} // namespace mu
