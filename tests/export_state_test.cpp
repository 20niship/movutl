#include <doctest/doctest.h>
#include <movutl/app/export_state.hpp>
#include <thread>

using namespace mu;

TEST_CASE("ExportProgress: is_exporting()はrunningフラグを反映する") {
  auto& prog = get_export_progress();
  prog.running.store(false);
  CHECK_FALSE(is_exporting());
  prog.running.store(true);
  CHECK(is_exporting());
  prog.running.store(false);
  CHECK_FALSE(is_exporting());
}

TEST_CASE("ExportProgress: request_cancel_export()はcancel_requestedを立てる") {
  auto& prog = get_export_progress();
  prog.cancel_requested.store(false);
  CHECK_FALSE(prog.cancel_requested.load());
  request_cancel_export();
  CHECK(prog.cancel_requested.load());
  prog.cancel_requested.store(false); // 他テストへ影響しないよう後始末
}

TEST_CASE("ExportProgress: wait_export_finished()は書き出しを中止してスレッドの終了を待つ") {
  auto& prog = get_export_progress();
  prog.cancel_requested.store(false);
  prog.running.store(true);
  std::thread worker([&] {
    while(!prog.cancel_requested.load()) std::this_thread::yield();
    prog.running.store(false);
  });
  wait_export_finished();
  CHECK_FALSE(is_exporting());
  worker.join();
  prog.cancel_requested.store(false);
  wait_export_finished(); // 書き出し中でなければすぐ戻る
}
