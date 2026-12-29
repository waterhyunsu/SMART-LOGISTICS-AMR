"""Deterministic PTY verdict checks. No serial port, threads or wall clock."""
from pathlib import Path
import subprocess


def test_coast_report_selection(tmp_path):
    source = tmp_path / "coast.cpp"
    source.write_text(r"""
#include "coast_check.hpp"
#include <cassert>
#include <vector>
using namespace moveit_guard::continuous;

using Result = CoastResult;
using SampleReport = std::optional<StopReport>;
constexpr int64_t ms = 1000000;
constexpr int64_t last = 500*ms;
Result simulate(const std::vector<SampleReport> & stream, int busy=0, int latency=0) {
  int64_t elapsed=0;
  size_t i=0;
  return check_coast(last, [&]() -> SampleReport {
    if (busy-- > 0) return {};
    elapsed+=latency*ms;
    return i<stream.size() ? stream[i++] : SampleReport{};
  }, [&] {return elapsed;}, [&] {elapsed+=ms;});
}
int main() {
  const StopReport valid{{}, {}, StopState::pending, last-ms, last, last+ms};
  auto old=valid; old.last_read_at-=ms;
  auto fault=valid; fault.state=StopState::fault;
  auto stopped=valid; stopped.state=StopState::confirmed;
  auto no_ack=valid; no_ack.zero_ack_at=0;
  auto stale_ack=valid; stale_ack.checked_at=last;
  assert(simulate({valid})==Result::pending);
  assert(simulate({old, valid}, 12)==Result::pending);
  assert(simulate({valid}, 44)==Result::pending);
  assert(simulate({valid}, 45)==Result::busy);
  assert(simulate({})==Result::busy);
  assert(simulate({old})==Result::stale);
  assert(simulate({fault, valid})==Result::fault);
  assert(simulate({stopped, valid})==Result::confirmed);
  assert(simulate({no_ack, valid})==Result::invalid_ack);
  assert(simulate({stale_ack, valid})==Result::invalid_ack);
  assert(simulate({valid}, 0, 45)==Result::late);
}
""")
    binary = tmp_path / "coast"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    "-I", Path(__file__).resolve().parent, source, "-o", binary],
                   check=True)
    subprocess.run([binary], check=True, timeout=5)
