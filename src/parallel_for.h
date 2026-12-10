// Lightweight index-based parallel-for utility using an atomic work counter
// and std::async workers with first-exception propagation.
// See docs/guide/05_routing_astar_solver.md

#ifndef LOCALROUTE_SRC_PARALLEL_FOR_H_
#define LOCALROUTE_SRC_PARALLEL_FOR_H_

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <exception>
#include <future>
#include <thread>
#include <vector>

namespace localroute {

// Runs fn(i) for i in [0, count) across up to max_threads workers (0 = hardware
// concurrency), rethrowing the first worker exception if any occurs.
template <typename Fn>
inline void ParallelForIndex(std::size_t count, std::size_t max_threads,
                             Fn&& fn) {
  if (count == 0) {
    return;
  }
  const std::size_t requested =
      (max_threads > 0)
          ? max_threads
          : std::max<std::size_t>(1, std::thread::hardware_concurrency());
  const std::size_t worker_count = std::min(requested, count);
  if (worker_count <= 1) {
    for (std::size_t i = 0; i < count; ++i) {
      fn(i);
    }
    return;
  }

  std::atomic<std::size_t> next_idx{0};
  auto work = [&] {
    for (;;) {
      const std::size_t idx = next_idx.fetch_add(1, std::memory_order_relaxed);
      if (idx >= count) {
        return;
      }
      fn(idx);
    }
  };

  std::vector<std::future<void>> workers;
  workers.reserve(worker_count - 1);
  for (std::size_t w = 1; w < worker_count; ++w) {
    workers.push_back(std::async(std::launch::async, work));
  }

  std::exception_ptr first_exc;
  try {
    work();
  } catch (...) {
    first_exc = std::current_exception();
  }
  for (auto& wf : workers) {
    try {
      wf.get();
    } catch (...) {
      if (!first_exc) {
        first_exc = std::current_exception();
      }
    }
  }
  if (first_exc) {
    std::rethrow_exception(first_exc);
  }
}

}  // namespace localroute

#endif  // LOCALROUTE_SRC_PARALLEL_FOR_H_
