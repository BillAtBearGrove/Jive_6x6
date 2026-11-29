#ifndef SLICE_SCHEDULER_H
#define SLICE_SCHEDULER_H

#include <Arduino.h>

// Cooperative (non-preemptive) scheduler driven by micros().
//
//  * Tasks run from loop() one at a time, so they never interrupt each other
//    and can share plain global variables safely.
//  * Tasks added first have higher priority when several are due.
//  * A "sliced" task is split into N slices spread evenly across its period.
//    The scheduler calls your function once per slice with slice = 0..N-1,
//    so a long job becomes N short pieces that fit between faster tasks.
//  * Deadlines advance by a fixed amount (no drift). A task that starts late
//    does not push later runs back, it just catches up.
//
// Note: micros() has 4 us resolution on a 16 MHz AVR (Uno/Mega), so timing
// stats come in multiples of 4 us.
class SliceScheduler {
public:
  typedef void (*TaskFn)();
  typedef void (*SliceFn)(uint8_t slice);

  static const uint8_t MAX_TASKS = 8;

  SliceScheduler();

  // Add a plain periodic task. Returns a task id (0, 1, ...) or -1 on error
  // (scheduler already started, list full, or bad arguments).
  // phaseUs delays the first run, handy for staggering tasks.
  int8_t addTask(TaskFn fn, uint32_t periodUs, uint32_t phaseUs = 0);

  // Add a task split into `slices` pieces. Over each period, fn is called
  // `slices` times (slice = 0 .. slices-1), evenly spaced. Keep periodUs
  // under ~10 seconds.
  int8_t addSlicedTask(SliceFn fn, uint32_t periodUs, uint8_t slices, uint32_t phaseUs = 0);

  // Start the clock. Call once at the end of setup(), after adding tasks.
  void begin();

  // Call every pass through loop(). Runs the highest-priority task that is
  // due (at most one per call). Returns true if a task ran.
  bool run();

  // ---- Timing statistics (per task id) ----
  // Worst start lateness: how long after its deadline the task actually began.
  uint32_t maxLateUs(int8_t id) const;
  // Longest single execution time.
  uint32_t maxRunUs(int8_t id) const;
  // Times a task started a full interval or more after its deadline.
  uint32_t overrunCount(int8_t id) const;
  void resetStats();

  uint8_t taskCount() const { return _count; }

private:
  struct Task {
    TaskFn fn;
    SliceFn sliceFn;
    uint32_t period;       // us for the whole cycle
    uint32_t interval;     // us between calls (period / slices)
    uint32_t phase;        // us offset of the first run
    uint32_t periodStart;  // start of the current cycle
    uint32_t next;         // time the next call is due
    uint8_t slices;
    uint8_t sliceIdx;
    uint32_t maxLate;
    uint32_t maxRun;
    uint32_t overruns;
  };

  int8_t addInternal(TaskFn fn, SliceFn sfn, uint32_t periodUs, uint8_t slices, uint32_t phaseUs);

  Task _tasks[MAX_TASKS];
  uint8_t _count;
  bool _started;
};

#endif
