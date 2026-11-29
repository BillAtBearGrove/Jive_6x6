#include "SliceScheduler.h"

SliceScheduler::SliceScheduler() : _count(0), _started(false) {
  memset(_tasks, 0, sizeof(_tasks));
}

int8_t SliceScheduler::addInternal(TaskFn fn, SliceFn sfn, uint32_t periodUs,
                                   uint8_t slices, uint32_t phaseUs) {
  if (_started || _count >= MAX_TASKS) return -1;
  if (!fn && !sfn) return -1;
  if (periodUs == 0 || slices == 0) return -1;
  if (periodUs / slices == 0) return -1;

  Task &t = _tasks[_count];
  t.fn = fn;
  t.sliceFn = sfn;
  t.period = periodUs;
  t.interval = periodUs / slices;
  t.phase = phaseUs;
  t.slices = slices;
  t.sliceIdx = 0;
  return (int8_t)_count++;
}

int8_t SliceScheduler::addTask(TaskFn fn, uint32_t periodUs, uint32_t phaseUs) {
  return addInternal(fn, nullptr, periodUs, 1, phaseUs);
}

int8_t SliceScheduler::addSlicedTask(SliceFn fn, uint32_t periodUs, uint8_t slices,
                                     uint32_t phaseUs) {
  return addInternal(nullptr, fn, periodUs, slices, phaseUs);
}

void SliceScheduler::begin() {
  uint32_t start = micros();
  for (uint8_t i = 0; i < _count; i++) {
    Task &t = _tasks[i];
    t.periodStart = start + t.phase;
    t.next = t.periodStart;
    t.sliceIdx = 0;
  }
  resetStats();
  _started = true;
}

bool SliceScheduler::run() {
  if (!_started) return false;

  uint32_t now = micros();
  for (uint8_t i = 0; i < _count; i++) {
    Task &t = _tasks[i];

    // Signed subtraction keeps this correct across micros() rollover.
    if ((int32_t)(now - t.next) < 0) continue;

    uint32_t late = now - t.next;
    if (late > t.maxLate) t.maxLate = late;
    bool missed = (late >= t.interval);
    if (missed) t.overruns++;

    if (t.sliceFn) t.sliceFn(t.sliceIdx);
    else t.fn();

    uint32_t dur = micros() - now;
    if (dur > t.maxRun) t.maxRun = dur;

    // Advance to the next slice / cycle using fixed deadlines (no drift).
    t.sliceIdx++;
    if (t.sliceIdx >= t.slices) {
      t.sliceIdx = 0;
      t.periodStart += t.period;
    }
    // A plain task that missed whole intervals skips them instead of
    // running back-to-back to catch up (bad for fixed-dt control code).
    // Sliced tasks never skip: their slices must run in order.
    if (missed && t.slices == 1) t.periodStart = now + t.period;

    t.next = t.periodStart + ((uint32_t)t.sliceIdx * t.period) / t.slices;
    return true;  // one task per call; priority is re-checked on the next call
  }
  return false;
}

uint32_t SliceScheduler::maxLateUs(int8_t id) const {
  return (id >= 0 && id < _count) ? _tasks[id].maxLate : 0;
}

uint32_t SliceScheduler::maxRunUs(int8_t id) const {
  return (id >= 0 && id < _count) ? _tasks[id].maxRun : 0;
}

uint32_t SliceScheduler::overrunCount(int8_t id) const {
  return (id >= 0 && id < _count) ? _tasks[id].overruns : 0;
}

void SliceScheduler::resetStats() {
  for (uint8_t i = 0; i < _count; i++) {
    _tasks[i].maxLate = 0;
    _tasks[i].maxRun = 0;
    _tasks[i].overruns = 0;
  }
}
