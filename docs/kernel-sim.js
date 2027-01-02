// A small model of the kernel's scheduling rules (rtos/src/scheduler.c and sync.c), not the C code itself:
// the highest-priority READY task runs, equal priorities take turns, and a task blocked on a mutex
// lends its priority to the holder when inheritance is on.

// Each program runs one tick of its task. It returns "blocked", "done" or nothing.
const work = (ticks) => (t) => { t.did = (t.did ?? 0) + 1; return t.did >= ticks ? "done" : ""; };

// Same shape as rtos/examples/priority_inversion_demo.c. low's work is sized to land near the recorded run.
const LOW_WORK = 58, MEDIUM_TIMEOUT = 40;
const low = (t, k) => {
  if (!t.did) { k.lock(t); k.spawn("B", "medium", 5, medium); k.spawn("A", "high", 10, high); }
  t.did = (t.did ?? 0) + 1;
  if (t.did >= LOW_WORK) { k.unlock(t); return "done"; }
};
const medium = (t, k) => (k.tick > MEDIUM_TIMEOUT || k.highDone ? "done" : "");
const high = (t, k) => {
  if (!k.lock(t)) return "blocked";
  k.unlock(t);
  k.highDone = k.tick;
  return "done";
};

// Runs for two ticks, then sleeps for eight.
const urgent = (t, k) => {
  t.did = (t.did ?? 0) + 1;
  if (t.did >= 8) return "done";
  if (t.did % 2 === 0) { t.wake = k.tick + 8; k.say(`${t.id} sleeps for 8 ticks, so the others get the CPU.`); return "blocked"; }
};

export const scenarios = {
  inversion: { slice: 1, ms: 95, length: 100, start: (k) => k.spawn("C", "low", 1, low) },
  turns: { slice: 3, ms: 190, length: 36, start: (k) => ["A", "B", "C"].forEach((id) => k.spawn(id, "task", 5, work(12))) },
  urgent: { slice: 3, ms: 190, length: 40, start: (k) => { k.spawn("A", "high", 10, urgent); k.spawn("B", "task", 5, work(16)); k.spawn("C", "task", 5, work(16)); } },
};

