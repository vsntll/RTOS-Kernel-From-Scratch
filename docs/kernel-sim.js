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

export function createKernel(name, inheritance = false) {
  const s = scenarios[name];
  const k = {
    tick: 0, tasks: [], current: null, switches: 0, highDone: 0, note: "", trace: [],
    mutex: { holder: null, used: name === "inversion" },
    get finished() { return k.tasks.every((t) => t.state === "done"); },
    say(text) { k.note = text; },
    spawn(id, label, prio, run) { k.tasks.push({ id, label, prio, base: prio, run, state: "ready", wake: 0 }); },
    lock(t) {
      const h = k.mutex.holder;
      if (!h || h === t) { k.mutex.holder = t; k.say(`${t.id} (${t.label}) takes the mutex.`); return true; }
      t.waiting = true;
      if (inheritance && h.prio < t.prio) { h.prio = t.prio; k.say(`${t.id} needs the mutex ${h.id} holds, so ${h.id} inherits priority ${t.prio} and keeps the CPU.`); }
      else k.say(`${t.id} needs the mutex ${h.id} holds, so ${t.id} is blocked.`);
      return false;
    },
    unlock(t) {
      t.prio = t.base;
      k.mutex.holder = null;
      for (const w of k.tasks) if (w.waiting) { w.waiting = false; w.state = "ready"; }
      if (t.label === "low") k.say(`${t.id} releases the mutex.`);
    },
    // READY tasks in the order the scheduler would pick them from here.
    queue() {
      const n = k.tasks.length, from = last ? k.tasks.indexOf(last) + 1 : 0;
      const turn = (t) => (k.tasks.indexOf(t) - from + n) % n;
      return k.tasks.filter((t) => t.state === "ready").sort((a, b) => b.prio - a.prio || turn(a) - turn(b));
    },
    step() {
      if (k.finished) return;
      k.tick++;
      for (const t of k.tasks) if (t.wake && k.tick >= t.wake) { t.wake = 0; t.state = "ready"; }
      if (k.current && ++sinceSwitch >= s.slice) { k.current.state = "ready"; k.current = null; }
      if (!k.current) pick();
      // A task that blocks straight away uses no time, so the next one runs in the same tick.
      while (k.current) {
        const t = k.current, result = t.run(t, k);
        if (!result) break;
        t.state = result; k.current = null;
        if (result === "done") break;
        if (t.wake) break;
        pick();
      }
      k.trace.push(Object.fromEntries(k.tasks.map((t) => [t.id, t === ran ? "running" : t.state])));
    },
  };
  let sinceSwitch = 0, last = null, ran = null;
  function pick() {
    const ready = k.tasks.filter((t) => t.state === "ready");
    ran = null;
    if (!ready.length) return;
    const top = Math.max(...ready.map((t) => t.prio)), n = k.tasks.length, from = last ? k.tasks.indexOf(last) + 1 : 0;
    for (let i = 0; i < n; i++) {
      const t = k.tasks[(from + i) % n];
      if (t.state !== "ready" || t.prio !== top) continue;
      if (t !== last) { k.switches++; if (last && !k.note) k.say(reason(t, ready)); }
      t.state = "running"; k.current = ran = last = t; sinceSwitch = 0;
      return;
    }
  }
  const reason = (t, ready) => {
    const rest = ready.filter((r) => r !== t);
    if (!rest.length) return `${t.id} is the only task ready, so it runs.`;
    return rest.some((r) => r.prio === t.prio) ? `Same priority, so they take turns. ${t.id} is next.`
      : `${t.id} has the highest priority of the ready tasks (${t.prio}), so it runs.`;
  };
  s.start(k);
  return k;
}
