// node --test tests/site/
import test from "node:test";
import assert from "node:assert/strict";
import { createKernel, scenarios } from "../../docs/kernel-sim.js";

const run = (name, inherit) => { const k = createKernel(name, inherit); while (!k.finished && k.tick < 500) { k.note = ""; k.step(); } return k; };

test("every scenario finishes inside its drawn length, with at most one task running per tick", () => {
  for (const name of Object.keys(scenarios)) for (const inherit of [false, true]) {
    const k = run(name, inherit);
    assert.ok(k.finished && k.tick <= scenarios[name].length, `${name}: ${k.tick}`);
    for (const row of k.trace) assert.ok(Object.values(row).filter((s) => s === "running").length <= 1);
  }
});

test("inheritance fixes the inversion by about what the C demo recorded (100 ticks without, 59 with)", () => {
  assert.ok(Math.abs(run("inversion", false).highDone - 100) <= 1);
  assert.equal(run("inversion", true).highDone, 59);
});

test("equal priorities share the CPU evenly, three ticks at a time", () => {
  const order = run("turns").trace.map((r) => Object.keys(r).find((id) => r[id] === "running")).join("");
  assert.equal(order, "AAABBBCCC".repeat(4));
});

test("the urgent task runs as soon as it wakes and its slice comes up", () => {
  const k = run("urgent");
  assert.equal(k.trace.filter((r) => r.A === "running").length, 8);
  assert.ok(k.trace.every((r) => !(r.A === "ready" && r.B === "ready" && r.C === "ready")));
});

test("the front of the ready queue is the task that runs at the next switch", () => {
  const k = createKernel("turns");
  while (!k.finished) {
    const before = k.current?.id, next = k.queue()[0]?.id;
    k.step();
    const now = Object.keys(k.trace.at(-1)).find((id) => k.trace.at(-1)[id] === "running");
    if (now !== before && next) assert.equal(now, next, `tick ${k.tick}`);
  }
});
