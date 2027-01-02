// Draws the scheduler simulation: one track (the CPU), a loop above for READY tasks, a siding below for BLOCKED ones.
import { createKernel, scenarios } from "./kernel-sim.js";

const $ = (q) => document.querySelector(q);
const view = $("[data-track]"), trace = $("[data-trace]"), say = $("[data-say]"), playBtn = $("[data-play]"), inheritBtn = $("[data-inherit]");
const NS = "http://www.w3.org/2000/svg";
const svg = (tag, attrs = {}, text) => {
  const el = document.createElementNS(NS, tag);
  for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, v);
  if (text !== undefined) el.textContent = text;
  return el;
};
const still = matchMedia("(prefers-reduced-motion: reduce)");
const captions = {
  turns: "3 tasks · tick slice = 3 · round-robin + preemption",
  urgent: "3 tasks · tick slice = 3 · A has a higher priority and sleeps between runs",
  inversion: "3 tasks · tick slice = 1 · A high, B medium, C low",
};
const NOTE = "A simulation of this kernel’s scheduling rules, running in your browser.";

let name = "turns", inherit = false, kernel, playing = false, timer = 0, geo, trains = {}, token;

// ---------- the track ----------
function layout() {
  const w = view.clientWidth, small = w < 700, H = small ? 300 : 286;
  const tw = small ? 66 : 148, th = small ? 34 : 42, mid = small ? 156 : 146, up = small ? 62 : 52, down = small ? 250 : 240;
  const edge = small ? 10 : Math.max(24, (w - 1248) / 2), dy = mid - up, cpu = small ? w * 0.7 : w * 0.6;
  const bend = small ? 26 : dy; // 45 degree bends, steeper on a phone
  const l = edge + (small ? 0 : 30), r = cpu - tw / 2 - (small ? 4 : 26); // the loop joins the line here
  const sr = cpu + tw / 2 + (small ? 4 : 26), sl = small ? l + 20 : w * 0.3;
  const end = small ? w - 4 : sr + 340;
  geo = { w, H, tw, th, mid, up, down, cpu, bend, l, r, sl, sr, small, end };
  const s = svg("svg", { viewBox: `0 0 ${w} ${H}`, width: w, height: H });
  const sbend = small ? 20 : down - mid;
  geo.sbend = sbend;
  const srr = small ? Math.min(w - 6, sr + sbend) : sr + sbend;
  geo.srr = srr;
  const defs = svg("defs"), hatch = svg("pattern", { id: "hatch", width: 7, height: 7, patternUnits: "userSpaceOnUse", patternTransform: "rotate(45)" });
  hatch.append(svg("rect", { class: "paper", width: 7, height: 7 }), svg("rect", { class: "ink", width: 2, height: 7 }));
  defs.append(hatch);
  s.append(defs,
    svg("path", { class: "rail", d: `M${l} ${mid}L${l + bend} ${up}H${r - bend}L${r} ${mid}` }),
    svg("path", { class: "rail", d: `M${sr} ${mid}L${srr} ${down}H${sl + sbend}L${sl} ${mid}` }),
    svg("path", { class: "main", d: `M0 ${mid}H${w}` }),
    svg("rect", { class: "section", x: cpu - tw / 2 - 12, y: mid - th / 2 - 12, width: tw + 24, height: th + 24 }),
    svg("text", { class: "zone", x: l + bend, y: up - th / 2 - 10 }, "READY"),
    svg("text", { class: "zone", x: cpu + tw / 2 + 12, y: mid - th / 2 - 22, "text-anchor": "end" }, "RUNNING"),
    svg("text", { class: "zone", x: sl + sbend, y: down - th / 2 - 10 }, "BLOCKED"),
  );
  view.replaceChildren(s);
  trains = {};
  for (const t of kernel.tasks) addTrain(s, t);
  token = svg("g", { class: "token" });
  token.append(svg("circle", { r: small ? 9 : 12 }), svg("circle", { class: "hole", r: small ? 3 : 4 }));
  s.append(token);
  place(0);
}

function addTrain(s, t) {
  const { tw, th, small } = geo, g = svg("g", { class: "train" });
  const body = svg("rect", { class: "body", x: -tw / 2, y: -th / 2, width: tw, height: th });
  g.append(body, svg("text", { class: "id", x: -tw / 2 + 10, y: small ? 6 : 8 }, t.id),
    svg("text", { class: "label", x: -tw / 2 + 34, y: 5 }, small ? "" : t.label), // a phone has room for the letter and priority only
    svg("text", { class: "prio", x: tw / 2 - 9, y: 5, "text-anchor": "end" }));
  s.append(g);
  trains[t.id] = { g, at: null, prio: g.lastChild, zone: null };
}

const readySlot = (i) => [geo.r - geo.bend - geo.tw / 2 - i * (geo.tw + 10), geo.up];
const blockedSlot = (i) => [(geo.small ? geo.sl + geo.sbend : geo.sl + geo.sbend + 40) + geo.tw / 2 + i * (geo.tw + 10), geo.down];

// Trains follow the rails: back along the line and up into the loop, down onto the line, or round through the siding.
function route(t, zone, to) {
  const { l, r, sl, srr, sr, mid, up, down, cpu, bend, sbend, w, tw } = geo, from = trains[t.id].zone, here = trains[t.id].at ?? [-tw, mid];
  const out = [here];
  if (from === "running" && zone === "ready") out.push([l, mid], [l + bend, up]);
  else if (from === "ready" && zone === "running") out.push([r - bend, up], [r, mid]);
  else if (from === "ready" && zone === "blocked") out.push([r - bend, up], [r, mid], [sr, mid], [srr, down]);
  else if (from === "running" && zone === "blocked") out.push([sr, mid], [srr, down]);
  else if (from === "blocked") { out.push([sl + sbend, down], [sl, mid]); if (zone === "ready") out.push([l, mid], [l + bend, up]); }
  else if (from === "ready" && zone === "done") out.push([r - bend, up], [r, mid]);
  else if (!from && zone === "ready") out.push([l, mid], [l + bend, up]);
  out.push(zone === "done" ? [w + tw, mid] : to);
  return out;
}

let frame = 0;
function place(ms) {
  const q = { ready: kernel.queue(), blocked: kernel.tasks.filter((t) => t.state === "blocked") }, moves = []; // next to run stands at the front of the loop
  for (const t of kernel.tasks) {
    if (!trains[t.id]) addTrain(view.firstChild, t);
    const tr = trains[t.id], to = t.state === "running" ? [geo.cpu, geo.mid] : t.state === "done" ? [geo.w + geo.tw, geo.mid] : t.state === "ready" ? readySlot(q.ready.indexOf(t)) : blockedSlot(q.blocked.indexOf(t));
    const pts = tr.zone === t.state ? [tr.at, to] : route(t, t.state, to);
    tr.zone = t.state;
    tr.g.setAttribute("class", `train is-${t.state}${t.prio > t.base ? " is-lent" : ""}`);
    tr.prio.textContent = geo.small ? t.prio : `prio ${t.prio}`;
    const len = pts.slice(1).map((p, i) => Math.hypot(p[0] - pts[i][0], p[1] - pts[i][1]));
    moves.push({ tr, pts, len, total: len.reduce((a, b) => a + b, 0) });
  }
  view.firstChild.append(token);
  token.style.display = kernel.mutex.used ? "" : "none";
  const t0 = performance.now(), holder = kernel.mutex.holder;
  cancelAnimationFrame(frame);
  const draw = (now) => {
    const p = ms ? Math.min(1, Math.max(0, (now - t0) / ms)) : 1, e = 1 - (1 - p) ** 3;
    for (const m of moves) {
      let d = m.total * e, i = 0;
      while (i < m.len.length - 1 && d > m.len[i]) d -= m.len[i++];
      const k = m.len[i] ? Math.min(1, d / m.len[i]) : 1, [a, b] = [m.pts[i], m.pts[i + 1]];
      m.tr.at = [a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k];
      m.tr.g.setAttribute("transform", `translate(${m.tr.at[0].toFixed(1)} ${m.tr.at[1].toFixed(1)})`);
    }
    // The holder carries the mutex; when it is free it hangs beside the CPU.
    const at = holder ? [trains[holder.id].at[0] - geo.tw / 2, trains[holder.id].at[1] - geo.th / 2] : [geo.cpu - geo.tw / 2 - 12, geo.mid + geo.th / 2 + 12];
    token.setAttribute("transform", `translate(${at[0].toFixed(1)} ${at[1].toFixed(1)})`);
    if (p < 1) frame = requestAnimationFrame(draw);
  };
  draw(t0);
}

// ---------- the trace under it ----------
function drawTrace() {
  const n = scenarios[name].length, ids = ["A", "B", "C"];
  trace.replaceChildren(...ids.map((id) => {
    const row = document.createElement("div"), label = document.createElement("span"), bar = document.createElement("div");
    row.className = "track-row"; label.className = "track-name"; bar.className = "track";
    label.textContent = `TASK ${id}`;
    for (let i = 0; i < kernel.trace.length;) {
      const st = kernel.trace[i][id]; let j = i;
      while (j < kernel.trace.length && kernel.trace[j][id] === st) j++;
      if (st && st !== "done") {
        const seg = document.createElement("i");
        seg.className = st; seg.style.left = `${(i / n) * 100}%`; seg.style.width = `${((j - i) / n) * 100}%`;
        bar.append(seg);
      }
      i = j;
    }
    row.append(label, bar);
    return row;
  }), axis(n));
}
function axis(n) {
  const el = document.createElement("div");
  el.className = "axis";
  for (let i = 0; i <= n; i += n / 4) { const s = document.createElement("span"); s.textContent = i; s.style.left = `${(i / n) * 100}%`; el.append(s); }
  return el;
}

// ---------- running it ----------
const show = (text) => { if (text) say.textContent = text; };
function step() {
  kernel.note = "";
  kernel.step();
  $("[data-tick]").textContent = kernel.tick;
  show(kernel.note);
  place(still.matches ? 0 : Math.min(420, scenarios[name].ms * scenarios[name].slice * 0.9 + 140));
  drawTrace();
  if (kernel.finished) finish();
}
function finish() {
  play(false);
  playBtn.textContent = "Run again";
  if (name !== "inversion") return show(`All three tasks finished in ${kernel.tick} ticks.`);
  show(inherit
    ? `A (high) finished after ${kernel.highDone} ticks. C borrowed its priority, so B could not hold things up.`
    : `A (high) finished after ${kernel.highDone} ticks, stuck behind B, which never needed the mutex. Switch on priority inheritance and run it again.`);
}
function play(on) {
  playing = on;
  clearInterval(timer);
  say.setAttribute("aria-live", on ? "off" : "polite"); // announce single steps and results, not every tick
  playBtn.textContent = on ? "Pause" : kernel.tick && !kernel.finished ? "Resume" : "Run";
  if (on && !kernel.tick) show("Three tasks, one CPU.");
  if (on) timer = setInterval(step, scenarios[name].ms);
}
function load(next, lend = inherit) {
  name = next; inherit = lend;
  kernel = createKernel(name, inherit);
  play(false);
  document.querySelectorAll("[data-run]").forEach((b) => b.setAttribute("aria-pressed", String(b.dataset.run === name)));
  inheritBtn.hidden = name !== "inversion";
  inheritBtn.setAttribute("aria-checked", String(inherit));
  $("[data-caption]").textContent = captions[name];
  $("[data-note]").textContent = NOTE + (name === "inversion" ? " The C demo itself recorded 100 ticks without inheritance and 59 with it." : "");
  $("[data-tick]").textContent = 0;
  show("Three tasks, one CPU. Press Run.");
  layout(); drawTrace();
}

document.querySelectorAll("[data-run]").forEach((b) => b.addEventListener("click", () => { load(b.dataset.run); play(true); }));
inheritBtn.addEventListener("click", () => { load(name, !inherit); play(true); });
playBtn.addEventListener("click", () => { if (playing) return play(false); if (kernel.finished) load(name); play(true); });
$("[data-step]").addEventListener("click", () => { if (kernel.finished) load(name); play(false); step(); if (!kernel.finished) playBtn.textContent = "Resume"; });

// Width changes, and coming back from another tab where the view had no width.
let lastW = 0;
new ResizeObserver(() => { const w = view.clientWidth; if (w && w !== lastW) { lastW = w; layout(); } }).observe(view);
// Nothing runs while the line is off screen.
let resume = false;
new IntersectionObserver(([e]) => {
  if (!e.isIntersecting && playing) { play(false); resume = true; }
  else if (e.isIntersecting && resume) { resume = false; play(true); }
}).observe(view);

load("turns");
resume = !still.matches;
