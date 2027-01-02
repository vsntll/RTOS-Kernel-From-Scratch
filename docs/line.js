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

