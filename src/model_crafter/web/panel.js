// model-crafter's page, laid out as SolidWorks and NX are:
//   ribbon (commands by task) · navigators on the left (Assembly: the parts, each with the detected bores and shafts under it;
//   Robot: links and joints in their chain) · the active command's dialog above them (OK, Apply, Cancel: Cancel undoes it) · the 3D view with
//   its heads-up toolbar (view commands only) · a cue line (what to do next) and a status bar.
// The server owns the 3D view (selection, shown parts, picks: events "view", "picked"); this page owns the robot (S.spec, sent
// whole to /api/spec).
"use strict";

const $ = (id) => document.getElementById(id);
function h(tag, attrs = {}, ...ch) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v === undefined || v === null || v === false) continue;
    if (k === "class") el.className = v;
    else if (k.startsWith("on")) el.addEventListener(k.slice(2), v);
    else if (k === "style") el.setAttribute("style", v);
    else if (k === "value") el.value = v;
    else if (k === "checked") el.checked = !!v;
    else el.setAttribute(k, v === true ? "" : v);
  }
  for (const c of ch.flat()) if (c !== null && c !== undefined && c !== false) el.append(c instanceof Node ? c : document.createTextNode(String(c)));
  return el;
}
const kids = (...a) => a.flat().filter((x) => x !== null && x !== undefined && x !== false);
const put = (el, ...a) => el.replaceChildren(...kids(...a));
const fmt = (x, n = 1) => (+x).toFixed(n);
const LINK_RGB = [[70, 120, 220], [230, 120, 50], [60, 170, 100], [200, 70, 150], [215, 180, 40], [50, 180, 195], [140, 100, 215], [175, 120, 80], [110, 150, 50], [225, 80, 90]];
const rgb = (k) => `rgb(${LINK_RGB[k % LINK_RGB.length].join(",")})`;
const KIND = { part: ["◧", "part"], motor: ["⚙", "motor (a solid block)"], small: ["⊙", "screw, nut, pin"] };
const PRINCIPAL = { "+x": [1, 0, 0], "-x": [-1, 0, 0], "+y": [0, 1, 0], "-y": [0, -1, 0], "+z": [0, 0, 1], "-z": [0, 0, -1] };

const S = { axOpen: new Set(), axShut: new Set(), partAx: new Map(), parts: [], byId: new Map(), spec: null, mats: {}, sel: [], shown: [], mode: null, open: new Set(), q: "", kind: "all", last: null, flat: [],
  axes: [], axActive: [], axAll: false, openLink: 1, loaded: false, nav: "assembly", dlg: null, job: null, skipSmall: true };

async function api(path, body) {   // (what is changed here is saved before anything else is asked of the server; `of`: the STEP this page shows)
  try {
    if (body && path !== "/api/spec" && saveT) await saveSpec(true);
    if (body) S.flight = (S.flight || 0) + 1;
    try { const r = await vw.api(path, body && !Array.isArray(body) ? { ...body, of: S.path } : body); if (r && r.rev && r.spec) S.rev = r.rev; return r; } finally { if (body) S.flight--; }
  } catch (e) { say(String(e.message || e), "bad"); cue(String(e.message || e)); throw e; }
}
function say(t, cls) { const s = $("status"); s.textContent = t; s.className = "vw-pill " + (cls || ""); }
function cue(t) { $("cueline").textContent = t; }

// ================================================================ loading
async function load() {
  const st = await vw.api("/api/state");
  $("file").textContent = st.file; $("file").title = st.path;
  S.mats = st.materials; S.spec = st.spec; S.rev = st.rev; S.openLink = st.open_link || 1; S.solidcraft = st.solidcraft; S.scweb = st.solidcraft_web; S.fcweb = st.freecad_web; S.fcnative = !!st.freecad_native && !new URLSearchParams(location.search).has("fcweb"); S.uploads = st.uploads || 1;
  S.tint = st.tint; S.arrows = S.arrows || "auto"; S.frames = S.frames || "all";
  say(st.status, st.loaded ? "ok" : "");
  if (!st.loaded) return;
  S.loaded = true; S.path = st.path; S.root = null; S.axSig = null;
  S.parts = st.parts; S.byId = new Map(S.parts.map((p) => [p.id, p]));
  number(); S.depth = sharedDepth(); viewSync(st.view);
  $("st-parts").textContent = `${S.parts.length} parts`;
  for (const key of openKeys()) S.open.add(key);
  if (st.report) S.report = { ...st.report, file: st.file };
  S.diff = st.diff || null;
  if (st.job && (st.job.state === "done" || st.job.state === "failed")) S.job = st.job;
  if (S.job && S.job.state === "done" && !S.jobSig) S.jobSig = specSig();   // (an export from before this page: taken as current)
  vw.api("/api/edits").then((r) => { S.nedits = (r.edits || []).length; renderFlow(); }).catch(() => {});
  S.axesIn = false; S.review = null;   // (the joints are not judged before the bores are found)
  renderTree(); renderRobotNav(); const axes = loadAxes(); loadColours(); status(); loadConfigs();
  if (S.dlg) renderDialog();
  cue("Finding the parts' bores and checking the robot…");
  try { await axes; await reviewNow(); } catch (e) { /* the workflow bar shows what is known */ }
  const said = S.robotSaid; S.robotSaid = null;
  if (said && said.length) { const lost = st.report ? st.report.lost.length : 0; cue(`${lost ? `⚠ ${lost} of the robot's parts not found after the edit · ` : ""}The edit: ${said.join(" · ")}`); return; }
  if (!S.loaded || S.dlg) return;
  const nx = S.next;
  cue(nx ? `Next: ${nx.t} — ${String(nx.hint || nx.d).replace(/\.$/, "")}. (The workflow bar: a click on a step opens what it needs.)` : "The robot is built and checked: open it in robot-studio.");
}
function number() {
  const seen = new Map();
  for (const p of S.parts) { const k = `${p.group}|${p.name}`; seen.set(k, (seen.get(k) || 0) + 1); p._i = seen.get(k); p._k = k; }
  for (const p of S.parts) p._many = seen.get(p._k) > 1;
}
const label = (p) => (p._many ? `${p.name} <${p._i}>` : p.name);
const segs = (p) => (p.group || "").split("/").map((s) => s.trim()).filter(Boolean);
const topLevel = () => [...new Set(S.parts.map((p) => segs(p).slice(0, 1).join(" / ")).filter(Boolean))];
function sharedDepth() {   // the levels every part shares (1: the file's top assembly; a file SolidCraft wrote again: 2, under "import")
  const P = S.parts.map(segs).filter((q) => q.length > 1);
  let n = 0;
  while (P.length && P.every((q) => q.length > n) && new Set(P.map((q) => q[n])).size === 1) n++;
  return Math.max(1, n);
}
const openKeys = () => [...new Set(S.parts.flatMap((p) => segs(p).slice(0, S.depth).map((_, i, a) => a.slice(0, i + 1).join(" / "))))];   // (the shared levels, open)
const subOf = (p) => segs(p)[S.depth] || "(top)";
// ---- colours: a part's as the URDF will have it (bound to it, else the STEP's, else its link's, else grey); its faces keep the STEP's
const DEFAULT_HEX = "#b4b9c3";
function partHex(id) {
  const b = S.spec && S.spec.colors && S.spec.colors[id];
  if (b) return b;
  const st = S.colors && S.colors.parts && S.colors.parts[id];
  if (st) return st;
  const k = linkOf(id);
  return (k >= 0 && S.spec.links[k].color) || DEFAULT_HEX;
}
function pickColour(start, done) {   // the browser's colour chooser, opened from a click
  const inp = h("input", { type: "color", value: start || DEFAULT_HEX, style: "position:fixed;left:-100px;top:0" });
  document.body.append(inp);
  inp.addEventListener("change", () => { done(inp.value); inp.remove(); });
  inp.addEventListener("blur", () => setTimeout(() => inp.remove(), 300));
  inp.click();
}
function bindColour(ids, hex) {
  S.spec.colors = S.spec.colors || {};
  for (const i of ids) { if (hex) S.spec.colors[i] = hex; else delete S.spec.colors[i]; }
  saveSpec(); renderTree();
  cue(hex ? `${ids.length} part${ids.length > 1 ? "s" : ""} coloured ${hex} (in the URDF; Robot → Part Colours shows them).` : `${ids.length} part${ids.length > 1 ? "s" : ""} back to the STEP's colour.`);
}
async function loadColours() { try { S.colors = await vw.api("/api/colors", {}); } catch (e) { S.colors = null; } renderTree(); }
function linkMap() {   // {part id: link index}, made again when the robot changes
  const sig = S.spec ? S.spec.links.map((L) => L.parts.length + L.name).join("|") + S.spec.links.reduce((a, L) => a + L.parts.reduce((x, i) => x + i, 0), 0) : "";
  if (S.lmSig !== sig) { S.lmSig = sig; S.lm = new Map(); (S.spec ? S.spec.links : []).forEach((L, k) => L.parts.forEach((i) => S.lm.set(i, k))); }
  return S.lm;
}
const linkOf = (id) => { const k = linkMap().get(id); return k === undefined ? -1 : k; };
const kindOk = (p) => S.kind === "all" || (S.kind === "unbound" ? linkOf(p.id) < 0 : S.kind === "nosmall" ? p.kind !== "small" : (p.kind || "part") === S.kind);
const visible = (p) => kindOk(p) && (!S.q || (p.name + " " + p.group).toLowerCase().includes(S.q));
// the robot reviewed (review.py): its findings feed the workflow bar and Evaluate → Check Robot
let reviewT = null;
function reviewSoon(ms = 600) { clearTimeout(reviewT); reviewT = setTimeout(reviewNow, ms); }
async function reviewNow() {
  if (!S.loaded || !S.spec) return;
  try { S.review = (await vw.api("/api/review", {})).findings || []; } catch (e) { return; }
  renderFlow(); if (S.dlg && S.dlg.kind === "review") renderDialog();
}
const findingsOf = (step) => (S.review || []).filter((f) => f.step === step);
const worst = (fs) => (fs.some((f) => f.level === "fail") ? "bad" : fs.some((f) => f.level === "warn") ? "warn" : null);
function status() { renderFlow(); if (S.spec) $("st-robot").textContent = `robot ${S.spec.name}: ${S.spec.links.length} links, ${S.spec.links.filter((L) => L.parent).length} joints`; }

// ================================================================ the 3D view
function viewSync(v) {
  S.sel = v.selected || []; S.shown = v.shown || []; S.mode = v.mode; S.isolated = !!v.isolated; S.exploded = !!v.exploded;
  $("see").checked = !!v.see_through;
  $("isobtn").classList.toggle("on", S.isolated); $("isobtn").textContent = S.isolated ? "◉ Exit Isolation" : "◉ Isolate";
  $("isobar").hidden = !S.isolated; $("isosay").textContent = `Isolated: ${S.shown.length} of ${S.parts.length} parts shown`;
  $("exbar").hidden = !S.exploded || (S.dlg && S.dlg.kind === "explode"); $("exbtn").classList.toggle("on", S.exploded);
  const c = $("selchip");
  c.className = "mc-chip" + (S.sel.length ? " on" : "");
  put(c, S.sel.length ? `${S.sel.length} selected` : "nothing selected", S.sel.length ? h("span", { class: "x", title: "select nothing (Esc)", onclick: () => select([]) }, "×") : null);
  dkView();   // (the SolidCraft view follows)
}
async function view(op, extra = {}) { const r = await api("/api/view", { op, ...extra }); viewSync(r); renderAll(); return r; }
const select = (ids, mode = "set") => view("select", { ids, mode });
const isolate = (ids) => view("isolate", { ids });
const exitIsolate = () => view("exit_isolate");
function toggleIsolate() { if (S.isolated) exitIsolate(); else if (S.sel.length) isolate(S.sel); else cue("Select parts first: Isolate shows only them (with their axes); Exit Isolation shows the rest again."); }
const cam = (op, extra = {}) => (DK.on ? dkFit(op, extra) : api("/api/camera", { op, ...extra }));
const hide = (ids) => view("hide", { ids });
const showMore = (ids) => view("add", { ids });
const showAll = () => view("show", { ids: S.parts.filter(visible).map((p) => p.id), frame: true });
const zoom = (ids) => (DK.on ? select(ids).then(() => cam("fit", { on: "sel" })) : view("zoom", { ids }));
const arrowsSync = () => api("/api/view", { op: "arrows", mode: arrowsMode(), frames: S.frames || "all", open_link: S.openLink });
function renderAll() { renderTree(); renderProps(); if (S.nav === "robot") renderRobotNav(); if (S.dlg && ["link", "measure", "joint", "edit", "adelete", "amove", "areplace", "collide", "asset"].includes(S.dlg.kind)) renderDialog(); }

// ================================================================ the Assembly navigator
function buildTree() {
  const root = { key: "", kids: new Map(), parts: [] };
  for (const p of S.parts) {
    let n = root;
    segs(p).forEach((s, i, a) => { const key = a.slice(0, i + 1).join(" / "); if (!n.kids.has(s)) n.kids.set(s, { key, name: s, kids: new Map(), parts: [], d: i }); n = n.kids.get(s); });
    n.parts.push(p.id);
  }
  const all = (n) => (n.all = [...n.parts, ...[...n.kids.values()].flatMap(all)]);
  all(root);
  return root;
}
function renderTree() {
  const el = $("tree"); if (!el || !S.loaded) { renderAsmCard(); return; }
  const keep = el.scrollTop, root = S.root || (S.root = buildTree());
  const vis = new Set(S.parts.filter(visible).map((p) => p.id)), shown = new Set(S.shown), sel = new Set(S.sel);
  const state = (ids, set) => { const n = ids.filter((i) => set.has(i)).length; return n === 0 ? "off" : n === ids.length ? "on" : "some"; };
  const eye = (ids) => { const s = state(ids, shown); return h("span", { class: "eye " + s, title: s === "off" ? "show" : "hide", onclick: (e) => { e.stopPropagation(); (s === "off" ? showMore : hide)(ids); } }, s === "off" ? "◌" : s === "some" ? "◐" : "●"); };
  const rows = []; S.flat = [];
  const axOn = $("axtree").checked, act = new Set(S.axActive), few = S.sel.length <= 4;
  const part = (p, d) => {
    S.flat.push(p.id);
    const k = linkOf(p.id), [ic, kt] = KIND[p.kind] || KIND.part;
    const axs = axOn ? S.partAx.get(p.id) || [] : [], axOpen = axs.length && (S.axOpen.has(p.id) || (few && sel.has(p.id) && !S.axShut.has(p.id)));
    rows.push(h("div", { class: `mc-row${sel.has(p.id) ? " sel" : ""}${p.meshed ? "" : " unmeshed"}${k >= 0 ? " bound" : ""}`, style: `--d:${d}${k >= 0 ? `;--c:${rgb(k)}` : ""}`, "data-id": p.id,
      title: `${p.name} · ${kt} · ${fmt(p.vol_cm3, 2)} cm³ · ${p.ext_mm.map(Math.round).join(" × ")} mm`,
      onclick: (e) => clickPart(e, p.id), ondblclick: () => zoom([p.id]), oncontextmenu: (e) => partMenu(e, [p.id], label(p)) },
      axs.length ? h("span", { class: "car", title: axOpen ? "hide its axes" : "its bores and shafts", onclick: (e) => { e.stopPropagation(); axToggle(p.id, axOpen); } }, axOpen ? "▾" : "▸") : h("span", { class: "car" }),
      p.meshed ? eye([p.id]) : h("span", { class: "eye off" }, "·"), h("span", { class: "ic " + p.kind }, ic),
      h("span", { class: "sw" + (S.spec && S.spec.colors && S.spec.colors[p.id] ? " bound" : ""), style: `background:${partHex(p.id)}`,
        title: `${partHex(p.id)}: ${S.spec && S.spec.colors && S.spec.colors[p.id] ? "bound to this part" : S.colors && S.colors.parts && S.colors.parts[p.id] ? "the STEP's" : "its link's or the default"}${S.colors && S.colors.faces && S.colors.faces[p.id] ? ` · ${S.colors.faces[p.id]} faces of other colours (the STEP's)` : ""} · click: choose a colour`,
        onclick: (e) => { e.stopPropagation(); const ids = S.sel.includes(p.id) ? S.sel : [p.id]; pickColour(partHex(p.id), (hx) => bindColour(ids, hx)); } }),
      h("span", { class: "nm" }, label(p)),
      k >= 0 ? h("span", { class: "tag jump", style: `--c:${rgb(k)}`, title: `in link ${S.spec.links[k].name}: click to open it in the Robot navigator`, onclick: (e) => { e.stopPropagation(); goLink(k); } }, `${S.spec.links[k].name} →`)
        : S.spec && S.spec.links.length > 1 ? h("span", { class: "mark unb" + (p.kind === "small" ? " small" : ""), title: p.kind === "small" ? "a screw or nut in no link: left out of the URDF (it moves with its assembly's link here)" : "in no link: it will not be in the URDF (right click → Add to …)" }, p.kind === "small" ? "○" : "⚠") : null,
      axs.length ? h("span", { class: "axn", title: `${axs.length} axes (bores, shafts)` }, `⌀${axs.length}`) : null,
      h("span", { class: "meta" }, p.vol_cm3 >= 1 ? `${fmt(p.vol_cm3)} cm³` : `${fmt(p.vol_cm3 * 1000, 0)} mm³`)));
    if (axOpen) for (const g of axGroups(axs)) {
      const a = g[0], n = g.length, others = a.parts.filter((i) => i !== p.id);
      const names = others.slice(0, 2).map((i) => label(S.byId.get(i) || { name: i })).join(", ") + (others.length > 2 ? ` +${others.length - 2}` : "");
      rows.push(h("div", { class: "mc-row axr" + (g.some((x) => act.has(x.i)) ? " sel" : ""), style: `--d:${d + 1}`,
        title: `${axDia(a)} mm · along ${axDir(a)} · through (${a.origin_mm.join(", ")}) mm · ${a.faces.length} faces${others.length ? ` · shared with ${others.length} parts` : ""}\nclick: draw it · Ctrl: two to measure · double click: zoom to its parts · right click: use it for a joint`,
        onclick: (e) => axClick(e, a.i), ondblclick: () => zoom(a.parts), oncontextmenu: (e) => axMenu(e, a) },
        h("span", { class: "car" }), h("span", { class: "ic ax" }, "⌀"), h("span", { class: "dia" }, axDia(a)), h("span", { class: "dir" }, axDir(a)),
        n > 1 ? h("span", { class: "tag", style: "--c:#64748b", title: `${n} axes alike (holes of a pattern)` }, `×${n}`) : null,
        h("span", { class: "nm vw-hint" }, others.length ? `with ${names}` : "its own"),
        ...jointsOn(a).map((j) => h("span", { class: "tag", style: "--c:#e0612b" }, j))));
    }
  };
  const walk = (n) => {
    for (const c of n.kids.values()) {
      const ids = c.all.filter((i) => vis.has(i)); if (!ids.length) continue;
      const open = !!S.q || S.open.has(c.key), s = state(ids, sel);
      rows.push(h("div", { class: `mc-row asm ${s === "on" ? "sel" : s === "some" ? "half" : ""}`, style: `--d:${c.d}`,
        onclick: (e) => select(ids, e.ctrlKey || e.metaKey ? "toggle" : e.shiftKey ? "add" : "set"), ondblclick: () => zoom(ids), oncontextmenu: (e) => partMenu(e, ids, c.name) },
        h("span", { class: "car", onclick: (e) => { e.stopPropagation(); S.open.has(c.key) ? S.open.delete(c.key) : S.open.add(c.key); renderTree(); } }, open ? "▾" : "▸"),
        eye(ids), h("span", { class: "ic asm" }, "▤"), h("span", { class: "nm" }, c.name), ...asmBinding(ids), h("span", { class: "meta" }, ids.length)));
      if (open) { walk(c); for (const id of c.parts) if (vis.has(id)) part(S.byId.get(id), c.d + 1); }
    }
  };
  for (const id of root.parts) if (vis.has(id)) part(S.byId.get(id), 0);
  walk(root);
  put(el, rows); el.scrollTop = keep;
  renderProps(); renderAsmCard(); axLines();
}
function asmBinding(ids) {   // an assembly's links: its link's tag (all its parts in one), or how many links; its structural parts in none
  if (!S.spec || S.spec.links.length < 2) return [];
  const ks = new Map(); let unb = 0;
  for (const i of ids) { const k = linkOf(i); if (k >= 0) ks.set(k, (ks.get(k) || 0) + 1); else if ((S.byId.get(i) || {}).kind !== "small") unb++; }
  const out = [];
  if (ks.size === 1) { const [k] = ks.keys(); out.push(h("span", { class: "tag jump", style: `--c:${rgb(k)}`, title: `in link ${S.spec.links[k].name}: click to open it`, onclick: (e) => { e.stopPropagation(); goLink(k); } }, `${S.spec.links[k].name} →`)); }
  else if (ks.size > 1) out.push(h("span", { class: "tag", style: "--c:#7b8794", title: [...ks].map(([k, n]) => `${S.spec.links[k].name}: ${n}`).join(" · ") }, `${ks.size} links`));
  if (unb) out.push(h("span", { class: "unbn", title: `${unb} structural parts in no link` }, `⚠${unb}`));
  return out;
}
function goLink(k) {   // from a part to its link in the Robot navigator
  nav("robot"); chooseLink(k);
  const row = document.querySelector(`#robotnav [data-link="${k}"]`); if (row) row.scrollIntoView({ block: "nearest" });
}
// ---- the Assembly navigator's status card: how much of the assembly the robot holds, what is left out
function renderAsmCard() {
  const el = $("asmcard"); if (!el) return;
  if (!S.loaded) { put(el, h("div", { class: "vw-hint" }, "reading the assembly…")); return; }
  const links = S.spec ? S.spec.links : [], lm = linkMap();
  const P = S.parts, big = P.filter((p) => p.kind !== "small"), small = P.filter((p) => p.kind === "small");
  const bigIn = big.filter((p) => lm.has(p.id)).length, smallIn = small.filter((p) => lm.has(p.id)).length;
  const unb = big.filter((p) => !lm.has(p.id)), unbS = small.filter((p) => !lm.has(p.id));
  const robot = links.length > 1;
  const pct = (n, of) => (of ? Math.round((100 * n) / of) : 0);
  const stat = (cls, n, t, go) => h("div", { class: "stat " + cls }, h("span", { class: "n" }, n), h("span", {}, t), go || null);
  put(el, h("div", { class: "ch" }, h("b", {}, "Assembly"), h("span", { class: "meta" }, `${P.length} parts · ${S.axes.length} axes in ${S.partAx.size} parts`)),
    robot ? h("div", { class: "bar", title: `${bigIn} of ${big.length} structural parts in links` }, h("span", { style: `width:${pct(bigIn, big.length)}%;background:var(--ok)` }), h("span", { style: `width:${100 - pct(bigIn, big.length)}%;background:#f0b44c` })) : null,
    robot ? stat(unb.length ? "warn" : "ok", `${bigIn}/${big.length}`, `structural parts in ${links.length} links${unb.length ? "" : " ✓"}`, h("button", { class: "vw-btn small go", onclick: () => nav("robot"), title: "the Robot navigator" }, "Robot →"))
      : stat("warn", "–", "no robot yet: Robot → Links from Sub-assemblies", h("button", { class: "vw-btn small go", onclick: () => ribbon("robot") }, "Robot ▸")),
    configWaits() ? stat("warn", "★", `a finished robot is saved for this STEP: ${configWaits().name} (${configWaits().links} links)`,
      h("button", { class: "vw-btn small primary go", title: configWaits().path, onclick: () => openDialog("config") }, "Builder config…")) : null,
    robot && unb.length ? stat("bad", unb.length, `⚠ structural part${unb.length > 1 ? "s" : ""} in no link: not in the URDF`,
      h("span", { class: "go" }, h("button", { class: "vw-btn small", onclick: () => { select(unb.map((p) => p.id)); cue(`${unb.length} parts in no link selected: right click → Add to a link, or New Link.`); } }, "Select"),
        " ", h("button", { class: "vw-btn small" + (S.kind === "unbound" ? " primary" : ""), onclick: () => { S.kind = S.kind === "unbound" ? "all" : "unbound"; $("kindfilter").value = S.kind; renderTree(); } }, S.kind === "unbound" ? "List all" : "List them"))) : null,
    robot ? stat(unbS.length ? "" : "ok", `${smallIn}/${small.length}`, `screws and nuts in links${unbS.length ? ` (${unbS.length} left out: their mass not counted)` : " ✓"}`) : null);
}
function axToggle(id, open) {
  if (open) { S.axOpen.delete(id); S.axShut.add(id); } else { S.axOpen.add(id); S.axShut.delete(id); }
  renderTree();
}
function clickPart(e, id) {
  if (e.shiftKey && S.last != null && S.flat.includes(S.last)) {
    const a = S.flat.indexOf(S.last), b = S.flat.indexOf(id);
    return select(S.flat.slice(Math.min(a, b), Math.max(a, b) + 1), e.ctrlKey || e.metaKey ? "add" : "set");
  }
  S.last = id; select([id], e.ctrlKey || e.metaKey ? "toggle" : "set");
}
function reveal(id) {
  const p = S.byId.get(id); if (!p || S.nav !== "assembly") return;
  segs(p).forEach((_, i, a) => S.open.add(a.slice(0, i + 1).join(" / ")));
  renderTree();
  const row = document.querySelector(`#tree .mc-row[data-id="${id}"]`); if (row) row.scrollIntoView({ block: "nearest" });
}
function renderProps() { if (S.dlg && S.view === "dialog") { $("props").hidden = true; return; } renderPropsOnly(); }
function renderPropsOnly() {
  const el = $("props"); if (!el) return;
  const P = S.sel.map((i) => S.byId.get(i)).filter(Boolean), rho = (S.mats["aluminium 6061-T6"] || 2700) / 1000;
  if (!P.length) { put(el); el.hidden = true; return; }
  el.hidden = false;
  if (P.length === 1) {
    const p = P[0], k = linkOf(p.id);
    put(el, h("b", {}, label(p)), ` · ${(KIND[p.kind] || KIND.part)[1]} · ${fmt(p.vol_cm3, 2)} cm³ (${fmt(p.vol_cm3 * rho)} g aluminium) · ${p.ext_mm.map((x) => fmt(x)).join(" × ")} mm`,
      h("div", { class: "vw-hint" }, p.group || "(top)", k >= 0 ? ` · link ${S.spec.links[k].name}` : ""));
    return;
  }
  const v = P.reduce((a, p) => a + p.vol_cm3, 0), by = {};
  for (const p of P) { const s = subOf(p); by[s] = (by[s] || 0) + 1; }
  put(el, h("b", {}, `${P.length} parts`), ` · ${fmt(v)} cm³ (${fmt(v * rho, 0)} g aluminium)`, h("div", { class: "vw-hint" }, Object.entries(by).map(([k, n]) => `${k} (${n})`).join(" · ")));
}

// ================================================================ right click menus
function closeMenu() { const m = $("mc-menu"); if (m) m.remove(); }
function openMenu(e, ...items) {
  e.preventDefault(); closeMenu();
  const m = h("div", { id: "mc-menu", class: "mc-menu", style: `left:${e.clientX}px;top:${e.clientY}px` }, ...items);
  document.body.append(m);
  const r = m.getBoundingClientRect();
  if (r.bottom > innerHeight) m.style.top = `${Math.max(4, innerHeight - r.height - 4)}px`;
  if (r.right > innerWidth) m.style.left = `${Math.max(4, innerWidth - r.width - 4)}px`;
}
const item = (t, fn) => h("button", { onclick: () => { closeMenu(); fn(); } }, t);
function partMenu(e, ids, title) {
  if (!ids.every((i) => S.sel.includes(i))) select(ids);
  const links = S.spec ? S.spec.links : [];
  openMenu(e, h("div", { class: "t" }, `${title}${ids.length > 1 ? ` (${ids.length} parts)` : ""}`),
    item("Isolate", () => isolate(ids)), item("Hide", () => hide(ids)), item("Show", () => showMore(ids)), item("Zoom to", () => zoom(ids)),
    item("Show their axes", () => { $("axtree").checked = true; nav("assembly"); for (const i of ids) { S.axOpen.add(i); S.axShut.delete(i); } renderTree(); }),
    item("Isolate with their axes", () => { $("axtree").checked = true; nav("assembly"); for (const i of ids) { S.axOpen.add(i); S.axShut.delete(i); } isolate(ids); }),
    h("div", { class: "t" }, "Colour (in the URDF)"), item("Colour…", () => pickColour(partHex(ids[0]), (hx) => bindColour(ids, hx))),
    ids.some((i) => S.spec && S.spec.colors && S.spec.colors[i]) ? item("Back to the STEP's colour", () => bindColour(ids, null)) : null,
    h("div", { class: "t" }, "Collision"), item("Collides, as it fits", () => collideSet(ids, "fit")), item("Only seen", () => collideSet(ids, "none")), item("Collision Parts…", () => openDialog("collide")),
    h("div", { class: "t" }, "Robot"), item("New link of these parts…", () => newLink(ids)),
    ...links.map((L, k) => item(`Add to ${L.name}`, () => takeInto(k, ids))), item("Take out of its link", () => dropParts(ids)));
}
document.addEventListener("click", (e) => { if (!e.target.closest("#mc-menu")) closeMenu(); });

// ================================================================ the left panel: one view at a time
// the open command (a dialog) is a tab beside the Assembly and Robot navigators: each takes the whole height, none is stacked on another;
// going to a navigator keeps the command open in its tab (its OK, Apply, Cancel there)
function layout() {
  if (!S.view) S.view = S.dlg ? "dialog" : S.nav || "assembly";
  const d = S.dlg, onDlg = !!d && S.view === "dialog", asm = !onDlg && S.nav === "assembly", rob = !onDlg && S.nav === "robot";
  const tab = $("dlgtab");
  tab.hidden = !d;
  if (d) put(tab, h("span", { class: "dt" }, DLG[d.kind].title(d.k)), h("span", { class: "dx", title: "close it (OK)", onclick: (e) => { e.stopPropagation(); closeDialog(true); } }, "×"));
  for (const b of document.querySelectorAll("#navbar [data-nav]")) b.classList.toggle("on", b.dataset.nav === (onDlg ? "dialog" : S.nav));
  $("dialog").hidden = !onDlg; $("dialog").classList.add("full");
  $("selbar").hidden = $("axbar").hidden = !asm;
  $("asmcard").hidden = !asm;
  $("linkcard").hidden = !rob;
  for (const p of document.querySelectorAll(".nv[data-pane]")) p.hidden = onDlg || p.dataset.pane !== S.nav;
  if (onDlg) $("props").hidden = true; else renderPropsOnly();
  viewRules();
}
// ================================================================ navigators
function nav(name) {
  if (name === "dialog") { if (S.dlg) S.view = "dialog"; }
  else { S.nav = name; S.view = name; }
  layout();
  if (S.view === "assembly") renderTree(); else if (S.view === "robot") renderRobotNav();
}
// what the 3D view shows here: the detected axes (bores, shafts) while exploring the assembly or editing a link, a joint, a
// measure; everywhere else (the URDF, the simulator, masses, the review) the parts, the joints' arrows and the links' frames
const viewNow = () => S.view || S.nav || "assembly";
const axesHere = () => !!S.axForce || !!S.axPick || (viewNow() === "assembly" && !S.dlg) || (S.view === "assembly" && S.dlg && ["link", "joint", "measure"].includes(S.dlg.kind))
  || (viewNow() === "dialog" && S.dlg && ["link", "joint", "measure"].includes(S.dlg.kind));
const arrowsMode = () => (S.arrows === "auto" ? (axesHere() ? "open" : "all") : S.arrows);
let viewSig = "";
function viewRules() {
  const sig = `${arrowsMode()}|${S.frames}|${S.openLink}|${axesHere()}`;
  axLines();
  if (sig !== viewSig && S.loaded) { viewSig = sig; arrowsSync(); }
}
// ---- the Robot navigator: the base, then each joint and the link it moves, as a chain
function renderRobotNav() {
  const el = $("robotnav"); if (!el || !S.spec) return;
  const links = S.spec.links, byParent = new Map();
  links.forEach((L, k) => { const p = L.parent || ""; if (!byParent.has(p)) byParent.set(p, []); byParent.get(p).push(k); });
  const rows = [h("div", { class: "mc-row asm" }, h("span", { class: "ic" }, "⚙"), h("span", { class: "nm" }, S.spec.name), h("span", { class: "meta" }, `${links.length} links`))];
  const linkRow = (k, d) => {
    const L = links[k], on = k === S.openLink && !(S.dlg && S.dlg.kind === "joint");
    const mass = L.mass_kg ? `${L.mass_kg} kg` : `${fmt(L.parts.reduce((a, i) => a + ((S.byId.get(i) || {}).vol_cm3 || 0), 0) * (S.mats[L.material] || 2700) * 1e-6, 3)} kg`;
    rows.push(h("div", { class: "mc-row" + (on ? " sel" : ""), style: `--d:${d}`, "data-link": k, title: "click: its parts and axes shown in the 3D view · double click: edit the link", onclick: () => chooseLink(k), ondblclick: () => openDialog("link", k), oncontextmenu: (e) => linkMenu(e, k) },
      h("span", { class: "mc-dot", style: `background:${rgb(k)}` }), h("span", { class: "nm" }, h("b", {}, L.name)),
      L.parts.length ? h("span", { class: "mark ok", title: `${L.parts.length} parts` }, "✓") : h("span", { class: "mark bad", title: "no parts: add them (Edit Link)" }, "!"), h("span", { class: "meta" }, `${L.parts.length} parts · ${mass}`)));
  };
  const seen = new Set();
  const walk = (parent, d) => {
    for (const k of byParent.get(parent) || []) {
      if (seen.has(k)) continue;
      seen.add(k);
      const L = links[k];
      if (L.parent && L.joint) {
        const J = L.joint, on = S.dlg && S.dlg.kind === "joint" && S.dlg.k === k;
        rows.push(h("div", { class: "mc-row joint" + (on ? " sel" : ""), style: `--d:${d}`, title: "click: its arrow · double click: edit the joint", onclick: () => chooseLink(k, true), ondblclick: () => openDialog("joint", k), oncontextmenu: (e) => linkMenu(e, k) },
          h("span", { class: "ic ax" }, J.type === "prismatic" ? "⇕" : J.type === "fixed" ? "▬" : "⟲"), h("span", { class: "nm" }, J.name),
          (() => { const c = jointCheck(L); return h("span", { class: "mark " + (c.ok ? (c.soft ? "soft" : "ok") : "bad"), title: c.why }, c.ok ? (c.soft ? "◐" : "✓") : "!"); })(),
          h("span", { class: "meta" }, `${J.type} · ${axisText(J)}`)));
        linkRow(k, d + 1); walk(L.name, d + 1);
      } else { linkRow(k, d); walk(L.name, d + 1); }
    }
  };
  walk("", 0);
  for (const k of links.map((L, k) => k).filter((k) => !seen.has(k))) { rows.push(h("div", { class: "vw-hint", style: "padding: 2px 8px" }, `${links[k].name}: on ${links[k].parent}, which is not in the chain`)); linkRow(k, 1); }
  put(el, rows);
  renderLinkCard();
}
// ---- the Robot navigator's details card: the chosen link and its joint, with what to do next
function renderLinkCard() {
  const el = $("linkcard"); if (!el || !S.spec) return;
  const k = S.openLink, L = S.spec.links[k];
  if (!L) { put(el, h("div", { class: "vw-hint" }, "Choose a link below: its parts and axes are shown in the 3D view.")); return; }
  const J = L.parent ? L.joint : null, c = J ? jointCheck(L) : null, sj = S.sim && S.sim.running && J ? (S.sim.joints || []).find((x) => x.name === J.name) : null;
  const P = L.parts.map((i) => S.byId.get(i)).filter(Boolean), nSmall = P.filter((p) => p.kind === "small").length;
  const mass = L.mass_kg ? `${L.mass_kg} kg (typed)` : `${fmt(P.reduce((a, p) => a + p.vol_cm3, 0) * (S.mats[L.material] || 2700) * 1e-6, 3)} kg (${L.material})`;
  const kids = S.spec.links.filter((x) => x.parent === L.name).map((x) => x.name);
  const lim = J && (J.type === "revolute" ? `${J.lower}° … ${J.upper}°` : J.type === "prismatic" ? `${J.lower} … ${J.upper} mm` : J.type === "continuous" ? "none (continuous)" : "–");
  const par = S.spec.links.findIndex((x) => x.name === L.parent);
  put(el, h("div", { class: "ch" }, h("span", { class: "mc-dot", style: `background:${rgb(k)}` }), h("b", {}, L.name),
      L.parts.length ? h("span", { class: "mark ok" }, "✓") : h("span", { class: "mark bad", title: "no parts" }, "!"),
      h("span", { class: "meta" }, L.parent ? h("span", {}, "on ", h("span", { class: "mc-link", onclick: () => chooseLink(par) }, L.parent)) : "the base")),
    h("table", {}, h("tr", {}, h("th", {}, "parts"), h("td", {}, `${P.length}${nSmall ? ` (${nSmall} screws, nuts)` : ""}`, " ", h("span", { class: "mc-link", onclick: () => { nav("assembly"); select(L.parts); if (L.parts[0] != null) reveal(L.parts[0]); } }, "in the Assembly →"))),
      h("tr", {}, h("th", {}, "mass"), h("td", {}, mass)),
      kids.length ? h("tr", {}, h("th", {}, "carries"), h("td", {}, ...kids.flatMap((n, i) => [i ? ", " : "", h("span", { class: "mc-link", onclick: () => chooseLink(S.spec.links.findIndex((x) => x.name === n)) }, n)]))) : null,
      J ? h("tr", {}, h("th", {}, "joint"), h("td", {}, h("b", {}, J.name), ` · ${J.type}`, " ", h("span", { class: "mark " + (c.ok ? (c.soft ? "soft" : "ok") : "bad") }, c.ok ? (c.soft ? "◐" : "✓") : "!"))) : null,
      J && J.type !== "fixed" ? h("tr", {}, h("th", {}, "axis"), h("td", {}, axisText(J))) : null,
      J ? h("tr", {}, h("th", {}, "state"), h("td", { class: c.ok ? "" : "mc-bad" }, c.why)) : null,
      J && J.type !== "fixed" ? h("tr", {}, h("th", {}, "limits"), h("td", {}, `${lim} · ${J.effort} ${J.type === "prismatic" ? "N" : "N·m"} · ${J.velocity} ${J.type === "prismatic" ? "m/s" : "rad/s"}`)) : null,
      h("tr", {}, h("th", {}, "frame"), h("td", {}, (() => { const a = linkAxes(L); return !L.frame ? (L.parent ? "as the robot's frame" : "CAD axes") : a ? `x ${dirName(a[0])} · y ${dirName(a[1])} · z ${dirName(a[2])}` : "x and z along each other"; })(),
        " ", h("span", { class: "mc-link", onclick: () => openDialog("link", k) }, "set…"))),
      ((S.spec.tip && S.spec.tip.link) || chainEnd()) === L.name ? h("tr", {}, h("th", {}, "end effector"), h("td", {}, S.spec.tip && S.spec.tip.point_mm ? `tcp at (${S.spec.tip.point_mm.map((x) => fmt(x, 0)).join(", ")}) mm` : "this link (the tip)")) : null),
    sj ? jointRow(sj) : null,
    h("div", { class: "acts" }, h("button", { class: "vw-btn small", onclick: () => openDialog("link", k) }, "Edit link…"),
      J ? h("button", { class: "vw-btn small", onclick: () => openDialog("joint", k) }, "Edit joint…") : null,
      J ? h("button", { class: "vw-btn small", title: "click an axis line, or a part near its bore, in the 3D view", onclick: () => axPickOn(true, k) }, "Axis from 3D") : null,
      h("button", { class: "vw-btn small", onclick: () => cam("fit", { on: "sel" }) }, "Zoom to"),
      h("button", { class: "vw-btn small", onclick: () => isolate([...L.parts, ...(par >= 0 ? S.spec.links[par].parts : [])]) }, "Isolate with parent"),
      J && J.type !== "fixed" ? h("button", { class: "vw-btn small", title: "move this joint (the joint panel)", onclick: () => openDialog("joints") }, "Move ▸") : null));
}
const axisText = (J) => { const pre = Object.entries(PRINCIPAL).find(([, v]) => v.every((x, i) => Math.abs(x - J.axis[i]) < 1e-6)); return `${pre ? pre[0] : `(${J.axis.map((x) => fmt(x, 2)).join(", ")})`} at (${J.origin_mm.map((x) => fmt(x, 0)).join(", ")})`; };
function chooseLink(k, jointOnly) {
  if (k == null || k < 0 || !S.spec.links[k]) return;
  S.openLink = k;
  arrowsSync(); renderRobotNav();
  if (!jointOnly) select(S.spec.links[k].parts); else axLines();
  const L = S.spec.links[k];
  cue(`${L.name}: its parts highlighted${L.joint && L.parent ? `, ${L.joint.name}'s arrow and the axes through it and ${L.parent} drawn` : ""}. Double click to edit; the card above has the rest.`);
}
function linkMenu(e, k) {
  const L = S.spec.links[k];
  openMenu(e, h("div", { class: "t" }, L.name), item("Edit link…", () => openDialog("link", k)), L.parent ? item("Edit joint…", () => openDialog("joint", k)) : null, L.parent && L.joint ? item("Joint axis from the 3D view…", () => axPickOn(true, k)) : null,
    item("Select its parts", () => select(L.parts)), item("Isolate its parts", () => isolate(L.parts)), S.spec.links.length > 1 ? item("Delete link", () => removeLink(k)) : null);
}

// ---- the axes (reference geometry): listed under the parts they go through, in the Assembly navigator
async function loadAxes() {
  const r = await api("/api/axes", { min_d_mm: +$("mind").value || 0, small: $("axsmall").checked });
  S.axes = r.axes; S.axesIn = true; S.axActive = []; $("naxes").textContent = `${S.axes.length} ⌀`;
  axIndex(); renderFlow(); renderRobotNav(); renderTree(); reviewSoon(200);
}
function axIndex() {   // each part's axes (those the filter lets through): shared ones first, then the larger
  const shared = $("axshared").checked;
  S.partAx = new Map();
  for (const a of S.axes) {
    if (shared && a.parts.length < 2) continue;
    for (const i of a.parts) { if (!S.partAx.has(i)) S.partAx.set(i, []); S.partAx.get(i).push(a); }
  }
  for (const L of S.partAx.values()) L.sort((x, y) => (y.parts.length > 1) - (x.parts.length > 1) || y.area_mm2 - x.area_mm2);
  $("axcount").textContent = `${S.partAx.size} parts with axes`;
}
function axGroups(list) {   // (identical axes: same direction, diameters and parts: a bolt circle's holes, one row)
  const groups = new Map();
  for (const a of list) {
    const key = `${axDir(a)}|${a.diameters_mm.join(",")}|${a.parts.join(",")}`;
    if (!groups.has(key)) groups.set(key, []);
    groups.get(key).push(a);
  }
  return [...groups.values()];
}
const axDia = (a) => (a.diameters_mm.length > 1 ? `Ø ${a.diameters_mm[0]}–${a.diameters_mm[a.diameters_mm.length - 1]}` : `Ø ${a.diameters_mm[0]}`);
const axDir = (a) => a.along || `(${a.axis.map((x) => fmt(x, 2)).join(", ")})`;
function onLine(a, axis, origin) {
  const n = Math.hypot(...axis); if (!n) return false;
  const u = axis.map((x) => x / n), dot = Math.abs(u[0] * a.axis[0] + u[1] * a.axis[1] + u[2] * a.axis[2]);
  if (dot < Math.cos(Math.PI / 90)) return false;
  const d = origin.map((x, i) => x - a.origin_mm[i]), t = d.reduce((s, x, i) => s + x * a.axis[i], 0);
  return Math.hypot(...d.map((x, i) => x - t * a.axis[i])) < 1.5;
}
const jointsOn = (a) => (S.spec ? S.spec.links.filter((L) => L.parent && L.joint && onLine(a, L.joint.axis, L.joint.origin_mm)).map((L) => L.joint.name) : []);
// the axes drawn in the 3D view: every one (Temporary Axes), those through the open joint's link and its parent (in the joint
// dialog: through both links first), or those of the selected parts
function axDrawn() {
  const shared = $("axshared").checked, ok = (a) => !shared || a.parts.length >= 2;
  if (S.axAll) return S.axes.filter(ok);
  const linkK = S.dlg && S.dlg.kind === "joint" ? S.dlg.k : S.nav === "robot" && !S.dlg ? S.openLink : null;
  if (linkK != null && S.spec && S.spec.links[linkK]) {
    const L = S.spec.links[linkK], par = L && S.spec.links.find((x) => x.name === L.parent);
    if (!L) return [];
    const mine = new Set(L.parts), theirs = new Set(par ? par.parts : []);
    const both = (a) => a.parts.some((i) => mine.has(i)) && a.parts.some((i) => theirs.has(i));
    const fromNav = !(S.dlg && S.dlg.kind === "joint");   // (a link chosen in the Robot navigator: its own axes; a joint's dialog: its parent's too)
    return S.axes.filter((a) => ok(a) && a.parts.some((i) => mine.has(i) || (!fromNav && theirs.has(i)))).sort((x, y) => both(y) - both(x) || y.area_mm2 - x.area_mm2);
  }
  if (!$("axtree").checked && !(S.dlg && S.dlg.kind === "measure")) return [];
  return [...new Set(S.sel.flatMap((i) => S.partAx.get(i) || []))];
}
function axClick(e, i) {
  if (S.dlg && S.dlg.kind === "joint") { S.axActive = [i]; useAxis(S.axes[i], S.dlg.k); renderTree(); return; }
  const measuring = S.dlg && S.dlg.kind === "measure";
  S.axActive = e.ctrlKey || e.metaKey || measuring ? (S.axActive.includes(i) ? S.axActive.filter((x) => x !== i) : [...S.axActive, i].slice(-2)) : S.axActive.length === 1 && S.axActive[0] === i ? [] : [i];
  renderTree();
  if (measuring) renderDialog();
  const a = S.axes[i]; if (a && S.axActive.includes(i)) cue(`${axDia(a)} mm along ${axDir(a)} through ${a.parts.length} parts${jointsOn(a).length ? ` · joint ${jointsOn(a).join(", ")}` : ""}. Right click: use it for a joint.`);
}
function axLines() {
  if (!axesHere() && !S.axAll) { const sig = "[]"; if (sig !== S.axSig) { S.axSig = sig; api("/api/axes_show", { lines: [] }); } return; }
  let listed = axDrawn();
  if (S.axPick && !(S.dlg && S.dlg.kind === "joint") && !S.axAll) {   // (picking for any joint: the axes of the parts shown, to click)
    const shown = new Set(S.shown), shared = $("axshared").checked;
    listed = S.axes.filter((a) => (!shared || a.parts.length >= 2) && a.parts.some((i) => shown.has(i)));
  }
  const many = S.axAll || S.axPick || listed.length <= 40;   // (the listed axes drawn when they are few: a part's own, a joint's links')
  const idx = new Set([...(many ? listed.slice(0, 200).map((a) => a.i) : listed.slice(0, 40).map((a) => a.i)), ...S.axActive]);
  const lines = [...idx].filter((i) => S.axes[i]).map((i) => { const a = S.axes[i]; return { i, axis: a.axis, origin_mm: a.origin_mm, length_mm: a.length_mm, parts: a.parts, active: S.axActive.includes(i), label: S.axActive.includes(i) ? `${axDia(a)} ${axDir(a)}` : "" }; });
  const sig = JSON.stringify(lines);
  if (sig !== S.axSig) { S.axSig = sig; api("/api/axes_show", { lines }); }
}
function axFor(a) {   // the joints an axis may be for: ★ through both the link and its parent first, then through the link or the parent
  const P = new Set(a.parts);
  return S.spec.links.map((L, k) => {
    if (!L.parent || !L.joint || L.joint.type === "fixed") return null;
    const par = S.spec.links.find((x) => x.name === L.parent), m = L.parts.some((i) => P.has(i)), p = !!par && par.parts.some((i) => P.has(i));
    return { L, k, score: (m && p ? 2 : m || p ? 1 : 0) + (onLine(a, L.joint.axis, L.joint.origin_mm) ? 0.5 : 0), on: onLine(a, L.joint.axis, L.joint.origin_mm), both: m && p };
  }).filter(Boolean).sort((x, y) => y.score - x.score || x.k - y.k);
}
function axMenu(e, a) {
  const c = axFor(a), good = c.filter((x) => x.score >= 1), rest = c.filter((x) => x.score < 1);
  const it = (x) => item(`${x.both ? "★ " : ""}${x.L.joint.name} · ${x.L.name} on ${x.L.parent}${x.on ? " (on it now)" : ""}`, () => {
    useAxis(a, x.k); S.cueNext = `${x.L.joint.name}: ${axDia(a)} mm along ${axDir(a)}. OK keeps it; click another axis to change it.`;
    if (!(S.dlg && S.dlg.kind === "joint" && S.dlg.k === x.k)) openDialog("joint", x.k); else { cue(S.cueNext); S.cueNext = null; }
  });
  openMenu(e, h("div", { class: "t" }, `${axDia(a)} mm along ${axDir(a)} · ${a.parts.length} parts`),
    c.length ? h("div", { class: "t" }, "Set as the joint axis of") : h("div", { class: "t" }, "no joints yet: Robot → Links, then Joints"),
    ...good.map(it), rest.length ? h("details", { class: "mc-more" }, h("summary", {}, `other joints (${rest.length})`), ...rest.map(it)) : null,
    h("div", { class: "t" }, "Its parts"), item("Select them", () => select(a.parts)), item("Isolate them", () => isolate(a.parts)));
}
// picking an axis in the 3D view: its line (always clickable) or, while picking, a part near its bore
async function axPickOn(on, forLink = null) {
  if (on) dkLeave("Axes are picked");
  S.axPick = !!on; S.axPickFor = on ? forLink : null;
  if (on && S.mode && S.mode.startsWith("jax")) await pickFaces(null);
  await api("/api/axis_pick", { on: S.axPick, shared: $("axshared").checked });
  const b = document.querySelector('[data-cmd="axpick"]'); if (b) b.classList.toggle("on", S.axPick);
  const k = S.dlg && S.dlg.kind === "joint" ? S.dlg.k : S.axPickFor, L = k != null && S.spec.links[k];
  $("pickbar").hidden = !S.axPick;
  $("picksay").textContent = L ? `Click an axis line, or a part near its bore: the axis of ${L.joint.name} (${L.name})` : "Click an axis line, or a part near its bore, then choose its joint";
  if (S.axPick) cue(S.cueNext || $("picksay").textContent + ". Esc or Done stops.");
  S.cueNext = null;
  axLines(); if (S.dlg && S.dlg.kind === "joint") renderDialog();
}
function axisPicked(d) {
  if (d.i == null || !S.axes[d.i]) { const p = S.byId.get(d.part); cue(`No ${$("axshared").checked ? "shared " : ""}axis near the click (on ${p ? label(p) : "a part"}): click nearer a bore or a shaft, or untick shared.`); return; }
  const a = S.axes[d.i];
  S.axActive = [d.i];
  const host = d.part != null ? d.part : a.parts[0]; S.axOpen.add(host); S.axShut.delete(host);
  if (S.nav === "assembly") reveal(host); else renderTree();
  const k = S.dlg && S.dlg.kind === "joint" ? S.dlg.k : S.axPickFor;
  if (S.dlg && S.dlg.kind === "measure") { S.axActive = [...new Set([...(S.prevAx || []), d.i])].slice(-2); S.prevAx = S.axActive; renderTree(); renderDialog(); return; }
  if (k != null && S.spec.links[k] && S.spec.links[k].joint) {
    useAxis(a, k);
    if (!(S.dlg && S.dlg.kind === "joint")) { axPickOn(false); openDialog("joint", k); }
    cue(`${S.spec.links[k].joint.name}: ${axDia(a)} mm along ${axDir(a)} (picked in the 3D view). OK to keep it, or click another.`);
    return;
  }
  const r = document.getElementById("vw-view").getBoundingClientRect(), sp = d.screen || [0.5, 0.5];
  axMenu({ preventDefault() {}, clientX: r.left + sp[0] * r.width, clientY: r.top + sp[1] * r.height }, a);
}
function useAxis(a, k) {
  const J = S.spec.links[k].joint;
  J.axis = a.axis.map((x) => +x.toFixed(6)); J.origin_mm = a.origin_mm.map((x) => +x.toFixed(3));
  saveSpec(); arrowsSync(); renderTree(); renderRobotNav(); if (S.dlg) renderDialog();
  cue(`${J.name}: ${axDia(a)} mm along ${axDir(a)}. OK to keep it.`);
}
function measure() {
  const A = S.axActive.map((i) => S.axes[i]).filter(Boolean);
  if (A.length !== 2) return null;
  const [a, b] = A, dot = Math.min(1, Math.abs(a.axis.reduce((s, x, i) => s + x * b.axis[i], 0))), ang = (Math.acos(dot) * 180) / Math.PI;
  const w = b.origin_mm.map((x, i) => x - a.origin_mm[i]), c = [a.axis[1] * b.axis[2] - a.axis[2] * b.axis[1], a.axis[2] * b.axis[0] - a.axis[0] * b.axis[2], a.axis[0] * b.axis[1] - a.axis[1] * b.axis[0]];
  const cn = Math.hypot(...c), t = w.reduce((s, x, i) => s + x * a.axis[i], 0);
  return { ang, dist: cn < 1e-6 ? Math.hypot(...w.map((x, i) => x - t * a.axis[i])) : Math.abs(w.reduce((s, x, i) => s + x * c[i], 0)) / cn };
}

// ================================================================ the workflow: from a STEP to a simulated robot, each step's state
function jointCheck(L) {   // a joint's state: on a detected axis (the bore it turns in), its limits set
  const J = L.joint;
  if (!J || J.type === "fixed") return { ok: true, why: "fixed" };
  if (!S.axesIn) return { ok: true, why: "looking for its bore…" };
  const on = S.axes.some((a) => onLine(a, J.axis, J.origin_mm));
  const lim = J.type === "revolute" && Math.abs(J.lower + 180) < 1e-6 && Math.abs(J.upper - 180) < 1e-6;
  if (!on && J.type === "prismatic") return { ok: true, why: "a slide: on no bore, which it need not be" };
  if (!on) return { ok: false, why: "its axis is on no bore or shaft found in the parts" };
  if (lim) return { ok: true, soft: true, why: "on a bore; its limits are the default ±180°" };
  return { ok: true, why: "on a bore, limits set" };
}
function flowSteps() {
  const links = S.spec ? S.spec.links : [], loaded = S.loaded;
  const empty = links.filter((L) => !L.parts.length), inLink = new Set(links.flatMap((L) => L.parts));
  const loose = S.parts.filter((p) => p.kind !== "small" && !inLink.has(p.id));
  const joints = links.filter((L) => L.parent && L.joint), bad = joints.filter((L) => !jointCheck(L).ok), soft = joints.filter((L) => jointCheck(L).soft);
  const typed = links.filter((L) => L.mass_kg).length, mats = new Set(links.map((L) => L.material));
  const j = S.job, current = j && j.state === "done" && S.jobSig === specSig();
  const robotOk = links.length > 1 && !empty.length;
  return [
    { k: "open", n: 1, t: "Open STEP", st: loaded ? "done" : "todo", d: loaded ? `${S.parts.length} parts` : "reading…", go: () => openDialog("open"), hint: "Open the assembly." },
    { k: "prep", n: 2, t: "Prepare", st: S.nedits ? "done" : "opt", d: S.nedits ? `${S.nedits} edit${S.nedits > 1 ? "s" : ""}` : "optional: edit the assembly", go: () => { ribbon("assembly"); cue("Assembly → Delete Parts, Move / Rotate, Replace, Insert (on the server), or Edit in SolidCraft."); }, hint: "" },
    { k: "links", n: 3, t: "Links", st: !loaded ? "todo" : links.length < 2 ? "todo" : empty.length ? "bad" : loose.length ? "warn" : worst(findingsOf("links")) || "done",
      d: links.length < 2 ? "make the robot's links" : empty.length ? `${empty.map((L) => L.name).join(", ")} without parts` : loose.length ? `${links.length} links · ${loose.length} parts in none` : `${links.length} links`,
      go: () => { if (links.length < 2) { ribbon("robot"); cue("Robot → Links from Sub-assemblies makes a first robot (a link a sub-assembly), or select parts and New Link."); } else if (empty.length) openDialog("link", links.indexOf(empty[0])); else { nav("robot"); if (loose.length) { select(loose.map((p) => p.id)); cue(`${loose.length} structural parts in no link are selected: add them to a link (right click → Add to …), or leave them out.`); } } },
      hint: links.length < 2 ? "Robot → Links from Sub-assemblies makes a first robot." : "" },
    { k: "joints", n: 4, t: "Joints", st: !robotOk ? "todo" : !joints.length ? "todo" : !S.axesIn ? "run" : worst(findingsOf("joints").filter((f) => f.level === "fail")) || (bad.length ? "warn" : worst(findingsOf("joints")) || "done"),
      d: !joints.length ? "place the joints" : !S.axesIn ? "finding the bores…" : bad.length ? `${bad.length} of ${joints.length} not on a bore` : (() => { const f = findingsOf("joints").find((x) => x.level !== "info"); return f ? f.title : soft.length ? `${joints.length} joints placed · ${soft.length} default limits` : `${joints.length} joints placed`; })(),
      go: () => { const f = findingsOf("joints").find((x) => x.level !== "info"); if (f && !bad.length) { openReview("joints"); return; } if (bad.length) openDialog("joint", links.indexOf(bad[0])); else if (!joints.length) { ribbon("robot"); cue("Robot → Joints from Axes puts each joint on the bore its link and parent share."); } else if (soft.length) openDialog("joint", links.indexOf(soft[0])); else nav("robot"); },
      hint: bad.length ? `Joint ${bad[0].joint.name}: ${jointCheck(bad[0]).why}. Robot → Joints from Axes, or edit it.` : "" },
    { k: "frames", n: 5, t: "Frames · tip", st: !robotOk ? "todo" : worst(findingsOf("frames")) || "done",
      d: !robotOk ? "after the links" : (() => { const f = findingsOf("frames").find((x) => x.level !== "info"); if (f) return f.title; const t = S.spec.tip || {}; return `${t.link || chainEnd()}${t.point_mm ? " · tcp" : " · no tool point"}`; })(),
      go: () => { const f = findingsOf("frames").find((x) => x.level !== "info"); if (f) { openReview("frames"); return; } openDialog("link", 0); }, hint: "" },
    { k: "mass", n: 6, t: "Mass", st: !robotOk ? "todo" : worst(findingsOf("mass")) || "done", d: !robotOk ? "after the links" : findingsOf("mass").some((x) => x.level !== "info") ? findingsOf("mass").find((x) => x.level !== "info").title : (() => { const own = Object.keys(S.spec.part_mass || {}).length; const base = typed ? `${typed} typed · ${links.length - typed} from material` : `from ${[...mats].join(", ")}`; return own ? `${own} parts their own · ${base}` : base; })(),
      go: () => openDialog("mass"), hint: "" },
    { k: "ref", n: 7, t: "Reference", st: !S.spec || !S.spec.reference ? "opt" : !robotOk ? "todo" : worst(findingsOf("reference")) || "done",
      d: !S.spec || !S.spec.reference ? "optional: the vendor's URDF" : (() => { const f = findingsOf("reference").filter((x) => x.level !== "info"); return f.length ? `${f.length} disagreements` : "agrees"; })(),
      go: () => openReview("reference"), hint: "" },
    { k: "urdf", n: 8, t: "Create URDF", st: !robotOk || !joints.length ? "todo" : j && j.state === "running" ? "run" : current ? (!j.result.validation.ok ? "bad" : (j.result.review || []).some((f) => f.level === "fail") ? "bad" : (j.result.review || []).some((f) => f.level === "warn") ? "warn" : "done") : j && j.state === "done" ? "warn" : j && j.state === "failed" ? "bad" : "todo",
      d: j && j.state === "running" ? "building…" : current ? (j.result.validation.ok ? `✓ ${j.result.validation.checks.length} checks${(j.result.review || []).filter((f) => f.level !== "info").length ? ` · ${(j.result.review || []).filter((f) => f.level !== "info").length} warnings` : ""} · ${j.result.mass_kg} kg` : "✗ some checks failed") : j && j.state === "done" ? "out of date: the robot changed" : j && j.state === "failed" ? "failed" : "build and check it",
      go: () => openDialog("urdf"), hint: "Export → Create URDF builds the robot and checks it." },
    { k: "sim", n: 9, t: "Simulate", st: current && j.result.validation.ok ? "done" : "todo", d: current && j.result.validation.ok ? "robot-studio · or the Joint Panel" : joints.length ? "try the joints: Joint Panel" : "after the joints",
      go: () => { if (current) { openDialog("urdf"); cue(`In robot-studio: python -m worldstudio ${j.result.project.replace(/\/project\.yaml$/, "")} — or Motion → Joint Panel here.`); } else if (joints.length) openDialog("joints"); else openDialog("urdf"); }, hint: "" },
  ];
}
const specSig = () => JSON.stringify(S.spec ? [S.spec.links.map((L) => [L.name, L.parent, [...L.parts].sort((a, b) => a - b), L.material, L.mass_kg || null, L.joint, L.frame || null, L.color || null, L.inertial || null, L.correction || null]),
  S.spec.tip || null, S.spec.part_mass || {}, S.spec.colors || {}, S.spec.origin_mm || null, ...(S.spec.collide && Object.keys(S.spec.collide).length ? [S.spec.collide] : [])] : null);   // (what the URDF is made of: links, joints, frames, tip, masses, colours)
function renderFlow() {
  const el = $("flow"); if (!el) return;
  const steps = flowSteps(), next = steps.find((x) => x.st !== "done" && x.st !== "opt");
  put(el, steps.flatMap((x, i) => [i ? h("span", { class: "flow-arrow" }, "›") : null,
    h("button", { class: `flow-step ${x.st}${next && next.k === x.k ? " next" : ""}`, title: x.d, onclick: x.go },
      h("span", { class: "flow-n" }, x.st === "done" ? "✓" : x.st === "warn" || x.st === "bad" ? "!" : x.n),
      h("span", { class: "flow-t" }, h("b", {}, x.t), h("span", { class: "flow-d" }, x.d)))]));
  S.next = next;
  const on = el.querySelector(".flow-step.next"); if (on && el.scrollWidth > el.clientWidth) el.scrollLeft = on.offsetLeft - el.clientWidth / 2;   // (never out of sight)
}
function ribbon(t) { const b = document.querySelector(`#rbtabs [data-rb="${t}"]`); if (b) b.click(); }

// ================================================================ the robot (the definition)
let saveT = null, saveQ = Promise.resolve();
function saveSpec(now) {   // (one after the other: each over the robot the one before left)
  clearTimeout(saveT); saveT = null;
  const go = () => { saveT = null; const r = saveQ.then(sendSpec); saveQ = r.catch(() => {}); return r; };
  if (now) return go();
  saveT = setTimeout(() => go().catch(() => {}), 350);
  return Promise.resolve();
}
async function sendSpec() {
  const sent = JSON.stringify(S.spec);
  let r;
  try { r = await api("/api/spec", { spec: S.spec, open_link: S.openLink, rev: S.rev }); } catch (e) {
    if (/^changed elsewhere/.test(e.message || "")) { clearTimeout(saveT); saveT = null; await robotAnew(String(e.message)); }
    throw e;
  }
  if (JSON.stringify(S.spec) === sent) S.spec = r.spec; else if (!saveT) saveSpec();   // (changed while it was being saved: that stays, and is saved next)
  renderTree(); renderRobotNav(); status(); reviewSoon();
}
async function robotAnew(why) {   // the robot as the server has it now (another tab, an edit)
  await load();
  if (S.dlg && S.dlg.snap) S.dlg.snap = JSON.stringify(S.spec);
  cue(why);
}
let anewT = null;
function robotChanged(d) {   // (told at every change, this page's own too: those are known once their answers are in)
  clearTimeout(anewT);
  anewT = setTimeout(async () => {
    if (!S.loaded || d.rev === S.rev) return;
    if (S.flight || saveT) { robotChanged(d); return; }
    const st = await vw.api("/api/state");
    if (S.loaded && st.loaded && !S.flight && !saveT && st.rev !== S.rev) await robotAnew("The robot was changed in another tab: this is how it is now.");
  }, 400);
}
const skipSmall = (ids) => (S.skipSmall ? ids.filter((i) => (S.byId.get(i) || {}).kind !== "small") : ids);
function takeInto(k, ids) {
  ids = skipSmall(ids);
  for (const L of S.spec.links) L.parts = L.parts.filter((i) => !ids.includes(i));
  S.spec.links[k].parts = [...new Set([...S.spec.links[k].parts, ...ids])];
  saveSpec(); renderRobotNav(); renderTree(); if (S.dlg) renderDialog();
}
function dropParts(ids) { for (const L of S.spec.links) L.parts = L.parts.filter((i) => !ids.includes(i)); saveSpec(); renderRobotNav(); renderTree(); if (S.dlg) renderDialog(); }
function newLink(ids) {
  const k = S.spec.links.length; let n = `link${k}`; while (S.spec.links.some((L) => L.name === n)) n += "_";
  S.spec.links.push({ name: n, parts: [], material: "aluminium 6061-T6", mass_kg: null, parent: k ? S.spec.links[k - 1].name : null,
    joint: k ? { name: `j${k}`, type: "revolute", axis: [0, 0, 1], origin_mm: [0, 0, 0], lower: -180, upper: 180, effort: 10, velocity: 3 } : null });
  const snap = S.dlg ? null : JSON.stringify({ ...S.spec, links: S.spec.links.slice(0, -1) });
  if (ids && ids.length) takeInto(k, ids);
  S.openLink = k; nav("robot"); openDialog("link", k);
  if (snap && S.dlg) S.dlg.snap = snap;   // (Cancel takes the new link away again)
}
function removeLink(k) {
  const L = S.spec.links[k];
  if (!confirm(`Delete the link ${L.name}? Its parts go back to no link; links on it move to its parent.`)) return;
  S.spec.links.splice(k, 1);
  for (const x of S.spec.links) if (x.parent === L.name) x.parent = L.parent;
  S.openLink = Math.max(0, k - 1);
  if (S.dlg) { S.dlg.snap = null; closeDialog(true); }
  saveSpec(true);
}
async function linksFromSubs() {
  if (S.spec.links.some((L) => L.parts.length) && !confirm("Replace the robot's links with one a sub-assembly (a file with none: one a part)?")) return;
  const r = await api("/api/links_from_subs", { skip_small: true }); S.spec = r.spec; S.openLink = 1; nav("robot"); renderTree(); status();
  const flat = S.spec.links.every((L) => L.parts.length === 1);
  cue(`A link a ${flat ? "part (the file has no sub-assemblies)" : "sub-assembly"}, each on the one before: check the chain in the Robot navigator, then Robot → Joints from Axes.`);
}
async function jointsFromAxes() {
  const r = await api("/api/auto_joints", { min_d_mm: +$("mind").value || 4 }); S.spec = r.spec; nav("robot"); arrowsSync();
  cue(r.said.join(" · "));
}

// ================================================================ dialogs (PropertyManager): OK applies and closes, Apply keeps it open, Cancel undoes
const DLG = {
  link: { title: (k) => `Link · ${S.spec.links[k] ? S.spec.links[k].name : ""}`, cue: "Select the link's parts in the Assembly navigator or the 3D view, then Add selected. ✓ when done.", spec: true },
  joint: { title: (k) => `Joint · ${S.spec.links[k] && S.spec.links[k].joint ? S.spec.links[k].joint.name : ""}`, cue: "Choose a detected axis (★: through both links), click an axis under a part in the Assembly navigator, or Pick faces of a bore or flange in the 3D view.", spec: true },
  explode: { title: () => "Exploded View", cue: "Drag Distance (or Animate): the groups come apart, the axes and joint arrows with them; Spread pulls each group's parts apart." },
  measure: { title: () => "Measure", cue: "Select a part: its axes open under it in the Assembly navigator. Click two axes: their angle and distance." },
  mass: { title: () => "Mass Properties", cue: "Printed parts: a filament and a fill. Bought parts: their datasheet mass. The rest: a material.", spec: true },
  review: { title: () => "Check Robot", cue: "What is wrong or doubtful in the robot, step by step: each with its reason and a button to fix it.", spec: true },
  urdf: { title: () => "Create URDF", cue: "Choose the engine and Create: the URDF is checked and the robot folder written." },
  edit: { title: () => "Edit in SolidCraft", cue: "Edit the assembly in SolidCraft, then bring the STEP back: the robot's links keep their parts." },
  config: { title: () => "Builder Config", cue: "A robot saved before for this STEP: Load it, then Create URDF makes the same robot again." },
  open: { title: () => "Open STEP", cue: "A STEP on this computer, or one from yours: the robot's links are carried over." },
  adelete: { title: () => "Delete Parts", cue: "Select the parts to take out of the assembly, then Delete. Undo Edit brings them back." },
  amove: { title: () => "Move / Rotate", cue: "Select parts (a whole sub-assembly moves as one), give a translation and a rotation, then Move." },
  areplace: { title: () => "Replace Part", cue: "Select one part, choose the STEP of its new shape, then Replace: it keeps the part's place." },
  ainsert: { title: () => "Insert Part", cue: "Choose a STEP and where it goes, then Insert." },
  studio: { title: () => "Export to Studio", cue: "A name for the project in robot-studio's examples, then Create: the URDF is built, checked and written there with its config." },
  asset: { title: () => "Export Asset", cue: "The STEP as equipment for a simulation's world: a name, which way is up, what collides, where it goes, then Create. Links and joints only for a machine that moves." },
  collide: { title: () => "Collision Parts", cue: "Select parts, then say what they collide as: orange collides, grey is only seen, red is a sensor's beam." },
  joints: { title: () => "Joint Panel", cue: "Drag a joint's slider (or type its value): the joint moves at its speed, its parts with it; the bar is the gravity load against its effort." },
};
function openDialog(kind, k) {
  if (S.dlg && (S.dlg.kind !== kind || S.dlg.k !== k)) closeDialog(true);
  if (kind === "link" || kind === "joint") {
    if (k == null || k < 0 || !S.spec.links[k]) { nav("robot"); cue("Choose a link in the Robot navigator first (or Robot → New Link)."); return; }
    if (kind === "joint" && !S.spec.links[k].parent) { nav("robot"); cue(`${S.spec.links[k].name} is the base: it has no joint. Choose another link.`); return; }
    S.openLink = k; arrowsSync();
  }
  S.dlg = { kind, k, snap: DLG[kind].spec ? JSON.stringify(S.spec) : null };
  S.view = "dialog";
  if (kind === "explode") $("exbar").hidden = true;
  if (kind === "mass") massCalc();
  if (kind === "collide" || kind === "asset") { S.colMap = undefined; collideAsk(); }
  if (kind === "collide") collideTint(true);
  if (kind === "joint" && !DK.on) axPickOn(true);   // (axes are drawn in the fast viewer: beside SolidCraft only when asked for)
  if (kind === "joints") {   // (the joints move the parts as built: an exploded view collapsed first, or a moved link would jump back)
    if (S.exploded || S.exA > 0 || S.exP > 0) { explodeTo(0, 0, false); cue("The exploded view collapsed: the joints move the robot as built."); }
    sim("on");
  }
  renderDialog(); renderRobotNav(); axLines();
  cue(DLG[kind].cue);
}
async function closeDialog(ok) {
  const d = S.dlg; if (!d) return;
  if (d.kind === "collide") collideTint(false);
  S.dlg = null; S.view = S.nav; $("dialog").hidden = true; $("exbar").hidden = !S.exploded; layout();
  if (S.axPick) axPickOn(false);
  simLive();
  if (S.mode && S.mode.startsWith("jax")) { const r = await api("/api/pick", { link: null }); viewSync(r); }
  if (!ok && d.snap) { S.spec = JSON.parse(d.snap); await saveSpec(true); arrowsSync(); }
  else if (d.snap) await saveSpec(true);
  renderRobotNav(); renderTree();
  cue(ok ? "Done." : "Cancelled.");
}
function applyDialog() { if (S.dlg && S.dlg.snap) { saveSpec(true); S.dlg.snap = JSON.stringify(S.spec); cue("Applied: the dialog stays open."); } }
function renderDialog() {
  const d = S.dlg, el = $("dialog"); if (!d) return;
  layout();
  const keep = el.querySelector(".dl-body") ? el.querySelector(".dl-body").scrollTop : 0;
  const head = h("div", { class: "dl-head" }, h("span", { class: "dl-title" }, DLG[d.kind].title(d.k)),
    h("button", { class: "dl-ok", title: "OK (Enter)", onclick: () => closeDialog(true) }, "✓"),
    DLG[d.kind].spec ? h("button", { class: "dl-apply", title: "Apply: keep the dialog open", onclick: applyDialog }, "Apply") : null,
    h("button", { class: "dl-cancel", title: DLG[d.kind].spec ? "Cancel: undo what this dialog changed (Esc)" : "Close (Esc)", onclick: () => closeDialog(false) }, "✕"));
  const body = { link: linkBody, joint: jointBody, explode: explodeBody, measure: measureBody, mass: massBody, urdf: urdfBody, edit: editBody, open: openBody, config: configBody,
    adelete: adeleteBody, amove: amoveBody, areplace: areplaceBody, ainsert: ainsertBody, joints: jointsBody, studio: studioBody, asset: assetBody, collide: collideBody, review: reviewBody }[d.kind](d.k);
  put(el, head, h("div", { class: "dl-body" }, body));
  el.querySelector(".dl-body").scrollTop = keep;
}
const grp = (title, ...c) => h("div", { class: "dl-grp" }, h("div", { class: "dl-gh" }, title), ...c);
const row = (...c) => h("div", { class: "vw-row" }, ...c);

function linkBody(k) {
  const L = S.spec.links[k], names = S.spec.links.map((x) => x.name), sel = new Set(S.sel), mine = S.sel.filter((i) => L.parts.includes(i));
  const subs = [...new Set(S.parts.map(subOf))], by = new Map();
  for (const i of L.parts) { const p = S.byId.get(i); if (!p) continue; const g = segs(p).slice(S.depth).join(" / ") || "(top)"; if (!by.has(g)) by.set(g, []); by.get(g).push(p); }
  const set = (fn) => { fn(); saveSpec(); renderRobotNav(); renderDialog(); };
  return [
    ...dtabs("link", [
      ["parts", `Parts (${L.parts.length})`, () => [
    grp("Link", row(h("label", { class: "k" }, "Name"), h("input", { type: "text", value: L.name, onchange: (e) => renameLink(k, e.target.value) })),
      k ? row(h("label", { class: "k" }, "On (parent)"), h("select", { onchange: (e) => set(() => { L.parent = e.target.value || null; if (L.parent && !L.joint) L.joint = { name: `j${k}`, type: "revolute", axis: [0, 0, 1], origin_mm: [0, 0, 0], lower: -180, upper: 180, effort: 10, velocity: 3 }; }) },
        h("option", { value: "" }, "— (a base)"), ...names.filter((n) => n !== L.name).map((n) => h("option", { value: n, selected: n === L.parent }, n)))) : null),
    grp(`Parts (${L.parts.length})`,
      h("div", { class: "dl-selbox" + (S.sel.length ? " live" : "") }, S.sel.length ? `${S.sel.length} selected (${mine.length} already in this link)` : "Select parts in the Assembly navigator or the 3D view"),
      row(h("button", { class: "vw-btn small primary", disabled: !S.sel.length, onclick: () => takeInto(k, S.sel) }, "Add selected"),
        h("button", { class: "vw-btn small", disabled: !mine.length, onclick: () => dropParts(mine) }, "Remove selected"),
        h("button", { class: "vw-btn small", disabled: !L.parts.length, onclick: () => select(L.parts) }, "Select its parts")),
      row(h("select", { onchange: (e) => { const g = e.target.value; if (g) takeInto(k, S.parts.filter((p) => subOf(p) === g).map((p) => p.id)); } },
          h("option", { value: "" }, "+ a whole sub-assembly…"), ...subs.map((g) => h("option", { value: g }, g))),
        h("label", { class: "vw-switch" }, h("input", { type: "checkbox", checked: S.skipSmall, onchange: (e) => { S.skipSmall = e.target.checked; } }), " leave out screws and nuts")),
      L.parts.length ? h("div", { class: "mc-plist" }, ...[...by].flatMap(([g, ps]) => [
        h("div", { class: "g" }, h("span", { onclick: () => select(ps.map((p) => p.id)) }, `${g} (${ps.length})`), h("button", { class: "mc-x", title: "take them out", onclick: () => dropParts(ps.map((p) => p.id)) }, "×")),
        ...ps.sort((a, b) => b.vol_cm3 - a.vol_cm3).map((p) => h("div", { class: "p" + (sel.has(p.id) ? " sel" : ""), onclick: (e) => select([p.id], e.ctrlKey || e.metaKey ? "toggle" : "set") },
          h("span", {}, label(p)), h("span", {}, `${fmt(p.vol_cm3)} cm³`), h("button", { class: "mc-x", title: "take it out", onclick: (e) => { e.stopPropagation(); dropParts([p.id]); } }, "×")))])) : null),
      ]],
      ["frame", "Frame", () => [frameGroup(L, set)]],
      ["tip", "End effector", () => [tipGroup(L, set)]],
      ["mass", L.inertial ? "Mass (given) · colour" : L.mass_kg ? "Mass (typed) · colour" : "Mass · colour", () => [
    grp("Mass", h("div", { class: "vw-hint" }, "The material of its parts that have none of their own (Evaluate → Mass: printed parts a fill, bought parts their datasheet mass)."), row(h("label", { class: "k" }, "Material"), h("select", { onchange: (e) => set(() => { L.material = e.target.value; }) }, ...Object.keys(S.mats).map((m) => h("option", { value: m, selected: m === L.material }, m)))),
      row(h("label", { class: "k" }, "typed mass kg"), h("input", { type: "number", step: "any", min: "0", value: L.mass_kg || "", placeholder: "none: from its parts", style: "width: 8em", onchange: (e) => set(() => { L.mass_kg = +e.target.value || null; }) }),
        L.mass_kg ? h("button", { class: "vw-btn small", onclick: () => set(() => { L.mass_kg = null; }) }, "✕ from its parts") : null),
      L.mass_kg ? h("div", { class: "mc-warn" }, `Typed: ${L.mass_kg} kg replaces what its parts weigh; they only share it out.`) : null,
      L.inertial ? row(h("span", { class: "mc-warn" }, `Given: ${fmt(L.inertial.mass, 4)} kg, its centre and inertia (${L.inertial.from || "typed"}): its parts do not weigh.`),
        h("button", { class: "vw-btn small", onclick: () => set(() => { L.inertial = null; }) }, "✕ weigh its parts")) : null,
      !L.inertial && L.correction ? row(h("span", { class: "vw-hint" }, `Correction ${L.correction.mass > 0 ? "+" : ""}${fmt(L.correction.mass, 4)} kg on what its parts weigh (to ${L.correction.from || "a given inertial"}).`),
        h("button", { class: "vw-btn small", onclick: () => set(() => { L.correction = null; }) }, "✕ clear")) : null),
    grp("Colour", row(h("label", { class: "k" }, "link colour"), h("input", { type: "color", value: L.color || DEFAULT_HEX, onchange: (e) => set(() => { L.color = e.target.value; }) }),
        L.color ? h("button", { class: "vw-btn small", onclick: () => set(() => { L.color = null; }) }, "none") : null,
        h("button", { class: "vw-btn small", title: "bind this colour to every part of the link (over the STEP's)", onclick: () => bindColour(L.parts, L.color || DEFAULT_HEX) }, "to all its parts")),
      h("div", { class: "vw-hint" }, "The colour of its parts that have none of their own (bound, or from the STEP); a part's colour: its swatch in the Assembly navigator, or right click → Colour.")),
      ]],
    ]),
    L.parent && L.joint ? row(h("button", { class: "vw-btn small", onclick: () => openDialog("joint", k) }, `Its joint ${L.joint.name} →`)) : null,
  ];
}
// a link's frame: its x, y, z in the CAD's axes (y = z × x), drawn in the 3D view (x red, y green, z blue)
const FDIRS = ["+x", "-x", "+y", "-y", "+z", "-z"];
const vunit = (v) => { const n = Math.hypot(...v); return n > 1e-9 ? v.map((x) => x / n) : null; };
const vcross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const vdot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
function fdir(v, J) {
  if (Array.isArray(v)) return vunit(v);
  if (v === "joint" || v === "-joint") return J && J.axis ? vunit(J.axis.map((x) => (v[0] === "-" ? -x : x))) : null;
  return PRINCIPAL[v] ? [...PRINCIPAL[v]] : null;
}
function frameAxes(f, J) {   // -> [x, y, z] or null (as frames.frame_matrix)
  if (!f) return [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  const z = fdir(f.z || "+z", J); if (!z) return null;
  let x = f.x != null ? fdir(f.x, J) : null;
  if (!x || Math.abs(vdot(x, z)) > 0.999) { if (f.x != null && x) return null; x = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].sort((a, b) => Math.abs(vdot(a, z)) - Math.abs(vdot(b, z)))[0]; }
  const d = vdot(x, z); x = vunit(x.map((v, i) => v - d * z[i]));
  return [x, vcross(z, x), z];
}
const dirName = (v) => { const e = Object.entries(PRINCIPAL).find(([, p]) => vdot(p, v) > 0.9999); return e ? e[0].replace("-", "−") : `(${v.map((x) => fmt(x, 2)).join(", ")})`; };
const baseFrame = () => (S.spec.links[0] && S.spec.links[0].frame) || null;
const linkAxes = (L) => frameAxes(L.frame || (L.parent ? baseFrame() : null), L.joint);   // (no frame: the base's)
function frameEditor(f, J, put, base, dflt) {   // z and x choosers for a frame object (or null: dflt, the base's), put(newFrame)
  const cur = f || dflt || {}, ax = frameAxes(f || dflt || null, J);
  const opts = (key) => [...FDIRS, ...(J && J.type !== "fixed" && J.axis ? ["joint", "-joint"] : [])].map((v) => h("option", { value: v, selected: (cur[key] || (key === "z" ? "+z" : f ? "" : "+x")) === v }, v === "joint" ? "along the joint axis" : v === "-joint" ? "against the joint axis" : `CAD ${v.replace("-", "−")}`));
  const change = (key, v) => { const n = { z: cur.z || "+z", x: cur.x || "+x", [key]: v }; if (Math.abs(vdot(fdir(n.z, J) || [0, 0, 1], fdir(n.x, J) || [1, 0, 0])) > 0.999) { const z = fdir(n.z, J); n.x = key === "x" ? n.x : ["+x", "+y", "+z"].sort((a, b) => Math.abs(vdot(PRINCIPAL[a], z)) - Math.abs(vdot(PRINCIPAL[b], z)))[0]; if (key === "x") { cue("x and z must not be along each other"); return; } } put(n); };
  return [
    row(h("span", { class: "vw-seg" },
      h("button", { class: !f ? "on" : "", title: base ? "the STEP's own x, y, z" : "parallel to the robot's (the base's) frame as built", onclick: () => put(null) }, base ? "CAD axes" : "as the robot's frame"),
      J && J.type !== "fixed" && J.axis ? h("button", { class: f && f.z === "joint" ? "on" : "", title: "z along the joint axis, x the CAD axis most square to it", onclick: () => { const x = cur.x && cur.x !== "joint" && cur.x !== "-joint" && Math.abs(vdot(fdir(cur.x, J) || [0, 0, 0], fdir("joint", J))) < 0.999 ? cur.x : null; put({ z: "joint", x }); } }, "z along the joint") : null,
      base ? h("button", { class: f && f.x === "-x" && (f.z || "+z") === "+z" ? "on" : "", title: "the robot faces the CAD's −x: turned to face +x in the URDF", onclick: () => put({ z: "+z", x: "-x" }) }, "face CAD −x") : null)),
    row(h("label", { class: "k" }, "z"), h("select", { onchange: (e) => change("z", e.target.value) }, ...opts("z"))),
    row(h("label", { class: "k" }, "x"), h("select", { onchange: (e) => change("x", e.target.value) }, f && !cur.x ? h("option", { value: "", selected: true }, "(most square to z)") : null, ...opts("x"))),
    h("div", { class: ax ? "vw-hint" : "mc-bad" }, ax ? `x ${dirName(ax[0])} · y ${dirName(ax[1])} · z ${dirName(ax[2])} (in the CAD's axes)` : "x and z are along each other"),
  ];
}
function frameGroup(L, set) {
  const base = !L.parent;
  return grp("Frame (x, y, z)", ...frameEditor(L.frame, L.joint, (f) => set(() => { L.frame = f; }), base, base ? null : baseFrame()),
    h("div", { class: "vw-hint" }, base
      ? "The robot's own frame: the URDF's root. Its x is the robot's front (ROS: x forward, z up). Its origin: the spec's origin."
      : `Its origin stays at the joint's point; only its directions change. The joint axis keeps its direction in space (written in this frame). Drawn in the 3D view: x red, y green, z blue.`));
}
// the end effector (robotnode's tip): a link, a point on it (the tool centre), the tool's own frame
function tipGroup(L, set) {
  const sp = S.spec, t = sp.tip || (sp.tip = { link: null, point_mm: null, frame: null });
  const end = chainEnd(), mine = (t.link || end) === L.name;
  const setT = (fn) => set(() => { fn(t); });
  if (!mine) return grp("End effector", h("div", { class: "vw-hint" }, `The end effector is on ${t.link || end}${t.link ? "" : " (the end of the chain)"}.`),
    row(h("button", { class: "vw-btn small", onclick: () => setT((x) => { x.link = L.name; x.point_mm = null; x.frame = null; }) }, "Make this link the end effector")));
  const vec = (i) => h("input", { type: "number", step: 0.1, value: t.point_mm ? +t.point_mm[i].toFixed(2) : "", placeholder: "xyz"[i], style: "width: 5.6em", onchange: (e) => setT((x) => { const at = (L.joint && L.parent ? L.joint.origin_mm : sp.origin_mm) || [0, 0, 0]; x.point_mm = x.point_mm || [...at]; x.point_mm[i] = +e.target.value; }) });
  return grp("End effector (tip)", h("div", { class: "vw-hint" }, `This link carries the tool frame${t.link ? "" : " (the end of the chain, by default)"}: the studio moves it in teleop and tasks.`),
    row(h("label", { class: "k" }, "tool point mm"), vec(0), vec(1), vec(2)),
    row(h("button", { class: "vw-btn small", disabled: !S.sel.length, title: "the middle of the selected parts' boxes (the fingertips, a flange)", onclick: () => setT((x) => { x.point_mm = selMiddle(); }) }, "Middle of the selection"),
      t.point_mm ? h("button", { class: "vw-btn small", onclick: () => setT((x) => { x.point_mm = null; }) }, "At the link's origin") : null),
    h("div", { class: "vw-hint" }, "Tool frame"),
    ...frameEditor(t.frame, null, (f) => setT((x) => { x.frame = f; }), false, L.frame || baseFrame()),
    h("div", { class: "vw-hint" }, t.point_mm || t.frame ? "A fixed link tcp is added on this link at the point, in the tool frame: robotnode's tip." : "No point and no frame of its own: the tip is the link itself."),
    t.link ? row(h("button", { class: "vw-btn small", onclick: () => setT((x) => { x.link = null; x.point_mm = null; x.frame = null; }) }, "Back to the end of the chain")) : null);
}
function chainEnd() {
  const par = new Map(S.spec.links.map((L) => [L.name, L.parent]));
  const depth = (n) => { let d = 0; while (par.get(n) && d < 1000) { n = par.get(n); d++; } return d; };
  return S.spec.links.reduce((b, L) => (depth(L.name) > depth(b) ? L.name : b), S.spec.links[0].name);
}
function renameLink(k, name) {
  const old = S.spec.links[k].name; name = (name || "").replace(/[^\w-]/g, "_") || old;
  for (const L of S.spec.links) if (L.parent === old) L.parent = name;
  if (S.spec.tip && S.spec.tip.link === old) S.spec.tip.link = name;
  S.spec.links[k].name = name; saveSpec(); renderRobotNav(); renderDialog();
}
function jointBody(k) {
  const L = S.spec.links[k], J = L.joint, pick = S.mode === `jax${k}`;
  const set = (fn) => { fn(); saveSpec(); arrowsSync(); renderRobotNav(); renderDialog(); };
  const num = (key) => h("input", { type: "number", step: "any", value: J[key], style: "width: 6em", onchange: (e) => set(() => { J[key] = +e.target.value; }) });
  const vec = (key, step) => [0, 1, 2].map((i) => h("input", { type: "number", step, value: +(+J[key][i]).toFixed(4), style: "width: 5.6em", title: "xyz"[i], onchange: (e) => set(() => { J[key][i] = +e.target.value; }) }));
  const pre = Object.entries(PRINCIPAL).find(([, v]) => v.every((x, i) => Math.abs(x - J.axis[i]) < 1e-6));
  const par = S.spec.links.find((x) => x.name === L.parent), mineP = new Set(L.parts), parP = new Set(par ? par.parts : []);
  const ranked = S.axes.map((a) => ({ a, m: a.parts.filter((i) => mineP.has(i)).length, p: a.parts.filter((i) => parP.has(i)).length }))
    .sort((x, y) => (y.m > 0 && y.p > 0) - (x.m > 0 && x.p > 0) || y.m + y.p - (x.m + x.p) || y.a.area_mm2 - x.a.area_mm2).slice(0, 40);
  const cur = S.axes.find((a) => onLine(a, J.axis, J.origin_mm));
  return [
    grp("Joint", row(h("label", { class: "k" }, "Name"), h("input", { type: "text", value: J.name, onchange: (e) => set(() => { J.name = e.target.value; }) })),
      row(h("label", { class: "k" }, "Type"), h("select", { onchange: (e) => set(() => { J.type = e.target.value; }) }, ...["revolute", "continuous", "prismatic", "fixed"].map((t) => h("option", { selected: t === J.type }, t)))),
      h("div", { class: "vw-hint" }, `moves ${L.name} on ${L.parent}`)),
    J.type !== "fixed" ? grp("Axis",
      h("div", { class: "dl-selbox" + (cur ? " live" : "") }, cur ? `${axDia(cur)} mm along ${axDir(cur)} · ${cur.parts.length} parts` : `(${J.axis.map((x) => fmt(x, 3)).join(", ")}) at (${J.origin_mm.map((x) => fmt(x)).join(", ")}): not on a detected axis`),
      row(h("select", { style: "flex: 1; min-width: 0", onchange: (e) => { const a = S.axes[+e.target.value]; if (a) useAxis(a, k); } },
        h("option", { value: "" }, "a detected axis (★: through both links)…"), ...ranked.map(({ a, m, p }) => h("option", { value: a.i }, `${m && p ? "★ " : ""}${axDia(a)} · ${axDir(a)} · (${a.origin_mm.map(Math.round).join(", ")})`)))),
      row(h("span", { class: "vw-seg" }, ...Object.entries(PRINCIPAL).map(([n, v]) => h("button", { class: pre && pre[0] === n ? "on" : "", onclick: () => set(() => { J.axis = [...v]; }) }, n.replace("-", "−")))),
        h("button", { class: "vw-btn small", title: "the other way round", onclick: () => set(() => { J.axis = J.axis.map((x) => (+x ? -x : 0)); }) }, "⇄ Flip")),
      row(h("label", { class: "k" }, "direction"), ...vec("axis", 0.001)),
      row(h("label", { class: "k" }, "point mm"), ...vec("origin_mm", 0.1)),
      row(h("button", { class: "vw-btn small" + (S.axPick ? " primary" : ""), title: "click an axis line in the 3D view, or a part near its bore", onclick: () => axPickOn(!S.axPick) }, S.axPick ? "● Picking an axis in the 3D view" : "Pick an axis in the 3D view"),
        h("button", { class: "vw-btn small" + (pick ? " primary" : ""), title: "click the faces of a bore, a shaft or a flange", onclick: () => pickFaces(pick ? null : k) }, pick ? "● Picking faces (click again to stop)" : "Pick faces")),
      row(
        h("button", { class: "vw-btn small", disabled: !S.sel.length, title: "the point: the middle of the selected parts' boxes", onclick: () => set(() => { J.origin_mm = selMiddle(); }) }, "Middle of the selection")),
      S.pickSay && pick ? h("div", { class: "dl-picking" }, S.pickSay) : null) : null,
    J.type === "revolute" || J.type === "prismatic" ? grp("Limits", row(h("label", { class: "k" }, J.type === "revolute" ? "lower, upper °" : "lower, upper mm"), num("lower"), num("upper"))) : null,
    J.type !== "fixed" ? grp("Drive", motorRow(J), row(h("label", { class: "k" }, J.type === "prismatic" ? "effort N" : "effort N·m"), num("effort")), row(h("label", { class: "k" }, J.type === "prismatic" ? "speed m/s" : "speed rad/s"), num("velocity"))) : null,
    row(h("button", { class: "vw-btn small", onclick: () => openDialog("link", k) }, `← The link ${L.name}`)),
  ];
}
function selMiddle() {
  const P = S.sel.map((i) => S.byId.get(i)).filter(Boolean);
  const lo = [0, 1, 2].map((i) => Math.min(...P.map((p) => p.bbox_mm[i]))), hi = [0, 1, 2].map((i) => Math.max(...P.map((p) => p.bbox_mm[i + 3])));
  return lo.map((x, i) => +((x + hi[i]) / 2).toFixed(2));
}
async function pickFaces(k) {
  if (k !== null) dkLeave("Faces are picked");
  if (k !== null && S.axPick) await axPickOn(false);
  S.pickSay = k === null ? "" : "click the faces of a bore, a shaft or a flange";
  const r = await api("/api/pick", { link: k }); viewSync(r); renderDialog();
  cue(k === null ? DLG.joint.cue : "Click a cylindrical or a flat face in the 3D view (a click again takes it out). Esc stops.");
}
// the exploded view: sent as the slider moves (the newest value once the last one is drawn), animated, the camera fitted after
function explodeTo(amount, parts, fit) {
  S.exA = Math.max(0, Math.min(3, +amount || 0)); if (parts != null) S.exP = Math.max(0, Math.min(3, +parts || 0));
  S.exWant = { by: S.exBy || "subs", amount: S.exA, parts: +S.exP || 0, fit: !!fit };
  exUI();
  if (!S.exBusy) exSend();
}
async function exSend() {
  S.exBusy = true;
  while (S.exWant) { const w = S.exWant; S.exWant = null; try { viewSync(await vw.api("/api/explode", w)); } catch (e) { cue(String(e.message || e)); } }
  S.exBusy = false;
}
function exAnimate(to, from) {
  cancelAnimationFrame(S.exAnim);
  const a = from != null ? from : +S.exA || 0, t0 = performance.now(), T = 900;
  const step = (t) => {
    const u = Math.min(1, (t - t0) / T), e = u < 0.5 ? 2 * u * u : 1 - Math.pow(-2 * u + 2, 2) / 2;
    explodeTo(a + (to - a) * e, null, u === 1 && S.exFit !== false);
    if (u < 1) S.exAnim = requestAnimationFrame(step);
  };
  S.exAnim = requestAnimationFrame(step);
}
function exUI() {   // (the sliders' numbers kept in step without drawing the dialog again: a slider being dragged stays)
  for (const [id, v] of [["exA", S.exA], ["exP", S.exP], ["exquick", S.exA]]) { const el = $(id); if (el && document.activeElement !== el) el.value = +v || 0; }
  for (const [id, v] of [["exAn", S.exA], ["exPn", S.exP]]) { const el = $(id); if (el && document.activeElement !== el) el.value = Math.round((+v || 0) * 100); }
}
function explodeBody() {
  const by = S.exBy || "subs";
  const slider = (id, key, max) => [h("input", { type: "range", id, min: "0", max, step: "0.01", value: S[key] || 0, style: "flex: 1",
      oninput: (e) => { cancelAnimationFrame(S.exAnim); key === "exA" ? explodeTo(e.target.value) : explodeTo(S.exA, e.target.value); },
      onchange: () => S.exFit !== false && explodeTo(S.exA, S.exP, true) }),
    h("input", { type: "number", id: id + "n", min: "0", max: String(max * 100), step: "5", value: Math.round((S[key] || 0) * 100), style: "width: 4.4em",
      onchange: (e) => (key === "exA" ? explodeTo(e.target.value / 100, null, true) : explodeTo(S.exA, e.target.value / 100, true)) }), h("span", { class: "vw-hint" }, "%")];
  const links = S.spec && S.spec.links.length > 1;
  return [
    grp("Explode", row(h("span", { class: "vw-seg" }, ...[["subs", "Sub-assemblies", "each sub-assembly out from the assembly's middle"], ["links", "Robot links", "each link out of its parent along its joint's axis, the chain one after another"]].map(([v, t, tip]) =>
        h("button", { class: by === v ? "on" : "", title: tip, disabled: v === "links" && !links, onclick: () => { S.exBy = v; explodeTo(S.exA, S.exP, true); renderDialog(); } }, t)))),
      h("div", { class: "vw-hint" }, by === "links" ? "Each link slides out of its parent along its joint: the joint arrows and the bores' axes go with it." : "Each sub-assembly moves out from the middle: its axes go with it.")),
    grp("Distance", row(h("label", { class: "k" }, "apart"), ...slider("exA", "exA", 3)),
      row(...[[0, "As built"], [0.5, "50 %"], [1, "100 %"], [2, "200 %"]].map(([v, t]) => h("button", { class: "vw-btn small", onclick: () => exAnimate(v) }, t))),
      row(h("label", { class: "k" }, "spread parts"), ...slider("exP", "exP", 2)),
      h("div", { class: "vw-hint" }, "Spread pulls each group's own parts out from its middle (screws off their holes).")),
    grp("Show", row(h("button", { class: "vw-btn small primary", title: "from as built to this distance", onclick: () => exAnimate(Math.max(+S.exA || 0, 0.6), 0) }, "▶ Animate"),
        h("button", { class: "vw-btn small", onclick: () => exAnimate(0) }, "Collapse"), h("button", { class: "vw-btn small", onclick: () => cam("fit") }, "⤢ Fit")),
      row(h("label", { class: "vw-switch" }, h("input", { type: "checkbox", checked: S.exFit !== false, onchange: (e) => { S.exFit = e.target.checked; } }), " fit the view after a change")),
      row(h("label", { class: "vw-switch" }, h("input", { type: "checkbox", checked: arrowsMode() === "all", disabled: !links, onchange: (e) => { S.arrows = e.target.checked ? "all" : "open"; arrowsSync(); } }), " every joint's arrow"),
        h("label", { class: "vw-switch" }, h("input", { type: "checkbox", checked: S.axAll, onchange: (e) => { S.axAll = e.target.checked; document.querySelector('[data-cmd="tempaxes"]').classList.toggle("on", S.axAll); axLines(); } }), " every axis"))),
    h("div", { class: "vw-hint" }, "In the 3D view only: the STEP is not changed. Picking a joint's faces puts the parts back as built."),
  ];
}
function measureBody() {
  const m = measure(), A = S.axActive.map((i) => S.axes[i]).filter(Boolean);
  return [grp("Selections", h("div", { class: "dl-selbox" + (A[0] ? " live" : "") }, A[0] ? `Axis 1: ${axDia(A[0])} ${axDir(A[0])}` : "Axis 1: click an axis under a part (select the part: its axes open)"),
      h("div", { class: "dl-selbox" + (A[1] ? " live" : "") }, A[1] ? `Axis 2: ${axDia(A[1])} ${axDir(A[1])}` : "Axis 2: click another")),
    m ? grp("Result", h("table", { class: "dl-kv" }, h("tr", {}, h("th", {}, "Angle"), h("td", {}, `${fmt(m.ang, 2)}°${m.ang < 0.5 ? " (parallel)" : Math.abs(m.ang - 90) < 0.5 ? " (square)" : ""}`)),
      h("tr", {}, h("th", {}, "Distance"), h("td", {}, `${fmt(m.dist, 2)} mm${m.ang < 0.5 ? " between the lines" : " (closest)"}`)))) : null];
}
async function massCalc() { S.massRes = null; const r = await api("/api/masses", {}); S.massRes = r; if (S.dlg && S.dlg.kind === "mass") renderDialog(); }
// ---- masses: a first estimate a part from its exact volume and a density for its kind, then the datasheet's where there is one
const MOTOR_RE = /^(dm|rs|rmd|ak|gim|cybergear|robstride|mg|xm|xl|xc|sts|scs|myactuator)[-_ ]?[a-z]*\d|motor|servo|actuator|stepper|nema\d/i;
const STEEL_RE = /\d{3,5}(zz|rs|2rs)\b|^(axk|hm\d|km\d|ka\d|ks\d|mr\d)|rail|slider|gear|pin|shaft|bearing|screw|bolt|nut|washer|spring/i;
const PLA = "PLA (printed, along layers)", ACT = "actuator, effective (estimate)";
function estimateFor(x) {   // -> {material, fill?, est} or null (its link's material)
  if (x.category === "printed") return { material: PLA, fill: 0.5, est: true };
  if (x.kind === "motors" || MOTOR_RE.test(x.name)) return { material: ACT, est: true };
  if (STEEL_RE.test(x.name) || x.category === "bought") return { material: "steel S355", est: true };
  if (x.category === "machined") return { material: "aluminium 6061-T6", est: true };
  return null;
}
function estimateMasses(all) {   // the parts with nothing of their own (all: the estimates again too; a datasheet's or a typed value stays)
  const pm = S.spec.part_mass || (S.spec.part_mass = {}); let n = 0;
  for (const x of (S.massRes && S.massRes.parts) || []) {
    const cur = pm[String(x.id)];
    if (cur && !(all && cur.est)) continue;
    const e = estimateFor(x);
    if (e) { pm[String(x.id)] = e; n++; } else if (cur && cur.est) delete pm[String(x.id)];
  }
  saveSpec(true).then(massCalc);
  cue(`${n} parts estimated from their kind and their exact volume: printed PLA at 50 % fill, motors ${S.mats[ACT] / 1000} g/cm³, bearings and rails steel, machined aluminium. A datasheet's mass replaces an estimate (Bought).`);
}
function massBody() {
  const r = S.massRes;
  if (!r) return [h("div", { class: "vw-hint" }, "calculating…")];
  const pm = S.spec.part_mass || (S.spec.part_mass = {}), P = r.parts || [];
  if (!S.massEstimated && !Object.keys(pm).length && P.length) { S.massEstimated = true; setTimeout(() => estimateMasses(false), 0); }   // (a first estimate, once)
  const apply = (ids, e) => { for (const i of ids) { if (e) pm[String(i)] = { ...e }; else delete pm[String(i)]; } saveSpec(true).then(massCalc); };
  const sum = (xs) => xs.reduce((a, x) => a + x.kg, 0), kgs = (x) => `${fmt(x, 3)} kg`;
  const mats = Object.keys(S.mats), printed = mats.filter((m) => /print/i.test(m)), solid = mats.filter((m) => !/print/i.test(m));
  const o = S.massOpt || (S.massOpt = { pmat: PLA, fill: 50, mmat: "aluminium 6061-T6", smat: "aluminium 6061-T6", sfill: 100, skg: "" });
  const sel = (key, list) => h("select", { onchange: (e) => { o[key] = e.target.value; } }, ...list.map((m) => h("option", { value: m, selected: o[key] === m }, m)));
  const num = (key, w, ph) => h("input", { type: "number", step: "any", min: "0", value: o[key], placeholder: ph || "", style: `width: ${w}`, onchange: (e) => { o[key] = e.target.value; } });
  const by = (c) => P.filter((x) => x.category === c), pr = by("printed"), mc = by("machined"), bo = by("bought"), un = P.filter((x) => !x.category);
  const how = (x) => (x.own.kg ? (x.own.est ? "estimate" : "datasheet") : x.own.material ? (x.own.est ? "estimate" : "set") : "link's");
  const tag = (x) => h("span", { class: "tag " + { datasheet: "ok", set: "ok", estimate: "est", "link's": "dim" }[how(x)] }, how(x));
  const names = new Map();
  for (const x of bo) { if (!names.has(x.name)) names.set(x.name, []); names.get(x.name).push(x); }
  const selIn = P.filter((x) => S.sel.includes(x.id)), typed = r.links.filter((x) => (S.spec.links.find((L) => L.name === x.link) || {}).mass_kg);
  const cats = [["printed", pr], ["bought", bo], ["machined", mc], ["not sorted", un]];
  return [
    h("div", { class: "mc-sum" }, h("b", {}, `${r.total_kg} kg`), ...cats.filter(([, xs]) => xs.length).map(([n, xs]) => h("span", {}, `${n} ${fmt(sum(xs), 2)}`)),
      typed.length ? h("span", { class: "mc-warn", title: "a typed link mass replaces its parts' masses" }, `typed: ${typed.map((x) => x.link).join(", ")}`) : null),
    row(h("button", { class: "vw-btn small", title: "parts with nothing of their own: an estimate from their kind and exact volume", onclick: () => estimateMasses(false) }, "Estimate the rest"),
      h("button", { class: "vw-btn small", title: "every estimate made again (a datasheet's mass or a value you set stays)", onclick: () => estimateMasses(true) }, "Estimate again"),
      h("span", { class: "vw-hint", title: "A vendor's STEP is simplified: a motor is a plain solid where the real one is a housing with windings, magnets and air; a printed part is solid where the print is walls and infill." }, "ⓘ why estimates")),
    ...dtabs("mass", [
      ["links", "Links", () => [h("table", { class: "vw-table" }, h("thead", {}, h("tr", {}, ...["link", "parts", "kg", "centre of mass mm", "Ixx Iyy Izz"].map((t) => h("th", {}, t)))),
        h("tbody", {}, ...r.links.map((x) => { const L = S.spec.links.find((y) => y.name === x.link) || {};
          return h("tr", {}, h("td", {}, x.link), h("td", {}, x.parts), h("td", {}, x.mass_kg ?? "–", L.mass_kg ? h("span", { class: "tag est", title: "typed in the link: replaces its parts' masses" }, "typed") : null),
            h("td", {}, (x.com_mm || []).join(", ")), h("td", { title: (x.warnings || []).join("; ") }, (x.inertia_diag || []).map((v) => fmt(v, 5)).join(", ") + ((x.warnings || []).length ? " ⚠" : ""))); }))),
        h("div", { class: "vw-hint" }, `${r.source}; each part at its own material, fill or mass, else its link's.`)]],
      ["printed", `Printed ${pr.length}`, () => [
        row(h("label", { class: "k" }, "filament"), sel("pmat", printed)),
        row(h("label", { class: "k" }, "fill %"), num("fill", "5em"), h("span", { class: "vw-hint" }, "walls + infill over solid (20 % infill, 3 walls ≈ 40–55 %)")),
        row(h("button", { class: "vw-btn small primary", disabled: !pr.length, onclick: () => apply(pr.map((x) => x.id), { material: o.pmat, fill: Math.min(1, Math.max(0.01, +o.fill / 100)) }) }, `Apply to ${pr.length} parts`),
          h("button", { class: "vw-btn small", disabled: !pr.length, onclick: () => select(pr.map((x) => x.id)) }, "Select them"), h("span", { class: "vw-hint" }, kgs(sum(pr))))]],
      ["bought", `Bought ${bo.length}`, () => [
        h("table", { class: "vw-table" }, h("thead", {}, h("tr", {}, ...["part", "×", "cm³", "now, each", "", "datasheet kg"].map((t) => h("th", {}, t)))),
          h("tbody", {}, ...[...names].map(([n, xs]) => h("tr", {}, h("td", { class: "mc-link", onclick: () => select(xs.map((x) => x.id)) }, n), h("td", {}, xs.length), h("td", {}, fmt(xs[0].vol_cm3, 1)),
            h("td", {}, fmt(xs[0].kg, 3)), h("td", {}, tag(xs[0])),
            h("td", {}, h("input", { type: "number", step: "any", min: "0", value: xs[0].own.kg && !xs[0].own.est ? xs[0].own.kg : "", placeholder: fmt(xs[0].kg, 3), style: "width: 5.5em",
              onchange: (e) => apply(xs.map((x) => x.id), +e.target.value > 0 ? { kg: +e.target.value } : estimateFor(xs[0])) })))))),
        h("div", { class: "vw-hint" }, "One copy's mass, kept for every copy and spread over its shape. Empty: the estimate (shown greyed).")]],
      ["machined", `Machined ${mc.length}`, () => [
        row(h("label", { class: "k" }, "material"), sel("mmat", solid),
          h("button", { class: "vw-btn small primary", disabled: !mc.length, onclick: () => apply(mc.map((x) => x.id), { material: o.mmat }) }, `Apply to ${mc.length} parts`),
          h("button", { class: "vw-btn small", disabled: !mc.length, onclick: () => select(mc.map((x) => x.id)) }, "Select them")),
        h("div", { class: "vw-hint" }, `${kgs(sum(mc))}${un.length ? ` · not sorted (no printed, bought or machined group in the STEP): ${[...new Set(un.map((x) => x.name))].slice(0, 6).join(", ")}` : ""}`),
        un.length ? row(h("button", { class: "vw-btn small", onclick: () => select(un.map((x) => x.id)) }, `Select the ${un.length} not sorted`)) : null]],
      ["sel", `Selection ${selIn.length}`, () => [
        h("div", { class: "vw-hint" }, selIn.length ? `${selIn.length} selected parts in links · ${kgs(sum(selIn))}` : "Select parts in the 3D view (or Select them in another tab)."),
        row(h("label", { class: "k" }, "material"), sel("smat", mats)),
        row(h("label", { class: "k" }, "fill %"), num("sfill", "5em"), h("label", { class: "k" }, "or kg each"), num("skg", "6em", "datasheet")),
        row(h("button", { class: "vw-btn small primary", disabled: !selIn.length, onclick: () => apply(selIn.map((x) => x.id), +o.skg > 0 ? { kg: +o.skg } : { material: o.smat, ...(+o.sfill > 0 && +o.sfill < 100 ? { fill: +o.sfill / 100 } : {}) }) }, "Apply"),
          h("button", { class: "vw-btn small", disabled: !selIn.length, onclick: () => apply(selIn.map((x) => x.id), null) }, "Back to the link's material")),
        selIn.length && selIn.length <= 12 ? h("table", { class: "vw-table" }, h("tbody", {}, ...selIn.map((x) => h("tr", {}, h("td", {}, x.name), h("td", {}, `${fmt(x.vol_cm3, 2)} cm³`), h("td", {}, kgs(x.kg)), h("td", {}, tag(x)))))) : null]],
    ]),
  ];
}
// ---- the URDF builder's options: kept in the robot's file (robot.json "build"), so the next export (and the next person) makes it the same way
const BUILD_DEFAULTS = { engine: "auto", chord: 0.1, collision: "parts", runner: "none", colors: true, detail: "normal", actuator: "position", control: "position" };
function buildOpts() {
  const key = JSON.stringify((S.spec && S.spec.build) || {});   // (another config loaded: its options, not the last ones shown)
  if (!S.urdfOpts || S.urdfOptsKey !== key) {
    S.urdfOptsKey = key;
    const raw = { ...BUILD_DEFAULTS, ...((S.spec && S.spec.build) || {}) };
    S.urdfOpts = new Proxy(raw, { set(t, k, v) { t[k] = v; if (S.spec) { S.spec.build = { ...t }; S.urdfOptsKey = JSON.stringify(S.spec.build); saveSpec(); } return true; } });
  }
  return S.urdfOpts;
}
// ---- dialog tabs: a long dialog split into tabs across its top (the panel is narrow: no long stacks)
function dtabs(key, list) {
  list = list.filter(Boolean); S.dtab = S.dtab || {};
  const cur = list.some((x) => x[0] === S.dtab[key]) ? S.dtab[key] : list[0][0];
  return [h("div", { class: "dl-tabs" }, ...list.map(([id, label]) => h("button", { class: id === cur ? "on" : "", onclick: () => { S.dtab[key] = id; renderDialog(); } }, label))),
    ...[].concat(list.find((x) => x[0] === cur)[2]())];
}
const ENGINE_NAME = { auto: "own engine", own: "own engine", solidcraft: "SolidCraft" };
function referencePath() {   // the robot's reference URDF (the vendor's): kept in robot.json
  return grp("Reference URDF", row(h("input", { type: "text", value: S.spec.reference || "", placeholder: "the vendor's URDF: a path on the server", style: "flex: 1",
      onchange: (e) => { S.spec.reference = e.target.value.trim() || null; S.refCmp = null; saveSpec(true).then(() => { if (S.dlg && S.dlg.kind === "review") refCompare(); }); } })),
    h("div", { class: "vw-hint" }, "Kept with the robot (robot.json): Check Robot compares the two all along; Create URDF compares the URDF with it."));
}
// ---- the joints' motors (robot-studio's actuator library): torque, speed, the motor parts' mass, the drive file's armature
async function loadMotors() { try { S.motors = await vw.api("/api/motors", { op: "list" }); } catch (e) { S.motors = null; } if (S.dlg && ["joint", "review"].includes(S.dlg.kind)) renderDialog(); }
async function setMotor(joint, motor, auto) {
  const r = await api("/api/motors", auto ? { op: "auto" } : { op: "set", joint, motor });
  S.motors = r; if (r.spec) S.spec = r.spec; if (S.dlg && S.dlg.snap === undefined) {}
  renderRobotNav(); status(); reviewNow(); if (S.spec.reference) refCompare(); if (S.dlg) renderDialog();
  cue(auto ? "Each joint's motor from the part on its bore: torque, speed and the motors' mass from the actuator library." : motor ? `${joint}: ${motor}.` : `${joint}: no motor.`);
}
function motorRow(J) {
  const M = S.motors;
  if (!M) { loadMotors(); return h("div", { class: "vw-hint" }, "motors…"); }
  if (!M.library) return h("div", { class: "vw-hint" }, "No actuator library (robot-studio's robotnode/actuator_library.yaml): set the effort and speed by hand.");
  const sg = (M.suggest || {})[J.name] || {}, cur = (M.joints || {})[J.name] || "", p = (M.presets || {})[J.name];
  return [row(h("label", { class: "k" }, "motor"), h("select", { style: "flex: 1; min-width: 0", onchange: (e) => setMotor(J.name, e.target.value || null) },
      h("option", { value: "" }, "— none (effort and speed by hand)"),
      ...M.catalog.slice().sort((a, b) => (b.id === sg.motor) - (a.id === sg.motor)).map((m) => h("option", { value: m.id, selected: m.id === cur }, `${m.id === sg.motor ? "★ " : ""}${m.name} · ${m.peak_torque ?? "?"} N·m`)))),
    sg.motor && sg.motor !== cur ? row(h("button", { class: "vw-btn small", onclick: () => setMotor(J.name, sg.motor) }, `★ ${sg.name} on its bore`)) : null,
    p ? h("div", { class: "vw-hint" }, `${p.ratio}:1 · peak ${p.peak_torque} / rated ${p.rated_torque} N·m · ${p.mass} kg · armature ${fmt(p.armature, 4)} kg·m²${p.estimated.length ? ` (estimated: ${p.estimated.join(", ")})` : ""}`) : null];
}
function motorsBody() {
  const M = S.motors;
  if (!M) { loadMotors(); return [h("div", { class: "vw-hint" }, "motors…")]; }
  if (!M.library) return [h("div", { class: "vw-hint" }, "No actuator library found (robot-studio's robotnode/actuator_library.yaml, or $ROBOTNODE_LIBRARY).")];
  const name = (id) => (M.catalog.find((m) => m.id === id) || {}).name || id;
  const js = Object.keys(M.joints || {});
  return [row(h("button", { class: "vw-btn small primary", onclick: () => setMotor(null, null, true) }, "Use the motor on each bore"),
      h("span", { class: "vw-hint" }, "its torque limit, speed and mass from the library; its armature, friction, damping into the drive file")),
    h("table", { class: "vw-table" }, h("thead", {}, h("tr", {}, ...["joint", "on its bore", "motor", "peak N·m", "armature kg·m²"].map((t) => h("th", {}, t)))),
      h("tbody", {}, ...js.map((j) => { const sg = (M.suggest || {})[j] || {}, cur = M.joints[j], p = (M.presets || {})[j];
        return h("tr", {}, h("td", {}, j), h("td", {}, sg.name || "–"), h("td", { class: cur ? "" : sg.motor ? "mc-warn" : "" }, cur ? name(cur) : sg.motor ? `none (★ ${name(sg.motor)})` : "none"),
          h("td", {}, p ? p.peak_torque : "–"), h("td", {}, p ? fmt(p.armature, 4) : "–")); }))),
    h("div", { class: "vw-hint" }, "robot-studio's actuator library: datasheet numbers with their source; armature = rotor inertia × ratio²; friction and damping are its estimates where no datasheet gives them.")];
}
// ---- Check Robot: the findings by step, each with its fix
const STEP_NAMES = { links: "Links", joints: "Joints", frames: "Frames · tip", mass: "Mass", reference: "Reference", urdf: "URDF" };
const LEVEL = { fail: ["✗", "mc-bad", "wrong"], warn: ["⚠", "mc-warn", "most likely wrong"], info: ["ⓘ", "vw-hint", "worth a look"] };
function openReview(step) { S.reviewStep = step || null; S.dtab = S.dtab || {}; S.dtab.review = step === "reference" ? "ref" : "find"; openDialog("review"); reviewNow(); if (S.spec.reference) refCompare(); }
function fixFinding(f) {
  const x = f.fix || {}, idx = (n) => S.spec.links.findIndex((L) => L.name === n);
  const byJoint = (n) => S.spec.links.findIndex((L) => L.joint && L.joint.name === n);
  if (x.do === "link" || x.do === "frame") { const k = x.link != null ? idx(x.link) : 0; openDialog("link", k < 0 ? 0 : k); }
  else if (x.do === "joint") { const k = x.link != null ? idx(x.link) : byJoint(x.joint); if (k >= 0) openDialog("joint", k); }
  else if (x.do === "mass") { openDialog("mass"); if (x.ids) select(x.ids); }
  else if (x.do === "select") { nav("assembly"); select(x.ids || []); if (x.ids && x.ids[0] != null) reveal(x.ids[0]); }
  else if (x.do === "links") { closeDialog(true); ribbon("robot"); cue("Robot → Links from Sub-assemblies, or select parts and New Link."); }
  else if (x.do === "urdf") openDialog("urdf");
  else if (x.do === "reference") { S.dtab = S.dtab || {}; S.dtab.review = "ref"; if (!(S.dlg && S.dlg.kind === "review")) openDialog("review"); else renderDialog(); refCompare(); }
}
function findingRow(f) {
  const [ic, cls] = LEVEL[f.level] || LEVEL.info, x = f.fix || {};
  return h("div", { class: "mc-find " + f.level },
    h("span", { class: "ic " + cls }, ic),
    h("div", { class: "tx" }, h("b", {}, f.title), h("div", { class: "vw-hint" }, f.detail)),
    h("div", { class: "fx" },
      x.do === "frame" && x.frame ? h("button", { class: "vw-btn small primary", title: "set the base's frame so the robot faces its +x", onclick: () => { S.spec.links[0].frame = x.frame; saveSpec(true); cue(`The base's frame: x along CAD ${x.frame.x}.`); } }, "Apply") : null,
      x.do ? h("button", { class: "vw-btn small", onclick: () => fixFinding(f) }, { link: "Open link", frame: "Open frame", joint: "Open joint", mass: "Open Mass", select: "Select them", links: "How", urdf: "Open URDF" }[x.do] || "Open") : null));
}
function findingsList(fs, stepFirst) {
  if (!fs.length) return [h("div", { class: "mc-ok" }, "✓ nothing found")];
  const order = ["fail", "warn", "info"], by = {};
  for (const f of fs) (by[f.step] || (by[f.step] = [])).push(f);
  const steps = Object.keys(STEP_NAMES).filter((k) => by[k]).sort((a, b) => (a === stepFirst ? -1 : b === stepFirst ? 1 : 0));
  return steps.map((k) => grp(`${STEP_NAMES[k]} · ${by[k].filter((f) => f.level === "fail").length} wrong, ${by[k].filter((f) => f.level === "warn").length} warnings, ${by[k].filter((f) => f.level === "info").length} notes`,
    ...by[k].sort((a, b) => order.indexOf(a.level) - order.indexOf(b.level)).map(findingRow)));
}
function reviewBody() {
  const fs = S.review;
  if (!fs) return [h("div", { class: "vw-hint" }, "checking…")];
  const n = (l) => fs.filter((f) => f.level === l).length;
  return [h("div", { class: "mc-sum" }, h("b", { class: n("fail") ? "mc-bad" : n("warn") ? "mc-warn" : "mc-ok" }, n("fail") ? `✗ ${n("fail")} wrong` : n("warn") ? `⚠ ${n("warn")} warnings` : "✓ nothing wrong"),
      h("span", {}, `${n("warn")} warnings · ${n("info")} notes`), h("button", { class: "vw-btn small", onclick: () => { reviewNow(); if (S.spec.reference) refCompare(); } }, "Check again")),
    ...dtabs("review", [
      ["find", "Findings", () => [h("div", { class: "vw-hint" }, "✗ wrong: a simulator would be fed nonsense · ⚠ most likely wrong · ⓘ worth a look."), ...findingsList(fs.filter((f) => f.step !== "reference"), S.reviewStep)]],
      ["motors", "Motors", () => motorsBody()],
      ["ref", S.spec.reference ? (S.refErr ? "Reference ⚠" : !S.refCmp ? "Reference …" : S.refCmp.agree ? "Reference ✓" : "Reference ⚠") : "Reference", () => refBody()],
    ])];
}
function failedJob(j) {   // an export that stopped: the error, where, and what it had done before
  return h("div", {}, h("div", { class: "mc-bad" }, `✗ ${j.error}`),
    j.where ? h("div", { class: "vw-hint" }, `${j.where} · after ${fmt(j.elapsed || 0, 1)} s`) : null,
    Array.isArray(j.log) && j.log.length ? h("ol", { class: "vw-hint" }, ...j.log.slice(-12).map((x) => h("li", {}, x))) : null,
    j.file ? h("div", { class: "vw-hint" }, "The whole log: ", h("code", {}, j.file)) : null);
}
// ---- the reference URDF: compared with the robot's definition all along, and the robot made to agree with it
async function refCompare() {
  if (!S.spec.reference) { S.refCmp = null; return; }
  try { S.refCmp = (await vw.api("/api/reference", { op: "compare" })).compare; S.refErr = null; } catch (e) { S.refCmp = null; S.refErr = String(e.message || e); }
  if (S.dlg && S.dlg.kind === "review") renderDialog(); renderFlow();
}
async function refAgree(what) {
  const r = await api("/api/reference", { op: "agree", what });
  S.spec = r.spec; S.refCmp = r.compare; arrowsSync(); renderRobotNav(); renderTree(); status(); reviewNow();
  cue(r.done.length ? `Made to agree: ${r.done.slice(0, 8).join(", ")}${r.done.length > 8 ? "…" : ""}.` : "Nothing to change: they agree.");
  if (S.dlg) renderDialog();
}
// the reference's whole robot: its links, joints, frames, limits and inertias, the STEP's parts its shapes
async function refTake() {
  cue("Laying the STEP on the reference's meshes…"); S.taking = true; renderDialog();
  try {
    const r = await api("/api/reference", { op: "take", path: S.spec.reference });
    newRobot(r.spec); S.refCmp = r.compare; S.refTook = r.report;
    cue(`The reference's robot: ${r.report.links.length} links, ${r.report.links.reduce((a, x) => a + x.parts, 0)} parts placed, ${r.report.fit_mm} mm apart (median). Export → Create URDF.`);
  } finally { S.taking = false; if (S.dlg) renderDialog(); }
}
function newRobot(spec) {   // (another robot in the open one's place)
  S.spec = spec; S.openLink = 0; S.refCmp = null; S.job = null; S.urdfOpts = null; S.studioFolder = null; S.toStudio = null; S.asset = null;
  arrowsSync(); renderRobotNav(); renderTree(); status(); reviewNow(); renderFlow();
}
// ---- the builder config: a robot made before for this STEP (robot.json), found or by its path
async function loadConfigs() { try { S.configs = await vw.api("/api/configs"); } catch (e) { S.configs = { configs: [], current: null }; } if (S.dlg && S.dlg.kind === "config") renderDialog(); renderTree(); renderFlow(); }
const configWaits = () => (S.configs && !S.configs.current && S.configs.configs.length && S.spec && (S.spec.links.length < 2 || S.spec.links.some((L) => !L.parts.length)) ? S.configs.configs[0] : null);   // (an unfinished robot, and a finished one saved for this STEP)
async function useConfig(path) {
  const r = await api("/api/config", { path });
  newRobot(r.spec); S.configs = { ...(S.configs || { configs: [] }), current: r.config };
  if (S.spec.reference) refCompare();
  const c = r.config;
  cue(`Loaded ${c.name}: ${c.links} links, ${c.joints.length} moving joints, ${c.kept} of ${c.parts} parts found. Export → Create URDF.`);
  if (S.dlg) renderDialog();
}
function configBody() {
  const C = S.configs; if (!C) { loadConfigs(); return [h("div", { class: "vw-hint" }, "looking…")]; }
  const b = (o) => [o.engine === "solidcraft" ? "SolidCraft" : "own engine", o.detail && `${o.detail} visuals`, o.collision && `collision: ${o.collision}`, o.runner && o.runner !== "none" && o.runner].filter(Boolean).join(" · ");
  return [
    C.current ? h("div", { class: "mc-ok" }, `This robot was loaded from ${C.current.path.split("/").pop()}`, (C.current.lost || []).length ? h("div", { class: "mc-warn" }, `${C.current.lost.length} parts not found: ${C.current.lost.slice(0, 8).join(", ")}`) : null) : null,
    grp("Found for this STEP", ...(C.configs.length ? C.configs.map((c) => h("div", { class: "cfg" },
      row(h("b", { style: "flex: 1; min-width: 0" }, c.name), h("button", { class: "vw-btn small primary", title: c.path, onclick: () => useConfig(c.path) }, "Load")),
      h("div", { class: "vw-hint" }, `${c.links} links · ${c.joints.length} moving joints (${c.joints.join(", ")}) · ${c.kept} of ${c.parts} parts here`),
      h("div", { class: "vw-hint" }, `${b(c.build)}${c.reference ? ` · reference ${c.reference.split("/").pop()}` : ""} · ${c.where}`))) : [h("div", { class: "vw-hint" }, "None: no saved robot has this STEP's parts.")])),
    grp("Another one", row(h("input", { type: "text", id: "cfgpath", placeholder: "/path/to/robot.json", style: "flex: 1" }),
      h("button", { class: "vw-btn small", onclick: () => { const p = $("cfgpath").value.trim(); if (p) useConfig(p); } }, "Load"))),
    h("div", { class: "vw-hint" }, "Everything the URDF is made from: links and their parts, joints, frames, limits, masses, the reference URDF and the builder's options. The robot now open is kept beside it (robot.before-….json) and replaced."),
  ];
}
function refBody() {
  const c = S.refCmp, o = S.refWhat || (S.refWhat = { senses: true, facing: true, limits: true, frames: false, inertias: false, masses: false });
  const out = [referencePath()];
  if (!S.spec.reference) return [...out, h("div", { class: "vw-hint" }, "The vendor's own URDF (reBot: Seeed's): each joint's place and sense, its limits and drive, and each link's mass are compared with it; Make it agree changes the robot to match.")];
  if (S.refErr) return [...out, h("div", { class: "mc-bad" }, S.refErr)];
  if (!c) { refCompare(); return [...out, h("div", { class: "vw-hint" }, "comparing…")]; }
  const pct = (a, b) => (b > 0 ? `${a / b >= 1 ? "+" : ""}${Math.round(100 * (a / b - 1))} %` : "");
  const sense = (r) => h("td", { class: r.sense === "same" ? "mc-ok" : r.sense === "opposite" ? "mc-warn" : "mc-bad" }, r.sense === "same" ? "✓" : r.sense === "opposite" ? "⇄" : "✗");
  const lim = (x) => (x && x[0] != null ? `${fmt(x[0], 0)}…${fmt(x[1], 0)}` : "–");
  const bad = c.findings.filter((f) => f.level !== "info");
  return [...out,
    h("div", { class: c.agree ? "mc-ok" : "mc-warn" }, c.agree ? "✓ the robot agrees with the reference" : `⚠ ${bad.length} disagreements`, h("span", { class: "vw-hint" }, ` · ${c.total_kg[0]} kg here, ${c.total_kg[1]} kg there (${pct(c.total_kg[0], c.total_kg[1])}) · turned ${c.yaw_deg}° to fit · ${c.joints[0]} / ${c.joints[1]} joints`)),
    h("table", { class: "vw-table" }, h("thead", {}, h("tr", {}, ...[["joint", "ours (the reference's in its tooltip)"], ["⇄", "the sense it turns"], ["mm", "the axes apart"], ["length", "mm from the joint before (between the axes): ours / the reference's"], ["kg", "this link's mass: ours / the reference's"], ["limits °", "ours / the reference's"], ["drive", "effort / speed: ours | the reference's"]].map(([t, ti]) => h("th", { title: ti }, t)))),
      h("tbody", {}, h("tr", {}, h("td", {}, "base"), h("td", {}), h("td", {}), h("td", {}), h("td", {}, `${fmt(c.base_kg[0], 3)} / ${fmt(c.base_kg[1], 3)}`), h("td", {}), h("td", {})),
        ...c.rows.map((r) => h("tr", {}, h("td", { title: `the reference's ${r.ref_joint}` }, r.joint), sense(r), h("td", {}, `${r.axis_apart_mm}`),
          h("td", { class: r.length_mm && Math.abs(r.length_mm[0] - r.length_mm[1]) > 2 ? "mc-warn" : "" }, r.length_mm ? `${r.length_mm[0]} / ${r.length_mm[1]}` : "–"),
          h("td", { class: r.kg[1] > 0 && Math.abs(r.kg[0] / r.kg[1] - 1) > 0.15 ? "mc-warn" : "" }, `${fmt(r.kg[0], 3)} / ${fmt(r.kg[1], 3)}`),
          h("td", {}, `${lim(r.limits[0])} / ${lim(r.limits[1])}`), h("td", {}, `${r.effort[0] ?? "–"}/${r.velocity[0] ?? "–"} | ${r.effort[1] ?? "–"}/${r.velocity[1] ?? "–"}`))))),
    grp("Take the reference's robot",
      h("div", { class: "vw-hint" }, "Its links (a gripper's fingers too), joints, frames, limits, drives, inertias and colours, by its names; each part of the STEP goes to the link whose mesh it lies on. Replaces this robot's links and joints."),
      row(h("button", { class: "vw-btn small primary", id: "reftake", disabled: !!S.taking, onclick: refTake }, S.taking ? "working…" : "Take the reference's robot"))),
    grp("Make it agree",
      ...[["senses", "joint senses: flip the joints that turn the other way (their limits with them)"], ["facing", "facing: turn the base's frame to face as the reference does"],
        ["limits", "limits, effort and speed: the reference's"], ["frames", "joint frames and points: the reference's (the URDF's joint origins and link lengths as its)"],
        ["inertias", "link inertias: the reference's mass, centre and inertia (given: they replace the parts')"], ["masses", "link masses only: the reference's, typed"]].map(([k, t]) =>
        row(h("label", { class: "vw-switch" }, h("input", { type: "checkbox", checked: !!o[k], onchange: (e) => { o[k] = e.target.checked; } }), " " + t))),
      row(h("button", { class: "vw-btn small primary", onclick: () => refAgree(Object.keys(o).filter((k) => o[k])) }, "Make it agree"),
        h("span", { class: "vw-hint" }, "Cancel on the dialog takes it back."))),
    ...(bad.length ? findingsList(c.findings) : [])];
}
function weighedTable(w) {   // the builder's own weighing against the inertials given
  if (!w || !w.length) return null;
  const pc = (x) => `${x > 0 ? "+" : ""}${fmt(x, 1)}`;
  return grp("The builder's own weighing against them", h("table", { class: "vw-table" }, h("tr", {}, ...["link", "mass %", "centre mm", "inertia %"].map((t) => h("th", {}, t))),
    ...w.map((x) => h("tr", {}, h("td", {}, x.link), h("td", {}, pc(x.mass_pct)), h("td", {}, fmt(x.com_mm, 1)), h("td", {}, x.inertia_pct.map(pc).join(" / "))))));
}
function correctedTable(w) {   // what the parts weigh, and the correction that makes the link the reference's
  if (!w || !w.length) return null;
  return grp("Parts and corrections", h("table", { class: "vw-table" }, h("tr", {}, ...["link", "parts kg", "correction kg", "link kg"].map((t) => h("th", {}, t))),
    ...w.map((x) => h("tr", {}, h("td", {}, x.link), h("td", {}, fmt(x.parts_kg, 4)), h("td", {}, `${x.correction_kg > 0 ? "+" : ""}${fmt(x.correction_kg, 4)}`), h("td", {}, fmt(x.total_kg, 4))))));
}
async function refCalibrate() {   // the given inertials made corrections: the parts (and motors) count again
  const r = await api("/api/reference", { op: "calibrate", path: S.spec.reference });
  newRobot(r.spec); S.refCmp = r.compare; cue(`${r.links.length} links: the parts weighed, with a correction to the reference's. Another motor or part now changes its link.`); renderDialog();
}
function compareTable(c) {
  if (!c) return null;
  if (c.same) return h("div", {}, h("div", { class: c.same.same ? "mc-ok" : "mc-warn" }, h("b", {}, c.same.same ? "✓ the same robot as the reference" : "⚠ not the reference's robot")),
    h("div", { class: "vw-hint" }, `${c.same.links[0]} / ${c.same.links[1]} links · ${c.same.joints[0]} / ${c.same.joints[1]} joints, by name · largest differences: joint origin ${c.same.worst.origin_mm} mm, frame ${c.same.worst.turn_deg}°, limits ${c.same.worst.limits}, mass ${c.same.worst.mass_kg} kg, centre of mass ${c.same.worst.com_mm} mm, inertia ${c.same.worst.inertia_pct} %. The shapes are the STEP's.`),
    c.same.diffs.length ? h("details", {}, h("summary", { class: "vw-hint" }, `${c.same.diffs.length} differences`), ...c.same.diffs.slice(0, 40).map((x) => h("div", { class: "vw-hint" }, x))) : null);
  const pct = (a, b) => (b > 0 ? `${a / b >= 1 ? "+" : ""}${Math.round(100 * (a / b - 1))} %` : "");
  return grp(`Against the reference · ${c.total_kg[0]} kg here, ${c.total_kg[1]} kg there (${pct(c.total_kg[0], c.total_kg[1])}) · turned ${c.yaw_deg}° to fit`,
    h("table", { class: "vw-table" }, h("thead", {}, h("tr", {}, ...["joint", "reference", "sense", "axes apart", "carries kg (here / there)"].map((t) => h("th", {}, t)))),
      h("tbody", {}, ...c.rows.map((r) => h("tr", {}, h("td", {}, r.joint), h("td", {}, r.ref_joint),
        h("td", { class: r.sense === "same" ? "mc-ok" : r.sense === "opposite" ? "mc-warn" : "mc-bad" }, r.sense === "same" ? "✓ same" : r.sense === "opposite" ? "⇄ opposite" : `✗ ${r.angle_deg}° off`),
        h("td", {}, `${r.axis_apart_mm} mm`), h("td", {}, `${r.carried_kg[0]} / ${r.carried_kg[1]} (${pct(r.carried_kg[0], r.carried_kg[1])})`))))),
    h("div", { class: "vw-hint" }, "The moving joints in order. Sense: a positive angle turns it the same way as the reference's (the real motor's) or the other way (⇄: flip the axis). Carries: the mass of everything the joint moves."));
}
function urdfBody() {
  const j = S.job, o = buildOpts();
  if (S.toStudio == null) S.toStudio = !!o.to_studio;   // (kept with the options; here too for a server that does not know it)
  const sel = (key, opts) => h("select", { onchange: (e) => { o[key] = e.target.value; } }, ...opts.map(([v, t]) => h("option", { value: v, selected: o[key] === v }, t)));
  const res = [];
  if (j && j.state === "running") res.push(h("div", { class: "vw-hint" }, `${fmt(j.elapsed || 0, 0)} s · ${j.log || "working…"}`));
  else if (j && j.state === "failed") res.push(failedJob(j));
  else if (j && j.state === "done") {
    const r = j.result, v = r.validation;
    res.push(h("div", { class: v.ok ? "mc-ok" : "mc-bad" }, h("b", {}, v.ok ? "✓ every check passed" : "✗ some checks failed")),
      h("div", { class: "vw-hint" }, `${r.engine === "solidcraft" ? "SolidCraft" : "own engine"} · ${r.seconds} s · ${r.urdf_links} URDF links · ${r.mass_kg} kg · ${v.compiled_mass_kg ?? "–"} kg compiled (moving links)` + (r.matched != null ? ` · ${r.matched}/${r.parts} parts matched` : "")),
      h("table", { class: "dl-kv" }, ...v.checks.map((c) => h("tr", {}, h("th", { class: c.ok ? "mc-ok" : "mc-bad" }, c.ok ? "✓" : "✗"), h("td", {}, c.check, h("div", { class: "vw-hint" }, c.detail))))),
      (r.review || []).length ? h("div", { class: "vw-hint" }, `${(r.review || []).filter((f) => f.level !== "info").length} warnings about the URDF${r.reference ? " and the reference" : ""}:`) : null,
      ...((r.review || []).length ? findingsList(r.review) : []),
      compareTable(r.compare),
      r.warnings && r.warnings.length ? h("details", {}, h("summary", { class: "vw-hint" }, `${r.warnings.length} warnings`), ...r.warnings.slice(0, 30).map((w) => h("div", { class: "vw-hint" }, w))) : null,
      h("div", { class: "vw-hint" }, "URDF: ", h("code", {}, r.urdf)), h("div", { class: "vw-hint" }, "robot-studio: ", h("code", {}, `python -m worldstudio ${r.project.replace(/\/project\.yaml$/, "")}`)),
      r.colors && r.colors.length ? h("div", { class: "vw-hint" }, "colours: ", ...r.colors.map((c) => h("span", { class: "sw", style: `background:${c}`, title: c })), ` ${r.colors.length}`) : null,
      simplifyResult(r),
      studioResult(r));
  }
  if (j && j.state === "done" && S.lastJobShown !== j) { S.lastJobShown = j; S.dtab = S.dtab || {}; S.dtab.urdf = "result"; }   // (a finished build: its result shown)
  return [
    row(h("button", { class: "vw-btn primary", id: "createurdf", disabled: (j && j.state === "running") || (S.toStudio && !studioCheck().ok), onclick: async () => {
      if (!(await dkSync())) return;   // (what was changed in the editor's view first)
      if (S.toStudio) o.studio = S.studioFolder; else o.engine = o.engine;   // (what it is made with is kept, the defaults as well)
      S.job = { state: "running", elapsed: 0, log: "starting…" }; S.exportSig = specSig(); renderDialog(); renderFlow();
      try { await api("/api/export", { ...o, studio: S.toStudio ? S.studioFolder : null, reference: S.spec.reference || null }); } catch (e) { S.job = null; renderDialog(); }
    } }, S.toStudio ? "Create, validate and write the project" : "Create and validate")),
    row(h("label", { class: "vw-switch", title: "the URDF, its config and the STEP as a project robot-studio opens" }, h("input", { type: "checkbox", id: "tostudio", checked: !!S.toStudio, onchange: (e) => { S.toStudio = o.to_studio = e.target.checked; renderDialog(); } }), " also write it as a studio project")),
    S.toStudio ? studioWhere() : null,
    h("div", { class: "vw-hint" }, `${ENGINE_NAME[o.engine] || o.engine} · ${o.detail} visuals · ${o.runner === "none" ? "no simulator" : o.runner}${S.spec.reference ? " · against the reference" : ""} · kept in robot.json`),
    row(h("button", { class: "vw-btn small", onclick: () => openDialog("config") }, "Builder config…"),
      h("span", { class: "vw-hint" }, S.configs && S.configs.current ? `from ${S.configs.current.path.split("/").pop()}` : "a robot saved before for this STEP")),
    ...dtabs("urdf", [
      ["build", "Engine", () => [grp("Engine", row(sel("engine", [["auto", "auto (own)"], ["own", "own (exact solids, seconds)"], ["solidcraft", "SolidCraft (exact solids, a minute)"]])),
      h("div", { class: "vw-hint" }, "Both give exact masses and inertias from the STEP's solids (they agree to 0.01 % on the reBot); the own engine takes seconds, SolidCraft a minute (it reads the STEP itself). " + (S.solidcraft ? "SolidCraft is installed." : "SolidCraft's command line is not installed (python tools/get_solidcraft.py --cli)."))), grp("Options", row(h("label", { class: "vw-switch", title: "each link's visual split by colour: a mesh and a <material> a colour" }, h("input", { type: "checkbox", checked: o.colors !== false, onchange: (e) => { o.colors = e.target.checked; } }), " colours in the URDF")),
      h("div", { class: "vw-hint" }, colourSummary()))]],
      S.spec.links.some((L) => L.inertial) ? ["inertia", "Inertia", () => [grp("Masses and inertias", row(sel("inertia", [["given", "the reference's, as given"], ["parts", "the builder's own: the parts weighed"]])),
        h("div", { class: "vw-hint" }, `${S.spec.links.filter((L) => L.inertial).length} links have an inertial given by the reference. Given: written as it is. Own: from the parts' shapes, materials, fills and the links' typed masses (Evaluate → Mass Properties).`)),
        row(h("button", { class: "vw-btn small primary", id: "calib", onclick: refCalibrate }, "Weigh the parts, corrected to the reference")),
        h("div", { class: "vw-hint" }, "The same masses and inertias, but live: each link is what its parts and motors weigh plus a fixed correction, so another motor or part changes it."),
        weighedTable(S.job && S.job.result && S.job.result.weighed)]]
      : S.spec.links.some((L) => L.correction) ? ["inertia", "Inertia", () => [h("div", { class: "vw-hint" }, "Each link: what its parts and motors weigh (their materials, fills and datasheet masses) plus a correction to the reference's mass, centre and inertia. Another motor or part changes its link; clear a correction in the link's Mass tab."),
        correctedTable(S.job && S.job.result && S.job.result.corrected)]] : null,
      ["simplify", "Simplify", () => [simplifyOptions(o, true)]],
      ["sim", "Simulation", () => [driveOptions(o)]],
      ["ref", "Reference", () => [referencePath()]],
      res.length ? ["result", "Result", () => res] : null,
    ]),
  ];
}
// what the URDF keeps for a simulator (MuJoCo, Isaac Sim): a URDF link a robot link, light visuals, convex collision shapes
const DETAILS = [["normal", "normal (~25 k faces a link)"], ["fine", "fine (~60 k)"], ["coarse", "coarse (~8 k)"], ["full", "full (the CAD meshes as they are)"]];
const COLLS = [["parts", "a convex hull a part"], ["hull", "one hull a link"], ["decompose", "decomposed (V-HACD; own engine)"]];
function simplifyOptions(o, withChord) {
  const pick = (key, list) => h("select", { onchange: (e) => { o[key] = e.target.value; renderDialog(); } }, ...list.map(([v, t]) => h("option", { value: v, selected: o[key] === v }, t)));
  return grp("Simplify for simulation",
    row(h("label", { class: "k" }, "visual detail"), pick("detail", DETAILS)),
    row(h("label", { class: "k" }, "collision"), pick("collision", COLLS)),
    withChord ? row(h("label", { class: "k" }, "SolidCraft chord mm"), h("input", { type: "number", value: o.chord, min: "0.001", step: "0.01", style: "width: 6em", onchange: (e) => { o.chord = +e.target.value; } })) : null,
    h("div", { class: "vw-hint" }, "Always: one URDF link a robot link (SolidCraft's part links folded in, masses and inertias added), no massless links. "
      + "Each link's visual joined, one mesh a colour, cut down to the detail; collisions convex (what MuJoCo and Isaac Sim use anyway). The physics (masses, inertias, joints) is not changed."));
}
function simplifyResult(r) {
  const m = r.merged, v = r.visuals, k = (n) => (n >= 1e6 ? `${fmt(n / 1e6, 2)} M` : `${fmt(n / 1e3, 0)} k`);
  const bits = [m ? `${m.links_before} → ${m.links} URDF links` : null, v ? `visual faces ${k(v.faces_before)} → ${k(v.faces)}` : null, r.tip ? `tip ${r.tip}` : null].filter(Boolean);
  return bits.length ? h("div", { class: "vw-hint" }, bits.join(" · ")) : null;
}
// the robot in robot-studio: which simulator, which drives, which controller (robotnode's runner, actuator file and task controller)
const SIMS = [["none", "none (no simulator)"], ["mujoco", "MuJoCo"], ["steel", "Steel (Newton)"], ["isaac", "Isaac Sim"]];
const ACTS = [["position", "position drive (the simulator's PD)", "the simulator's own joint drive, PD inside the solver: stiff and stable at a 2 ms step"],
  ["pd_dc_motor", "explicit PD + DC motor", "robotnode computes the PD each 1 ms step on a DC motor's torque-speed line (Isaac Lab's DCMotor); gains capped by each joint's inertia"],
  ["mit", "MIT-mode drive", "q*, dq*, kp, kd and a feed-forward torque each cycle, quantised on the MIT frame, 2 ms bus delay, a current loop (Damiao, CubeMars style); gains capped for its step and range"]];
const CTLS = [["position", "position", "the task controller sends a position setpoint and its gains: the drive's PD does the rest"],
  ["mit", "MIT (gains and torque)", "the task controller sends q*, dq* and the feed-forward torque (gravity, inertia) each cycle, the drive's gains: impedance and force tasks possible"]];
const SIM_ACTS = { isaac: ["position", "pd_dc_motor"] };   // (Isaac Sim's runner has no MIT drive)
function driveOptions(o) {
  o.runner = o.runner || "none"; o.actuator = o.actuator || "position"; o.control = o.control || "position";
  const ok = (a) => !SIM_ACTS[o.runner] || SIM_ACTS[o.runner].includes(a);
  if (!ok(o.actuator)) o.actuator = "position";
  const tip = (list, v) => (list.find((x) => x[0] === v) || [])[2] || "";
  const pick = (key, list, en) => h("select", { onchange: (e) => { o[key] = e.target.value; renderDialog(); } },
    ...list.map(([v, t]) => h("option", { value: v, selected: o[key] === v, disabled: en && !en(v) }, t + (en && !en(v) ? " (not in this simulator)" : ""))));
  return grp("Simulation (robot-studio)",
    row(h("label", { class: "k" }, "simulator"), pick("runner", SIMS)),
    row(h("label", { class: "k" }, "drives"), pick("actuator", ACTS, ok)), h("div", { class: "vw-hint" }, tip(ACTS, o.actuator)),
    row(h("label", { class: "k" }, "controller"), pick("control", CTLS)), h("div", { class: "vw-hint" }, tip(CTLS, o.control)),
    h("div", { class: "vw-hint" }, "Written as robot/<name>_actuator.yaml (the drives) and robot/<name>.yaml (runner.kind, the task controller). The gains: the full effort at about 6° off; for an explicit drive robotnode's own stability rule for the step, from each joint's inertia (Pinocchio). Motors' own data (armature, friction) are not known: 0."));
}
function colourSummary() {
  const c = S.colors;
  if (!c || !c.ready) return "The STEP's colours: being read…";
  const bound = Object.keys((S.spec && S.spec.colors) || {}).length, nf = Object.values(c.faces || {}).reduce((a, n) => a + n, 0);
  return `Colours: ${Object.keys(c.parts || {}).length} parts coloured by the STEP${nf ? `, ${nf} faces of their own colour` : ""}${bound ? `, ${bound} parts bound by you` : ""}; the rest their link's colour or grey. The own engine writes them; SolidCraft's export keeps its own.`;
}
// where a studio project is written: the workspace (a folder of projects) and the project's folder in it, both to pick or to type
const NEWF = "\u0000new";
function studioCheck() {   // (asked once a place: whether it may be written, the workspaces and the projects there)
  const o = buildOpts(), chk = S.studioChk;
  if (S.studioFolder == null) S.studioFolder = o.studio || `${(S.spec && S.spec.name) || "robot"}_crafted`;
  const f = S.studioFolder, w = o.workspace || "";
  if (!chk || chk.folder !== f || chk.asked !== w) {
    S.studioChk = { ...(chk || {}), folder: f, asked: w, pending: true, ok: false };
    vw.api("/api/studio_check", { folder: f, workspace: w }).then((r) => { if (S.studioFolder === f && (o.workspace || "") === w) { S.studioChk = { ...r, folder: f, asked: w }; if (S.dlg && (S.dlg.kind === "studio" || S.dlg.kind === "urdf")) renderDialog(); } }).catch(() => {});
  }
  return S.studioChk;
}
function studioWhere() {
  const o = buildOpts(), chk = studioCheck(), all = chk.workspaces || [], ours = (chk.projects || []).filter((p) => p.ours).map((p) => p.name);
  const setW = (w) => { S.typeWs = false; o.workspace = w === all[0] ? "" : w; renderDialog(); }, setF = (f) => { S.studioFolder = f; o.studio = f; renderDialog(); };
  const cur = o.workspace || all[0] || "", known = all.includes(cur), taken = ours.includes(S.studioFolder);
  return grp("Studio project",
    row(h("label", { class: "k" }, "workspace"), h("select", { id: "stws", style: "flex: 1; min-width: 0", title: cur, onchange: (e) => { if (e.target.value === NEWF) { S.typeWs = true; renderDialog(); } else setW(e.target.value); } },
      ...all.map((w) => h("option", { value: w, selected: w === cur && !S.typeWs }, w)), h("option", { value: NEWF, selected: !!S.typeWs || !known }, "another folder…"))),
    S.typeWs || !known ? row(h("label", { class: "k" }, "path"), h("input", { type: "text", id: "stwspath", value: known ? "" : cur, placeholder: "/path/to/a studio's examples", style: "flex: 1", onchange: (e) => { const w = e.target.value.trim(); if (w) setW(w); } })) : null,
    row(h("label", { class: "k" }, "project"), h("select", { id: "stproj", title: "a project model-crafter wrote before (written again), or a new one", onchange: (e) => setF(e.target.value === NEWF ? `${(S.spec && S.spec.name) || "robot"}_crafted` : e.target.value) },
      h("option", { value: NEWF, selected: !taken }, "new:"), ...ours.map((n) => h("option", { value: n, selected: n === S.studioFolder }, n))),
      h("input", { type: "text", id: "stname", value: S.studioFolder, style: "flex: 1; min-width: 0", title: "the project's folder in the workspace", onchange: (e) => setF(e.target.value.trim()) })),
    chk.pending ? h("div", { class: "vw-hint" }, "checking…") : h("div", { class: chk.ok ? "vw-hint" : "mc-bad" }, chk.ok ? `${chk.path}${chk.exists ? " (written by model-crafter before: its robot is replaced)" : " (new)"}` : chk.why));
}
function studioResult(r) {
  return r.studio ? h("div", { class: "mc-ok" }, `Written to the studio: ${r.studio.path}${r.studio.replaced ? " (replaced)" : ""}`, h("div", { class: "vw-hint" }, "open it: ", h("code", {}, r.studio.open))) : null;
}
function studioBody() {
  const o = buildOpts(), chk = studioCheck(), j = S.job, r = j && j.state === "done" ? j.result : null;
  if (r && S.lastStudioShown !== j) { S.lastStudioShown = j; S.dtab = S.dtab || {}; S.dtab.studio = "result"; }
  return [
    row(h("button", { class: "vw-btn primary", disabled: !chk.ok || (j && j.state === "running"), onclick: async () => {
      if (!(await dkSync())) return;   // (what was changed in the editor's view first)
      o.studio = S.studioFolder;   // (kept, with the options)
      S.job = { state: "running", elapsed: 0, log: "starting…" }; S.exportSig = specSig(); renderDialog(); renderFlow();
      try { await api("/api/export", { ...o, studio: S.studioFolder, reference: S.spec.reference || null }); } catch (e) { S.job = null; renderDialog(); }
    } }, "Create the URDF and write the project")),
    j && j.state === "running" ? h("div", { class: "vw-hint" }, `${fmt(j.elapsed || 0, 0)} s · ${j.log || "working…"}`) : null,
    j && j.state === "failed" ? failedJob(j) : null,
    ...dtabs("studio", [
      ["where", "Where", () => [studioWhere(), grp("What is written", h("ul", { class: "dl-steps" }, h("li", {}, "project.yaml: the robot, and the STEP as its CAD model"), h("li", {}, "robot/: the URDF, its meshes (coloured), the robotnode config"),
      h("li", {}, "cad_robot.json: the links, joints and masses (model-crafter's)")), h("div", { class: "vw-hint" }, "A folder model-crafter did not write is never touched."))]],
      ["build", "Engine · simplify", () => [grp("Options", row(h("label", { class: "k" }, "engine"), h("select", { onchange: (e) => { o.engine = e.target.value; } }, ...[["auto", "auto (own)"], ["own", "own (exact solids, seconds)"], ["solidcraft", "SolidCraft (exact solids, a minute)"]].map(([v, t]) => h("option", { value: v, selected: o.engine === v }, t)))),
      row(h("label", { class: "vw-switch" }, h("input", { type: "checkbox", checked: o.colors !== false, onchange: (e) => { o.colors = e.target.checked; } }), " colours in the URDF"))), simplifyOptions(o, false)]],
      ["sim", "Simulation", () => [driveOptions(o)]],
      r ? ["result", "Result", () => [r ? grp("Result", h("div", { class: r.validation.ok ? "mc-ok" : "mc-bad" }, r.validation.ok ? `✓ every check passed (${r.validation.checks.length}) · ${r.mass_kg} kg` : "✗ some checks failed: see Create URDF"),
      simplifyResult(r),
      r.drive ? h("div", { class: "vw-hint" }, `simulator ${r.drive.simulator} · drives ${r.drive.actuator} · control ${r.drive.control} · kp ${r.drive.kp.map((x) => fmt(x, 0)).join(", ")} · kd ${r.drive.kd.map((x) => fmt(x, 2)).join(", ")}`) : null,
      r.drive && r.drive.notes.length ? h("details", {}, h("summary", { class: "vw-hint" }, `${r.drive.notes.length} gains lowered for stability`), ...r.drive.notes.map((n) => h("div", { class: "vw-hint" }, n))) : null,
      r.studio ? [h("div", {}, `Written: ${r.studio.path}${r.studio.replaced ? " (replaced)" : ""}`), h("div", { class: "vw-hint" }, "open it in robot-studio: ", h("code", {}, r.studio.open))] : h("div", { class: "vw-hint" }, "(that export was not to the studio)")) : null]] : null,
    ]),
  ];
}

// ---- which parts collide: the robot definition's "collide" ({rest, parts: {id: how}}), for the asset and the URDF alike
const HOWS = [["fit", "As it fits", "boxes, a cylinder or convex pieces, whichever is the part"], ["box", "Box", "one box round it"], ["cylinder", "Cylinder", "one cylinder round it (a wheel, a roller)"],
  ["hull", "Hull", "one convex hull: its hollows closed"], ["none", "Only seen", "it is drawn, and passed through"],
  ["beam", "Sensor beam", "a slim part drawn where a photo-eye looks: not a shape, a beam that sees parcels"], ["curtain", "Light curtain", "slim parts that together are one laser banner's beams"]];
const howName = (v) => (HOWS.find((x) => x[0] === v) || [v, v === "convex" ? "Convex pieces" : v])[1];
const isRay = (v) => v === "beam" || v === "curtain";
async function collideAsk() {   // (what each part does now, the rule's too; an older server does not know)
  try { S.colMap = (await vw.api("/api/collide")).parts; S.colOld = false; } catch (e) { S.colMap = null; S.colOld = true; }
  if (S.dlg && (S.dlg.kind === "collide" || S.dlg.kind === "asset")) renderDialog();
}
async function collideSet(ids, how, rest) {   // how: null: back to the rule
  if (S.colMap === undefined) await collideAsk();
  if (S.colOld) { cue("This server is older than the page: start model-crafter again to choose what collides."); return; }
  const c = S.spec.collide = { ...(S.spec.collide || {}) }; c.parts = { ...(c.parts || {}) };
  for (const i of ids) { if (how) c.parts[i] = how; else delete c.parts[i]; }
  if (rest) c.rest = rest;
  await saveSpec(true);
  await collideAsk();
  cue(rest ? "Changed: what the parts without a choice of their own do." : `${ids.length} part${ids.length > 1 ? "s" : ""}: ${how ? howName(how) : "as the others"}.`);
}
function collideTint(on) {   // (the view coloured by it while the panel is open, then as it was)
  if (on && S.tint !== "collide") { S.tintWas = S.tint; S.tint = "collide"; view("tint", { mode: "collide" }); }
  else if (!on && S.tint === "collide") tintMode(S.tintWas === true ? "links" : S.tintWas || false);
}
function collideBody() {
  if (S.colOld) return [h("div", { class: "mc-bad" }, "This server is older than the page: start model-crafter again to choose what collides.")];
  if (!S.colMap) return [h("div", { class: "vw-hint" }, "looking…")];
  const c = S.spec.collide || {}, own = c.parts || {}, all = S.parts.map((p) => p.id), at = (i) => S.colMap[i];
  const hit = all.filter((i) => at(i) !== "none" && !isRay(at(i))), rays = all.filter((i) => isRay(at(i))), not = all.filter((i) => at(i) === "none");
  const same = S.sel.length && new Set(S.sel.map((i) => own[i] || "")).size === 1 ? own[S.sel[0]] || "" : null;
  const count = (rgb, ids, t) => row(h("span", { class: "sw", style: `background:rgb(${rgb}); cursor: default` }), h("span", { style: "flex: 1" }, `${ids.length} ${t}`),
    h("button", { class: "vw-btn small", disabled: !ids.length, onclick: () => select(ids) }, "Select"));
  const by = new Map(); for (const i of all) if (own[i]) by.set(own[i], [...(by.get(own[i]) || []), i]);
  return [
    grp("Now", count("235,125,40", hit, "collide"), count("188,194,204", not, "only seen"), rays.length ? count("215,35,45", rays, "sensor beams") : null),
    grp("The selected parts", h("div", { class: "dl-selbox" + (S.sel.length ? " live" : "") }, S.sel.length ? `${S.sel.length} selected` : "Select parts in the 3D view or the Assembly navigator"), S.sel.length ? selNames() : null,
      h("div", { class: "vw-row", style: "flex-wrap: wrap" }, ...HOWS.map(([v, l, t]) => h("button", { class: "vw-btn small" + (same === v ? " primary" : ""), "data-how": v, title: t, disabled: !S.sel.length, onclick: () => collideSet([...S.sel], v) }, l)),
        h("button", { class: "vw-btn small", title: "no choice of its own: what the others do", disabled: !S.sel.some((i) => own[i]), onclick: () => collideSet([...S.sel], null) }, "No choice"))),
    grp("All other parts", row(h("select", { id: "col-rest", style: "flex: 1; min-width: 0", onchange: (e) => collideSet([], null, e.target.value) },
        ...[["fit", "collide as they fit (not screws and tiny parts)"], ["convex", "collide in convex pieces"], ["none", "are only seen: only the chosen parts collide"]].map(([v, l]) => h("option", { value: v, selected: (c.rest || "fit") === v }, l)))),
      h("div", { class: "vw-hint" }, "For a machine: choose the belt, the pusher's plate, the wheels and the guides a parcel can touch, then \"are only seen\" here.")),
    by.size ? grp("Chosen", ...[...by].map(([v, ids]) => row(h("b", {}, howName(v)), h("span", { class: "vw-hint", style: "flex: 1; min-width: 0", title: ids.map((i) => label(S.byId.get(i))).join(", ") }, ids.slice(0, 6).map((i) => label(S.byId.get(i))).join(", ") + (ids.length > 6 ? ` +${ids.length - 6}` : "")),
      h("button", { class: "vw-btn small", onclick: () => select(ids) }, "Select"), h("button", { class: "vw-btn small", title: "no choice of their own", onclick: () => collideSet(ids, null) }, "×")))) : null,
    h("div", { class: "vw-hint" }, "Kept with the robot, for Export Asset and Create URDF. A URDF's shapes are always convex hulls: Box and Cylinder there mean only that the part collides."),
  ];
}

// the STEP as an asset of robotnode's world (asset.py): what it is, which way is up, what collides, where it goes
function assetAsk() {   // (asked once a place: whether it may be written, the libraries here)
  const a = S.asset, key = `${a.name}|${a.to}`;
  if (a.asked === key) return;
  a.asked = key;
  vw.api(`/api/asset?name=${encodeURIComponent(a.name)}&to=${encodeURIComponent(a.to)}`).then((r) => { if (S.asset !== a && S.asset.asked !== key) return; S.asset.at = r; if (S.dlg && S.dlg.kind === "asset") renderDialog(); }).catch((e) => cue(e.message || String(e)));
}
// its options: kept in the robot's file (robot.json "asset"), as the URDF builder's are
const ASSET_KEYS = ["name", "to", "up", "turn_deg", "origin", "detail", "category", "kind", "description", "joints", "parts"];
function assetOpts() {
  const kept = (S.spec && S.spec.asset) || {}, key = JSON.stringify(kept), was = S.asset || {};
  if (was.name != null && (S.assetKey === key || !Object.keys(kept).length)) return S.asset;   // (an older server keeps none: they stay in the page)
  S.assetKey = key; if (was.name == null) S.typeTo = false;   // ("another folder…" chosen, its path not typed yet: stays)
  return S.asset = { name: $("file").textContent.replace(/\.(step|stp)$/i, "").replace(/[^\w-]+/g, "_").slice(0, 50), to: "", up: "z", turn_deg: 0, origin: "floor", detail: "normal", category: "equipment", kind: "equipment",
    description: "", joints: false, parts: null, ...kept, job: was.job, at: was.at, asked: null };
}
function assetSet(o, now) {   // (changed: kept, with what else the file says of the asset)
  Object.assign(S.asset, o);
  const a = Object.fromEntries(ASSET_KEYS.map((k) => [k, S.asset[k]]).filter(([, v]) => v != null && v !== ""));
  S.spec.asset = { ...((S.spec.asset || {}).machine ? { machine: S.spec.asset.machine } : {}), ...a };
  S.assetKey = JSON.stringify(S.spec.asset);
  const saved = saveSpec(now); if (S.dlg) renderDialog();
  return saved;
}
function assetBody() {
  assetOpts();
  assetAsk();
  const a = S.asset, at = a.at || {}, j = a.job, r = j && j.state === "done" ? j.result : null, busy = j && j.state === "running", libs = at.libraries || [];
  const pick = (k, of, t) => h("select", { id: `as-${k}`, title: t, style: "flex: 1; min-width: 0", onchange: (e) => assetSet({ [k]: e.target.value }) }, ...of.map(([v, l]) => h("option", { value: v, selected: a[k] === v }, l)));
  const line = (l, ...c) => row(h("label", { class: "k" }, l), ...c), known = !S.typeTo && (a.to === "" || libs.includes(a.to)), some = Array.isArray(a.parts) && !a.joints;
  return [
    row(h("button", { class: "vw-btn primary", id: "as-make", disabled: busy || !at.ok || (some && !a.parts.length), onclick: async () => {
      if (!(await dkSync())) return;   // (what was changed in the editor's view first)
      const collision = (S.spec.collide || {}).rest || "fit", joints = !!S.asset.joints && S.spec.links.length > 1;
      const { name, to, up, origin, detail, category, kind, description, parts } = S.asset;
      await assetSet({}, true);   // (what it is made with is kept, the defaults as well)
      S.asset.job = { state: "running", log: "starting…" }; renderDialog();
      try { await api("/api/asset", { name, to, up, origin, collision, detail, category, kind, description, turn_deg: +S.asset.turn_deg || 0, joints, parts: joints ? null : parts }); }
      catch (e) { S.asset.job = { state: "failed", error: e.message || String(e) }; renderDialog(); }
    } }, "Create the asset")),
    busy ? h("div", { class: "dl-picking" }, `${j.elapsed ? `${fmt(j.elapsed, 0)} s · ` : ""}${j.log}`) : null,
    j && j.state === "failed" ? h("div", { class: "mc-bad" }, `✗ ${j.error}`) : null,
    r ? grp("Made", h("div", { class: r.warnings.length ? "mc-bad" : "mc-ok" }, r.warnings.length ? r.warnings.map((w) => h("div", {}, `⚠ ${w}`)) : r.left_out ? "✓ the chosen parts collide as they are seen" : "✓ what collides is what is seen"),
      h("div", { class: "vw-hint" }, `${r.size_m.map((v) => fmt(v, 3)).join(" × ")} m · ${r.parts} parts · seen: ${r.seen.faces} faces · collides: ${r.shapes} shapes (${Object.entries(r.how).map(([k, n]) => `${n} ${k}`).join(", ") || "none"})${r.small_left_out ? ` · ${r.small_left_out} small parts do not collide` : ""}${r.left_out ? ` · ${r.left_out} only seen, as chosen` : ""}${r.beams ? ` · ${r.beams} sensor beams` : ""}${r.joints ? ` · ${r.links} links, ${r.joints} moving joints` : ""}`),
      r.above ? h("div", { class: "vw-hint" }, `from above, 95 % of the points are within ${r.above.off_mm} mm`) : null,
      h("div", { class: "vw-hint" }, "written: ", h("code", {}, r.path)),
      h("div", { class: "vw-hint" }, r.library ? "In robot-studio: Layout, or Design → Assets (load the page again if it is open). In a project.yaml, under world.assets: " : "In a project.yaml, under world.assets: ", h("code", {}, `- ${r.use}`)),
      h("div", { class: "vw-hint" }, r.sensors ? `It has ${r.sensors} sensor${r.sensors > 1 ? "s" : ""}: ${r.beams ? "the beams drawn as parts, and any" : "those"} written by hand into asset.yaml, kept by the next export.` : "A sensor: a slim part drawn where it looks, chosen as Sensor beam in Collision Parts; or its beam written by hand into asset.yaml.")) : null,
    grp("What it is", line("name", h("input", { type: "text", id: "as-name", value: a.name, style: "flex: 1; min-width: 0", onchange: (e) => assetSet({ name: e.target.value.trim() }) })),
      line("use", pick("kind", [["equipment", "equipment"], ["work_table", "a table a robot can stand on"]])),
      line("group", pick("category", ["equipment", "device", "safety", "conveyor", "sensor"].map((c) => [c, c]), "where robot-studio lists it")),
      line("about", h("input", { type: "text", id: "as-description", value: a.description, placeholder: "a few words", style: "flex: 1; min-width: 0", onchange: (e) => assetSet({ description: e.target.value }) })),
      a.joints ? null : row(h("label", { class: "vw-switch", style: "flex: 1" }, h("input", { type: "checkbox", id: "as-some", checked: some, onchange: (e) => assetSet({ parts: e.target.checked ? [...S.sel] : null }) }),
        some ? (a.parts.length === 1 ? " only the part chosen" : ` only the ${a.parts.length} parts chosen`) : ` only the ${S.sel.length} selected part(s)`),
        some ? [h("button", { class: "vw-btn small", id: "as-show", disabled: !a.parts.length, onclick: () => select(a.parts) }, "Show"), h("button", { class: "vw-btn small", id: "as-take", title: "the parts selected now, in their place", disabled: !S.sel.length, onclick: () => assetSet({ parts: [...S.sel] }) }, `Take the ${S.sel.length} selected`)] : null),
      S.spec.links.length > 1 && S.colOld === false ? row(h("label", { class: "vw-switch", title: "a belt, a pusher, a lift: its moving parts move" }, h("input", { type: "checkbox", id: "as-joints", checked: !!a.joints, onchange: (e) => assetSet({ joints: e.target.checked }) }), ` a machine: with its ${S.spec.links.length} links and their joints`)) : null),
    grp("How it stands", line("up", pick("up", [["z", "the CAD's z"], ["y", "the CAD's y"], ["x", "the CAD's x"]])),
      line("turned", h("input", { type: "number", id: "as-turn", step: 90, value: a.turn_deg, style: "width: 80px", onchange: (e) => assetSet({ turn_deg: +e.target.value || 0 }) }), " ° about z"),
      line("origin", pick("origin", [["floor", "on the floor, under its middle"], ["cad", "the file's own"]]))),
    grp("Shapes", line("collides", h("span", { style: "flex: 1; min-width: 0" }, S.colMap ? `${Object.values(S.colMap).filter((v) => v !== "none" && !isRay(v)).length} of ${S.parts.length} parts` : S.colOld ? "every part, as it fits" : "…"),
        h("button", { class: "vw-btn small", id: "as-collide", disabled: !!S.colOld, onclick: () => document.querySelector('[data-cmd="collide"]').click() }, "Choose…")),
      line("seen", pick("detail", [["coarse", "coarse (8 k faces)"], ["normal", "normal (25 k faces)"], ["fine", "fine (60 k faces)"], ["full", "full (the CAD's mesh)"]]))),
    grp("Where", row(h("select", { id: "as-to", style: "flex: 1; min-width: 0", onchange: (e) => { S.typeTo = e.target.value === NEWF; if (S.typeTo) renderDialog(); else assetSet({ to: e.target.value }); } },
        h("option", { value: "", selected: a.to === "" }, "this model's folder (assets/)"), ...libs.map((d) => h("option", { value: d, selected: d === a.to }, `robotnode's library: ${d}`)), h("option", { value: NEWF, selected: !known }, "another folder…"))),
      known ? null : row(h("input", { type: "text", id: "as-path", value: a.to, placeholder: "/path/to/a project's assets", style: "flex: 1", onchange: (e) => { S.typeTo = false; assetSet({ to: e.target.value.trim() }); } })),
      h("div", { class: at.ok === false ? "mc-bad" : "vw-hint" }, at.ok === false ? at.why : at.path ? `${at.path}${at.exists ? " (written by model-crafter before: replaced, its sensors kept)" : " (new)"}` : "checking…"),
      h("div", { class: "vw-hint" }, "A maker's CAD may not be yours to pass on: see its licence before it goes into a repository."),
      S.colOld === false ? h("div", { class: "vw-hint" }, "These settings are kept with the robot (robot.json).") : null),
  ];
}

function editBody() {
  if (DK.on) return [dkBody(), editState(), diffGroup()];
  const r = S.report, why = scWhyNot(), off = !!why || !S.loaded || !!S.editing;
  return [grp("Here, in SolidCraft's editor", h("div", { class: "dl-selbox" + (S.sel.length ? " live" : "") }, S.sel.length ? `${S.sel.length} selected` : "Select the parts to edit in the Assembly navigator or the 3D view"), S.sel.length ? selNames() : null,
      row(h("button", { class: "vw-btn small primary", disabled: off || !S.sel.length, onclick: () => scOpen([...S.sel]) }, S.sel.length > 1 ? `Edit the ${S.sel.length} selected parts` : "Edit the selected part"), h("button", { class: "vw-btn small", disabled: off, onclick: () => scOpen(null) }, "Edit the whole STEP")),
      h("div", { class: "vw-hint" }, why || "The editor opens over this page. Save back to the robot: a new version opens here, the links kept; Undo Edit opens the one before. Selected parts open where they are in the assembly, without the rest, and only the ones you change are replaced: the quick way. The whole STEP takes minutes when it is big (26 MB in 8 parts: about 2; 35 MB in 326 parts: about 7).")),
    editState(),
    diffGroup(),
    r && !S.diff ? grp(`Opened ${r.file}`, h("div", {}, `${r.kept} of the robot's parts found again${r.split ? ` (${r.split} split into several solids)` : ""}${r.lost.length ? `, ${r.lost.length} not found (left out of their links):` : ": none lost."}`),
      r.lost.length ? h("div", { class: "vw-hint" }, r.lost.slice(0, 40).join(", ")) : null) : null,
    h("details", { open: !!why }, h("summary", {}, "By hand: another tab, or another CAD program"),
      h("ol", { class: "dl-steps" },
        h("li", {}, h("a", { class: "vw-btn small", href: "/api/step", download: "" }, "Download the STEP")),
        h("li", {}, h("button", { class: "vw-btn small", disabled: !S.scweb, onclick: () => window.open("/solidcraft/", "_blank") }, "Open SolidCraft"), " drag the STEP into it; edit; File → Export STEP."),
        h("li", {}, h("button", { class: "vw-btn small", onclick: () => $("upfile").click() }, "Load the edited STEP…"), " ", h("span", { class: "vw-hint", id: "upsay" }, S.upsay || ""))),
      h("div", { class: "vw-hint" }, "Or on this computer: a CAD program that saves over this file; model-crafter reads it again by itself."),
      h("code", { class: "dl-path" }, $("file").title || ""))];
}
function diffGroup() {   // what the last edit in SolidCraft made of the parts
  const d = S.diff; if (!d) return null;
  const list = (a) => a.slice(0, 30).join(", ") + (a.length > 30 ? ` and ${a.length - 30} more` : "");
  const lost = (S.report && S.report.lost) || [];
  return grp(`What the edit changed: ${d.file}`,
    d.changed.length ? h("table", { class: "vw-table" }, h("tr", {}, h("th", {}, "Part"), h("th", {}, "Volume, cm³"), h("th", {}, "Middle moved, mm")),
      ...d.changed.slice(0, 40).map((c) => h("tr", {}, h("td", {}, c.name), h("td", {}, `${fmt(c.from_cm3, 2)} → ${fmt(c.to_cm3, 2)}`), h("td", {}, c.moved_mm > 0.1 ? fmt(c.moved_mm, 1) : "–")))) : h("div", {}, "No part changed its volume or place."),
    d.changed.length > 40 ? h("div", { class: "vw-hint" }, `and ${d.changed.length - 40} more`) : null,
    d.added.length ? h("div", {}, `New, in no link yet: ${list(d.added)}`) : null,
    d.gone.length ? h("div", {}, `Gone: ${list(d.gone)}`) : null,
    lost.length ? h("div", { class: "mc-warn" }, `Left out of their links: ${list(lost)}`) : null,
    d.given.length ? h("div", { class: "mc-warn" }, `Mass or inertia given by hand, so it does not follow the new shape: ${list(d.given)}. Check it in the link.`) : null,
    h("div", { class: "vw-hint" }, `${d.same} parts unchanged (volumes within 0.05 %). Joints stay where they were: check them if a bore or a part was moved. If a part you did not touch is listed, SolidCraft wrote it differently: Undo Edit.`),
    row(h("button", { class: "vw-btn small", onclick: undoEdit }, "Undo Edit")));
}

// ---------------------------------------------------------------- SolidCraft's web editor over the page (docs/edit-in-place.md)
// It is served from this address, so the page answers what it asks the browser for: its file picker gets the open STEP, and the
// download link of its export comes here. Tried with its version 0.62, the view (dock.js) with 0.76.0.
const SC = {};
const wait = (ms) => new Promise((r) => setTimeout(r, ms));
function scWhyNot() {
  if (!S.scweb) return "SolidCraft's web editor is not installed here: python tools/get_solidcraft.py --web";
  if (!window.isSecureContext || !navigator.storage || !navigator.storage.getDirectory) return "The browser hands files to the editor only on a localhost or an https address. Here: by hand, below.";
  return "";
}
function scSay(text, busy) {
  $("scsay").textContent = text; $("sced").classList.toggle("busy", !!busy); $("scsave").disabled = !!busy || !SC.in;
}
// an editor in a frame, C (SC: over the page; DK in dock.js: the SolidCraft view): {run: counted up when it is closed, win, asked, handle, taking}
function scKey(key, code, ctrlKey, C = SC) {
  const F = C.win; F.focus();
  for (const t of ["keydown", "keyup"]) (F.document.activeElement || F.document).dispatchEvent(new F.KeyboardEvent(t, { key, code, ctrlKey: !!ctrlKey, bubbles: true, cancelable: true }));
}
const scRun = (cmd, args = {}, C = SC) => C.win.solidcraft.execute(cmd, args);
async function scUntil(what, test, seconds, C = SC) {
  const run = C.run, end = Date.now() + seconds * 1000;
  for (;;) {
    if (C.run !== run) throw new Error("closed");
    if (await test()) return;
    if (Date.now() > end) throw new Error(`${what} (${seconds} s)`);
    await wait(100);
  }
}
async function scForget() {   // the files handed to the editor before, and its "recent" entries of them, taken away: its start page draws a picture
  // of each recent design, and with the reBot's that was a page standing still for more than 40 s at every start but the first (0.76.0)
  const base = $("file").textContent.replace(/\.[^.]*$/, "").replace(/\.e\d+$/, "").replace(/[^\w\-.]/g, "_");
  let handed = []; try { handed = JSON.parse(localStorage.getItem("mc-handed")) || []; } catch (e) { /* none */ }
  const mine = (n) => handed.includes(n) || (n.startsWith(base) && /^(\.e\d+)?\.sc$/.test(n.slice(base.length)));   // (what a person saved there under another name stays)
  try {
    const dir = await navigator.storage.getDirectory(), names = [];
    for await (const [n, f] of dir.entries()) if (f.kind === "file" && mine(n)) names.push(n);
    for (const n of names) await dir.removeEntry(n).catch(() => {});
    const p = JSON.parse(localStorage.getItem("solidcraft.prefs") || "null");
    if (p && Array.isArray(p.recent)) {
      const gone = p.recent.filter((f) => mine(String(f).split("/").pop()));
      if (gone.length) { p.recent = p.recent.filter((f) => !gone.includes(f)); for (const f of gone) if (p.recent_opened_at) delete p.recent_opened_at[f]; localStorage.setItem("solidcraft.prefs", JSON.stringify(p)); }
    }
    localStorage.setItem("mc-handed", "[]");
  } catch (e) { /* no storage: nothing was left there */ }
}
async function scStart(frame, C) {   // the editor loaded into the frame, what it asks the browser for answered here
  await scForget();
  frame.src = "/solidcraft/";
  await scUntil("the editor did not load", () => frame.contentWindow.location.pathname === "/solidcraft/" && frame.contentDocument.head, 30, C);
  const F = C.win = frame.contentWindow;
  F.__mcPick = () => { C.asked = true; return C.handle; };
  F.eval("{ const own = window.showOpenFilePicker; window.showOpenFilePicker = async (o) => { const f = window.__mcPick(); return f ? [f] : own.call(window, o); }; }");   // (SolidCraft takes only the frame's own promise and list)
  const blobs = new F.Map(), url = F.URL.createObjectURL, click = F.HTMLElement.prototype.click;
  F.URL.createObjectURL = (b) => { const u = url.call(F.URL, b); if (C.taking) blobs.set(u, b); return u; };
  F.HTMLElement.prototype.click = function () {   // (only while scGrab waits: its own exports go to the downloads as ever)
    const b = C.taking && this.download && blobs.get(this.href);
    if (b) { const take = C.taking; C.taking = null; blobs.clear(); take(b); return; }
    click.call(this);
  };
  await scUntil("the editor did not start", () => F.solidcraft && !F.document.querySelector("#solidcraft_loading"), 120, C);
}
async function scHand(bytes, name, C) {   // a file into the browser's private storage: its handle, for the editor's Open
  const F = C.win, dir = await F.navigator.storage.getDirectory(), file = await dir.getFileHandle(name, { create: true }), w = await file.createWritable();
  await w.write(bytes); await w.close();
  try { localStorage.setItem("mc-handed", JSON.stringify([...new Set([...(JSON.parse(localStorage.getItem("mc-handed")) || []), name])])); } catch (e) { /* found by its name */ }
  return file;
}
async function scAsk(handle, C) {   // the editor made to ask for a file, and given that one
  C.handle = handle; C.asked = false;
  let last = 0;
  await scUntil("the editor did not ask for the file: keep this tab in front, close and try again", () => { if (!C.asked && Date.now() - last > 500) { last = Date.now(); scKey("o", "KeyO", true, C); } return C.asked; }, 40, C);
  C.handle = null;   // (from here its Open asks the person)
}
async function scGrab(cmd, args, C, seconds = 20) {   // a command that writes a file -> [its answer, the file]
  const got = new Promise((r) => { C.taking = r; });
  try {
    const res = await scRun(cmd, args, C), blob = await Promise.race([got, wait(seconds * 1000).then(() => null)]);
    if (!blob || (res && res.bytes && res.bytes !== blob.size)) throw new Error("the editor's file did not come through");
    return [res, blob];
  } finally { C.taking = null; }
}
async function scEscape(C) {   // (its Open dialog, then its start page closed)
  for (let i = 0; i < 6; i++) { scKey("Escape", "Escape", false, C); await wait(300); if (!(await scRun("document.list", {}, C)).start_page) break; }
}
async function scOpen(ids) {   // ids: these parts only; null: the whole file
  if ($("sced") || !S.loaded || scWhyNot()) return;
  const run = SC.run = (SC.run || 0) + 1, name = (ids ? "parts.step" : $("file").textContent).replace(/[^\w\-.]/g, "_"), at = "/upload/" + name;
  const what = ids ? `${ids.length === 1 ? label(S.byId.get(ids[0])) : `${ids.length} parts`} of ${$("file").textContent}` : $("file").textContent;
  Object.assign(SC, { ids, path: $("file").title, in: false, asked: false, taking: null, handle: null });
  const frame = h("iframe", { id: "scframe", title: "SolidCraft" });
  document.body.append(h("div", { id: "sced" }, h("div", { class: "sc-bar" }, h("b", { title: what }, what), h("span", { id: "scsay" }),
    h("button", { class: "vw-btn small primary", id: "scsave", disabled: true, onclick: scSave }, "Save back to the robot"), h("button", { class: "vw-btn small", onclick: scClose }, "Close")), frame));
  const ok = () => SC.run === run;
  const bytes = ids ? vw.api("/api/take_parts", { ids }).then((r) => new Blob([Uint8Array.from(atob(r.data), (c) => c.charCodeAt(0))]))
    : fetch("/api/step").then((r) => { if (!r.ok) throw new Error(`the STEP could not be read (${r.status})`); return r.blob(); });
  bytes.catch(() => {});   // (told below, when it is waited for)
  try {
    scSay("Starting the editor…", true);
    await scStart(frame, SC);
    const F = SC.win;
    scSay(ids ? "Taking the parts out of the STEP…" : "Handing it the STEP…", true);
    const step = await bytes;
    if (!ok()) return;
    const file = await scHand(step, name, SC);
    if (!ok()) return;
    scSay(`SolidCraft is reading the STEP (${fmt((await file.getFile()).size / 1e6)} MB). A big file takes minutes, and this page stands still meanwhile: leave it, also if the browser asks.`, true);
    await wait(150);   // (drawn before the page stands still)
    await scAsk(file, SC);
    const t0 = Date.now();
    for (;;) {   // (the picked file is there a moment after it was asked for)
      try { await scRun("file.insert_step", { path: at, body_names: "product" }); break; } catch (e) {
        if (!ok()) return;
        if (!/no such file/.test(String(e.message || e)) || Date.now() - t0 > 30000) throw e;
        await wait(300);
      }
    }
    if (!ok()) return;
    await scEscape(SC);
    await scRun("view.fit").catch(() => {});
    if (!ok()) return;
    SC.revision = (await F.solidcraft.inspect()).revision; SC.in = true;
    scSay(ids ? "Edit the shapes, then save them back. Keep the names of the components (…__p12): by them each part goes back to its place." : "Edit the shapes, then save them back. Keep the parts' names: the links find them by name.");
  } catch (e) { if (ok()) scSay(`Not opened: ${String(e.message || e).split("\n")[0]}`); }
}
async function scSave() {
  if (!SC.in || SC.saving) return;
  const run = SC.run; SC.saving = true;
  const file = SC.ids ? "parts.step" : $("file").textContent;
  try {
    scSay("SolidCraft is writing the STEP…", true);
    const [res, blob] = await scGrab("file.export_step", { path: "/downloads/" + file.replace(/[^\w\-.]/g, "_") }, SC);
    if (SC.run !== run) return;
    if (res && res.skipped && res.skipped.length && !confirm(`SolidCraft left ${res.skipped.length} bodies out of the STEP. Save it back without them?`)) { scSay("Not saved."); return; }
    const put = SC.ids ? new Promise((yes, no) => { SC.putBack = (d) => { if (d.state === "running") scSay(`Putting the parts back: ${d.log}`, true); else (d.state === "done" ? yes : no)(new Error(d.log)); }; }) : null;
    if (put) put.catch(() => {});
    S.awaitDiff = true;
    await sendChunks(new File([blob], file), { edited: true, path: SC.path, ...(SC.ids ? { ids: SC.ids } : {}) }, (pc) => scSay(`Saving it back: ${pc} %`, true));
    if (put) await put;   // (the editor stays open until the parts are in the assembly)
    scEnd(); cue("Opening the edited STEP…");
  } catch (e) { if (SC.run === run) scSay(`Not saved: ${String(e.message || e).split("\n")[0]}`); S.awaitDiff = false; } finally { SC.taking = null; SC.putBack = null; SC.saving = false; }
}
async function scClose() {
  if (SC.saving) return;
  if (SC.in) {
    const now = await Promise.race([SC.win.solidcraft.inspect().catch(() => null), wait(1500)]);
    if ((!now || now.revision !== SC.revision) && !confirm("Close the editor? What was changed there and not saved back is lost.")) return;
  }
  scEnd();
}
function scEnd() { SC.run++; SC.win = null; SC.in = false; SC.handle = null; const el = $("sced"); if (el) el.remove(); }

function openBody() {
  return [grp("A STEP on this computer", row(h("input", { type: "text", id: "openpath", placeholder: "/path/to/assembly.step", style: "flex: 1" }),
      h("button", { class: "vw-btn small", onclick: async () => { const path = $("openpath").value.trim(); if (path) await api("/api/open", { path }); } }, "Open"))),
    grp("A STEP from yours", row(h("button", { class: "vw-btn small primary", onclick: () => $("upfile").click() }, "Choose a file…"), h("span", { class: "vw-hint", id: "upsay" }, S.upsay || ""))),
    h("div", { class: "vw-hint" }, "The robot's links are carried over to the new file's parts (by name, volume and place).")];
}
const newSender = () => Math.random().toString(36).slice(2) + Date.now().toString(36);   // (one file being sent: two tabs' are never mixed)
async function sendChunks(file, more, tell) {   // -> the last answer
  const CH = 3 << 20, n = Math.max(1, Math.ceil(file.size / CH)), sender = newSender();
  let r = null;
  for (let k = 0; k < n; k++) {
    tell(Math.round((100 * k) / n));
    const bytes = new Uint8Array(await file.slice(k * CH, (k + 1) * CH).arrayBuffer());
    let bin = ""; for (let i = 0; i < bytes.length; i += 32768) bin += String.fromCharCode.apply(null, bytes.subarray(i, i + 32768));
    r = await api("/api/upload", { name: file.name, index: k, count: n, sender, data: btoa(bin), ...more });
  }
  return r;
}
async function uploadStep(file) {
  if (!file) return;
  const tell = (t) => { S.upsay = t; const el = $("upsay"); if (el) el.textContent = t; cue(t); };
  try {
    const r = await sendChunks(file, { keep: !!S.upKeep }, (pc) => tell(`sending ${file.name}: ${pc} %`));
    if (r.path && S.upKeep) { (S.fp || (S.fp = {}))[S.upKeep] = r.path; tell(`${file.name} kept: ready to ${S.upKeep}`); renderDialog(); }
  } catch (e) { tell(`not taken: ${e.message || e}`); }
  S.upKeep = null;
  $("upfile").value = "";
}

// ================================================================ assembly edits (on the server: a new STEP version, opened, the links carried over)
async function runEdit(ops, what) {
  if (S.editing) return;
  if (DK.dirty) { cue("Changes made in the editor's view are not in the robot yet: press Update the robot over that view first."); return; }
  S.editing = true; S.editSay = `${what}: starting…`; renderDialog(); cue(S.editSay);
  try { await api("/api/edit", { ops }); } catch (e) { S.editing = false; S.editSay = `not done: ${e.message || e}`; renderDialog(); }
}
const editState = () => (S.editSay ? h("div", { class: S.editing ? "dl-picking" : "dl-selbox live" }, S.editSay) : null);
const editReport = () => (S.report && S.report.kept != null && !S.editing ? grp(`Opened ${S.report.file}`, h("div", {}, `${S.report.kept} of the robot's parts carried over${S.report.lost.length ? `, ${S.report.lost.length} not found: ${S.report.lost.slice(0, 12).join(", ")}` : ", none lost"}.`)) : null);
function selNames() {
  const P = S.sel.map((i) => S.byId.get(i)).filter(Boolean);
  return h("div", { class: "vw-hint" }, P.slice(0, 10).map(label).join(", ") + (P.length > 10 ? ` and ${P.length - 10} more` : ""));
}
function adeleteBody() {
  const inLinks = S.sel.filter((i) => linkOf(i) >= 0).length;
  return [grp("Parts to delete", h("div", { class: "dl-selbox" + (S.sel.length ? " live" : "") }, S.sel.length ? `${S.sel.length} selected` : "Select parts in the Assembly navigator or the 3D view"),
      S.sel.length ? selNames() : null, inLinks ? h("div", { class: "vw-hint" }, `${inLinks} of them are in robot links: they leave their links.`) : null),
    row(h("button", { class: "vw-btn small danger", disabled: !S.sel.length || S.editing, onclick: () => runEdit([{ op: "delete", ids: S.sel }], `deleting ${S.sel.length} parts`) }, `Delete ${S.sel.length || ""} parts`)),
    h("div", { class: "vw-hint" }, "A sub-assembly whose parts are all selected goes as a whole. The STEP is written as a new version (steps/); Undo Edit opens the one before."),
    editState(), editReport()];
}
function amoveBody() {
  const o = S.mv || (S.mv = { t: [0, 0, 0], axis: "+z", deg: 0, point: [0, 0, 0], axisVec: [0, 0, 1] });
  const sel = new Set(S.sel);
  const near = S.axes.filter((a) => a.parts.some((i) => sel.has(i))).slice(0, 20);
  const num3 = (arr) => [0, 1, 2].map((i) => h("input", { type: "number", step: "any", value: arr[i], style: "width: 5.6em", title: "xyz"[i], onchange: (e) => { arr[i] = +e.target.value; } }));
  return [grp("Parts to move", h("div", { class: "dl-selbox" + (S.sel.length ? " live" : "") }, S.sel.length ? `${S.sel.length} selected` : "Select parts in the Assembly navigator or the 3D view"), S.sel.length ? selNames() : null),
    grp("Translate", row(h("label", { class: "k" }, "by mm"), ...num3(o.t))),
    grp("Rotate", row(h("label", { class: "k" }, "about"), h("select", { onchange: (e) => {
        const v = e.target.value;
        if (PRINCIPAL[v]) { o.axisVec = [...PRINCIPAL[v]]; o.axis = v; } else if (v !== "") { const a = S.axes[+v]; o.axisVec = [...a.axis]; o.point = [...a.origin_mm]; o.axis = v; }
        renderDialog();
      } }, ...Object.keys(PRINCIPAL).map((n) => h("option", { value: n, selected: o.axis === n }, `the ${n} direction`)),
        ...near.map((a) => h("option", { value: a.i, selected: String(o.axis) === String(a.i) }, `${axDia(a)} ${axDir(a)} (a bore of the selection)`)))),
      row(h("label", { class: "k" }, "through mm"), ...num3(o.point)),
      row(h("label", { class: "k" }, "angle °"), h("input", { type: "number", step: "any", value: o.deg, style: "width: 6em", onchange: (e) => { o.deg = +e.target.value; } })),
      h("div", { class: "vw-hint" }, "The rotation first, about the axis through the point, then the translation.")),
    row(h("button", { class: "vw-btn small primary", disabled: !S.sel.length || S.editing, onclick: () => runEdit([{ op: "move", ids: S.sel, translate: o.t, rotate: { axis: o.axisVec, point: o.point, deg: o.deg } }], `moving ${S.sel.length} parts`) }, "Move")),
    editState(), editReport()];
}
function fileOrPath(key) {
  const o = S.fp || (S.fp = {});
  return [row(h("button", { class: "vw-btn small", onclick: () => { S.upKeep = key; $("upfile").click(); } }, "A STEP from your computer…"), h("span", { class: "vw-hint" }, o[key] ? o[key].split("/").pop() : "")),
    row(h("input", { type: "text", placeholder: "or its path on this computer", value: o[key] || "", style: "flex: 1", onchange: (e) => { o[key] = e.target.value.trim(); renderDialog(); } }))];
}
function areplaceBody() {
  const p = S.sel.length === 1 ? S.byId.get(S.sel[0]) : null, f = (S.fp || {}).replace;
  return [grp("Part to replace", h("div", { class: "dl-selbox" + (p ? " live" : "") }, p ? `${label(p)} (${fmt(p.vol_cm3)} cm³)` : "Select exactly one part")),
    grp("Its new shape", ...fileOrPath("replace")),
    row(h("button", { class: "vw-btn small primary", disabled: !p || !f || S.editing, onclick: () => runEdit([{ op: "replace", id: p.id, step: f }], `replacing ${label(p)}`) }, "Replace")),
    h("div", { class: "vw-hint" }, "It keeps the part's place in the assembly; the robot's link loses it (the new shape is another part): add it back in the link."),
    editState(), editReport()];
}
function ainsertBody() {
  const o = S.ins || (S.ins = { t: [0, 0, 0] }), f = (S.fp || {}).insert;
  return [grp("The STEP", ...fileOrPath("insert")),
    grp("Where", row(h("label", { class: "k" }, "at mm"), ...[0, 1, 2].map((i) => h("input", { type: "number", step: "any", value: o.t[i], style: "width: 5.6em", onchange: (e) => { o.t[i] = +e.target.value; } })))),
    row(h("button", { class: "vw-btn small primary", disabled: !f || S.editing, onclick: () => runEdit([{ op: "insert", step: f, translate: o.t }], "inserting") }, "Insert")),
    editState(), editReport()];
}
async function freeDisk() {   // the undone edits' files
  const r = await api("/api/leftovers");
  if (!r.mb) { cue("Nothing to remove: every version kept is the open one or in Undo Edit's list."); return; }
  if (!confirm(`Remove the files of ${r.files.length} undone edit${r.files.length === 1 ? "" : "s"} (${r.mb} MB)?\n${r.files.slice(0, 12).join("\n")}${r.files.length > 12 ? "\n…" : ""}\n\nThis cannot be undone. The open version and those Undo Edit goes back to stay.`)) return;
  await api("/api/leftovers", {}); cue(`${r.mb} MB freed.`);
}
async function undoEdit() {
  const r = await api("/api/edits"); const last = (r.edits || []).slice(-1)[0];
  if (!last) { cue("No edit to undo."); return; }
  if (!confirm(`Undo the last edit (${last.summary || "an edit"}, ${last.time})? The version before it opens, with the robot as it was.`)) return;
  if (DK.dirty && !confirm(`Undo the last edit? What was changed in the ${dkName()} view since then is lost.`)) return;
  await api("/api/edit_undo", {}); cue("Opening the version before the edit…");
}

// ================================================================ the joint simulator (server: sim.py; kinematics and gravity loads, 50 Hz)
async function sim(op, extra = {}) {
  try { S.sim = await vw.api("/api/sim", { op, ...extra }); } catch (e) { cue(String(e.message || e)); return; }
  simLive(true);
}
function simSend(name, v) {   // (the newest target once the last one is taken)
  (S.simWant || (S.simWant = {}))[name] = v;
  if (S.simBusy) return;
  S.simBusy = true;
  (async () => { while (S.simWant && Object.keys(S.simWant).length) { const t = S.simWant; S.simWant = {}; try { await vw.api("/api/sim", { op: "target", targets: t }); } catch (e) { cue(String(e.message || e)); } } S.simBusy = false; })();   // (the positions come by the live events: a reply can be older)
}
const jfmt = (j, v) => (v == null ? "–" : `${fmt(v, j.unit === "mm" ? 1 : 1)}${j.unit === "mm" ? " mm" : "°"}`);
function jointRow(j) {   // one joint: its name, a slider and a number for its target, where it is, its load against its effort
  const lo = j.lo == null ? -180 : j.lo, hi = j.hi == null ? 180 : j.hi, k = S.spec.links.findIndex((L) => L.name === j.link);
  const send = (v) => simSend(j.name, +v), off = !!j.follows;   // (one that mimics another moves with it)
  return h("div", { class: "jp-row", title: `${j.name} moves ${j.link}: ${jfmt(j, lo)} to ${jfmt(j, hi)}` },
    h("span", { class: "jn", style: `--c:${rgb(k)}`, onclick: () => goLink(k), title: `its link in the Robot navigator${off ? ` · follows ${j.follows}` : ""}` }, j.name),
    h("input", { type: "range", min: lo, max: hi, step: (hi - lo) / 1000 || 0.1, value: j.target, "data-jr": j.name, disabled: off,
      oninput: (e) => { S.dragging = j.name; if (S.follow !== false) send(e.target.value); const n = document.querySelector(`[data-jn="${j.name}"]`); if (n) n.value = (+e.target.value).toFixed(1); },
      onchange: (e) => { S.dragging = null; send(e.target.value); } }),
    h("input", { type: "number", step: j.unit === "mm" ? "1" : "5", min: lo, max: hi, value: (+j.target).toFixed(1), "data-jn": j.name, disabled: off, title: off ? `follows ${j.follows}` : `target (${j.unit})`, onchange: (e) => send(e.target.value) }),
    h("span", { class: "jq", "data-jq": j.name, title: "where it is now" }, jfmt(j, j.q)),
    loadView(h("div", { class: "jp-load", "data-jl": j.name }, h("span", {}, "load"), h("span", { class: "lb" }, h("span", {})), h("span", { class: "lt" }, "")), j));
}
function loadView(el, j) {   // a joint's load bar: its gravity load against its effort
  const pc = j.load_pct, u = j.type === "prismatic" ? "N" : "N·m";
  el.className = "jp-load" + (pc == null ? "" : pc > 100 ? " over" : pc > 70 ? " hot" : "");
  el.querySelector(".lb span").style.width = `${Math.min(100, pc || 0)}%`;
  el.querySelector(".lt").textContent = pc == null ? `${fmt(Math.abs(j.load), 2)} ${u} (no effort set)` : `${fmt(Math.abs(j.load), 2)} / ${j.effort} ${u} · ${fmt(pc, 0)} %${pc > 100 ? " overloaded" : ""}`;
  el.title = "the torque (force) the joint needs to hold its links still against gravity, against its effort limit";
  return el;
}
function simLive(force) {   // the live values without drawing the controls again (a slider being dragged keeps its place)
  const st = S.sim; if (!st) return;
  const running = st.running && st.joints.some((j) => Math.abs(j.q) > 1e-6 || Math.abs(j.target) > 1e-6) || (st.running && st.mode !== "idle");
  $("simbar").hidden = !running || (S.dlg && S.dlg.kind === "joints");
  $("simsay").textContent = st.mode === "sweep" ? `Sweeping the joints (${st.queue} steps left)` : st.overloaded.length ? `⚠ ${st.overloaded.join(", ")} overloaded` : st.moving ? "Joints moving" : "Joints moved";
  for (const j of st.joints) {
    for (const el of document.querySelectorAll(`[data-jq="${j.name}"]`)) el.textContent = jfmt(j, j.q);
    if (S.dragging !== j.name) {
      for (const el of document.querySelectorAll(`[data-jr="${j.name}"]`)) if (document.activeElement !== el) el.value = j.target;
      for (const el of document.querySelectorAll(`[data-jn="${j.name}"]`)) if (document.activeElement !== el) el.value = (+j.target).toFixed(1);
    }
    for (const el of document.querySelectorAll(`[data-jl="${j.name}"]`)) loadView(el, j);
  }
  const sig = st.joints.map((j) => j.name + j.lo + j.hi).join("|");
  if (S.dlg && S.dlg.kind === "joints" && (force || sig !== S.simSig) && !S.dragging) { S.simSig = sig; renderDialog(); }
  const mark = $("simstate"); if (mark) mark.textContent = `${st.running ? (st.moving ? "moving" : "holding") : "stopped"} · ${st.mode}${st.queue ? ` (${st.queue} left)` : ""}`;
}
function jointsBody() {
  const st = S.sim;
  if (!st) return [h("div", { class: "vw-hint" }, "starting…")];
  if (!st.joints.length) return [h("div", { class: "vw-hint" }, "No moving joints yet: Robot → Links from Sub-assemblies, then Joints from Axes.")];
  return [grp("Joints", h("div", { class: "vw-hint", id: "simstate" }, ""), ...st.joints.map(jointRow),
      row(h("label", { class: "vw-switch", title: "the joint follows the slider as it is dragged (off: it moves when the slider is let go)" }, h("input", { type: "checkbox", checked: S.follow !== false, onchange: (e) => { S.follow = e.target.checked; } }), " follow the slider"))),
    grp("Motion", row(h("button", { class: "vw-btn small", onclick: () => sim("home") }, "Home"), h("button", { class: "vw-btn small", onclick: () => sim("sweep") }, "Sweep"),
        h("button", { class: "vw-btn small", onclick: () => sim("random") }, "Random"), h("button", { class: "vw-btn small", onclick: () => sim("halt") }, "Stop"),
        h("button", { class: "vw-btn small", title: "stop, and the parts back as built", onclick: () => sim("off") }, "As built")),
      row(h("label", { class: "k" }, "speed"), h("input", { type: "range", min: "0.1", max: "3", step: "0.1", value: st.speed, style: "flex: 1", oninput: (e) => { $("simspd").textContent = `× ${(+e.target.value).toFixed(1)}`; }, onchange: (e) => sim("speed", { speed: +e.target.value }) }),
        h("span", { class: "vw-hint", id: "simspd" }, `× ${(+st.speed).toFixed(1)}`)),
      st.overloaded.length ? h("div", { class: "mc-bad" }, `⚠ ${st.overloaded.join(", ")}: the gravity load is above the effort limit here (raise the effort, or lighten the links)`) : null),
    h("div", { class: "vw-hint" }, "A light simulator: each joint at its speed (the joint's velocity) with a smooth start and stop, in its limits; the parts move with their links; the load is what holds the links against gravity (masses from the meshes and materials). No dynamics, no contacts: for those, Create URDF and robot-studio (MuJoCo, Steel, Isaac Sim).")];
}

// ================================================================ the shell
const ICONS = {
  check: "M4 12l5 5L20 6", explode: "M12 3v5M12 16v5M3 12h5M16 12h5M9 9h6v6H9z", axis: "M3 21 21 3M8 12a4 4 0 1 0 8 0 4 4 0 0 0-8 0", measure: "M3 17 17 3l4 4L7 21zM7 13l2 2M10 10l2 2M13 7l2 2",
  mass: "M7 8h10l3 12H4zM9 8a3 3 0 1 1 6 0", links: "M4 18h5v-5H4zM15 11h5V6h-5zM9 15l6-6", joint: "M12 9a3 3 0 1 0 0 6 3 3 0 0 0 0-6M12 3v6M12 15v6M5 19l4-4",
  add: "M12 4v16M4 12h16", colour: "M12 3a9 9 0 1 0 0 18c1 0 2-1 1-2s0-2 1-2h3a4 4 0 0 0 4-4c0-5-4-10-9-10", arrow: "M4 20 18 6M18 6h-6M18 6v6",
  urdf: "M5 3h10l4 4v14H5zM8 12h8M8 16h8M8 8h4", edit: "M4 20h4L20 8l-4-4L4 16zM14 6l4 4", open: "M3 7h6l2 2h10v11H3z",
  trash: "M4 7h16M9 7V4h6v3M6 7l1 13h10l1-13M10 11v6M14 11v6", move: "M12 3v18M3 12h18M12 3l-3 3M12 3l3 3M12 21l-3-3M12 21l3-3M3 12l3-3M3 12l3 3M21 12l-3-3M21 12l-3 3",
  swap: "M4 8h13l-3-3M20 16H7l3 3", insert: "M12 4v12M6 10l6 6 6-6M4 20h16", undo: "M9 14 4 9l5-5M4 9h10a6 6 0 0 1 0 12h-3",
};
function icon(name) {
  const svg = document.createElementNS("http://www.w3.org/2000/svg", "svg"), p = document.createElementNS("http://www.w3.org/2000/svg", "path");
  svg.setAttribute("viewBox", "0 0 24 24"); svg.setAttribute("fill", "none"); svg.setAttribute("stroke", "#9cc7f5"); svg.setAttribute("stroke-width", "1.6");
  svg.setAttribute("stroke-linecap", "round"); svg.setAttribute("stroke-linejoin", "round"); p.setAttribute("d", ICONS[name] || ICONS.add); svg.append(p); return svg;
}
const VIEWNAME = { front: "Front", back: "Back", left: "Left", right: "Right", top: "Top", bottom: "Bottom", iso: "Iso", iso2: "Iso ↙" };
function orient(name) {
  cam("orient", { name, on: $("viewsel").checked && S.sel.length ? "sel" : "shown" });
  $("viewname").textContent = VIEWNAME[name] || name;
  for (const b of document.querySelectorAll("#viewmenu [data-view]")) b.classList.toggle("on", b.dataset.view === name);
}
function tintMode(m) {
  S.tint = m;
  document.querySelector('[data-cmd="colourlinks"]').classList.toggle("on", m === "links");
  document.querySelector('[data-cmd="colourparts"]').classList.toggle("on", m === "colors");
  view("tint", { mode: m || "off" });
  cue(m === "colors" ? "The parts in their own colours, as the URDF will have them (the faces' own colours from the STEP are in the URDF, not drawn here)." : m === "links" ? "Each link's parts in its colour." : "Colours by kind.");
}
function shell() {
  const app = document.getElementById("vw-app");   // the ribbon over the whole width, the cue line under everything
  document.body.classList.add("mc-shell");
  document.body.insertBefore($("ribbon"), app);
  document.body.insertBefore($("flow"), app);
  document.body.append($("cue"));
  const hud = $("hud"), viewEl = document.getElementById("vw-view");
  viewEl.append(hud); hud.hidden = false;
  new ResizeObserver(() => viewEl.style.setProperty("--hud-h", `${hud.offsetHeight}px`)).observe(hud);   // (a narrow view: the toolbar in rows, the bars under it lower)
  for (const b of document.querySelectorAll(".rb-big[data-icon]")) b.prepend(icon(b.dataset.icon));
  const rbTab = (t) => {
    for (const b of document.querySelectorAll("#rbtabs button")) b.classList.toggle("on", b.dataset.rb === t);
    for (const r of document.querySelectorAll("[data-row]")) r.hidden = r.dataset.row !== t;
    localStorage.setItem("mc-rb", t);
  };
  for (const b of document.querySelectorAll("#rbtabs button")) b.addEventListener("click", () => rbTab(b.dataset.rb));
  rbTab(localStorage.getItem("mc-rb") || "assembly");
  const cmd = {
    config: () => { S.configs = null; openDialog("config"); }, open: () => openDialog("open"), edit: () => openDialog("edit"), explode: () => { dkLeave("The exploded view is"); openDialog("explode"); },
    fromsubs: linksFromSubs, autojoints: jointsFromAxes, newlink: () => newLink(S.sel),
    editlink: () => openDialog("link", S.openLink), editjoint: () => openDialog("joint", S.openLink),
    axpick: () => axPickOn(!S.axPick),
    joints: () => openDialog("joints"), simhome: () => sim("home"), simsweep: () => sim("sweep"), simrandom: () => sim("random"), simoff: () => sim("off"),
    colourlinks: () => dkLeave("The links' colours are shown") || tintMode(S.tint === "links" || S.tint === true ? false : "links"),
    colourparts: () => dkLeave("The part colours are shown") || tintMode(S.tint === "colors" ? false : "colors"),
    studio: () => openDialog("studio"), asset: () => openDialog("asset"), collide: () => dkLeave("The collision parts are shown") || openDialog("collide"),
    arrows: () => { const o = ["auto", "all", "open", "off"]; S.arrows = o[(o.indexOf(S.arrows) + 1) % 4]; arrowsSync(); cue(`Joint arrows: ${{ auto: "as the step needs (the open joint while editing, every joint otherwise)", open: "the open joint", all: "every joint", off: "none" }[S.arrows]}.`); },
    measure: () => openDialog("measure"), mass: () => openDialog("mass"), review: () => openReview(),
    tempaxes: () => { dkLeave("Axes are drawn"); S.axAll = !S.axAll; document.querySelector('[data-cmd="tempaxes"]').classList.toggle("on", S.axAll); axLines(); },
    urdf: () => openDialog("urdf"),
    adelete: () => openDialog("adelete"), amove: () => openDialog("amove"), areplace: () => openDialog("areplace"), ainsert: () => openDialog("ainsert"), aundo: undoEdit, afree: freeDisk,
  };
  for (const b of document.querySelectorAll(".rb-big[data-cmd]")) b.addEventListener("click", () => { const f = cmd[b.dataset.cmd]; if (f) f(); });
  for (const b of document.querySelectorAll("#navbar [data-nav]")) b.addEventListener("click", () => nav(b.dataset.nav));
  viewEl.append($("isobar"), $("exbar"), $("pickbar"), $("simbar"));
  dkShell(viewEl);
  for (const b of hud.querySelectorAll("[data-hud]")) b.addEventListener("click", () => {
    const v = b.dataset.hud;
    if (v === "axes") { S.axForce = !S.axForce; b.classList.toggle("on", S.axForce); viewRules(); cue(S.axForce ? "Detected axes: shown everywhere." : "Detected axes: while exploring the assembly or editing a link, a joint."); return; }
    if (v === "frames") { const o = ["all", "open", "off"]; S.frames = o[(o.indexOf(S.frames || "all") + 1) % 3]; b.classList.toggle("on", S.frames !== "off"); b.textContent = `⊥ Frames${S.frames === "open" ? ": open" : S.frames === "off" ? ": off" : ""}`; arrowsSync(); cue(`Link frames: ${{ all: "every link's", open: "the open link's", off: "none" }[S.frames]}.`); return; }
    if (v === "hide") S.sel.length ? hide(S.sel) : cue("Select parts to hide.");
    else if (v === "showall") showAll(); else if (v === "isolate") toggleIsolate();
    else if (v === "explode") S.dlg && S.dlg.kind === "explode" ? closeDialog(true) : openDialog("explode");
  });
  for (const b of hud.querySelectorAll("[data-cam]")) b.addEventListener("click", () => {
    const v = b.dataset.cam;
    if (v === "fit") cam("fit"); else if (v === "sel") S.sel.length ? cam("fit", { on: "sel" }) : cue("Select parts to zoom to.");
    else cam("zoom", { factor: v === "zin" ? 0.75 : 1.33 });
  });
  const menu = $("viewmenu");
  $("viewbtn").addEventListener("click", (e) => { e.stopPropagation(); menu.hidden = !menu.hidden; });
  document.addEventListener("click", (e) => { if (!e.target.closest(".hud-dd")) menu.hidden = true; });
  for (const b of menu.querySelectorAll("[data-view]")) b.addEventListener("click", () => { orient(b.dataset.view); menu.hidden = true; });
  for (const b of menu.querySelectorAll("[data-turn]")) b.addEventListener("click", () => (b.dataset.turn === "roll" ? cam("roll", { deg: 90 }) : cam("turn", { dir: b.dataset.turn, deg: 90 })));
  $("isoexit").addEventListener("click", exitIsolate);
  $("excollapse").addEventListener("click", () => exAnimate(0));
  $("exquick").addEventListener("input", (e) => explodeTo(e.target.value));
  $("exquick").addEventListener("change", () => S.exFit !== false && explodeTo(S.exA, S.exP, true));
  const sp = document.getElementById("vw-splitter"), body = document.body;   // (the panel is on the left: the shell's own drag assumes the right)
  if (sp) sp.addEventListener("pointerdown", (e) => {
    e.stopImmediatePropagation();
    sp.setPointerCapture(e.pointerId); sp.classList.add("drag"); body.classList.add("vw-dragging");
    const move = (m) => body.style.setProperty("--vw-panel", Math.max(300, Math.min(window.innerWidth - 220, DK.on ? window.innerWidth - m.clientX : m.clientX)) + "px");   // (beside SolidCraft the panel is on the right)
    const up = () => { sp.removeEventListener("pointermove", move); sp.removeEventListener("pointerup", up); sp.classList.remove("drag"); body.classList.remove("vw-dragging");
      localStorage.setItem(DK.on ? "mc-side-width" : "vw-panel-width", parseInt(getComputedStyle(body).getPropertyValue("--vw-panel"))); };
    sp.addEventListener("pointermove", move); sp.addEventListener("pointerup", up);
  }, true);
}

document.addEventListener("DOMContentLoaded", () => {
  shell();
  $("see").addEventListener("change", (e) => view("see", { on: e.target.checked }));
  $("search").addEventListener("input", (e) => { S.q = e.target.value.trim().toLowerCase(); renderTree(); });
  $("kindfilter").addEventListener("change", (e) => { S.kind = e.target.value; renderTree(); });
  $("expand").addEventListener("click", () => { const walk = (n) => { for (const c of n.kids.values()) { S.open.add(c.key); walk(c); } }; walk(S.root); renderTree(); });
  $("collapse").addEventListener("click", () => { S.open = new Set(openKeys()); renderTree(); });
  for (const id of ["mind", "axsmall"]) $(id).addEventListener("change", loadAxes);
  $("axshared").addEventListener("change", () => { axIndex(); renderTree(); if (S.axPick) api("/api/axis_pick", { on: true, shared: $("axshared").checked }); });
  $("axtree").addEventListener("change", renderTree);
  $("upfile").addEventListener("change", (e) => uploadStep(e.target.files[0]));
  vw.on("status", (d) => say(d.text, d.loaded ? "ok" : ""));
  vw.on("reloading", (d) => { S.loaded = false; say(`opening ${d.file}…`); cue(`Opening ${d.file}: reading it (a new file: some seconds, a minute or more for a big one).`); });
  vw.on("loaded", async (d) => { S.upsay = ""; S.urdfOpts = null; S.studioFolder = null; S.toStudio = null; S.asset = null; S.refCmp = null; if (d.report) S.report = { ...d.report, file: d.file }; const edited = S.robotSaid && S.robotSaid.length; await load();
    if (S.dlg && S.dlg.snap) S.dlg.snap = JSON.stringify(S.spec);   // (the parts are numbered anew: Cancel goes back to this)
    dkLoaded(d);
    if (d.failed) { S.awaitDiff = false; cue(d.failed); return; }
    if (d.diff && S.awaitDiff) { S.awaitDiff = false; S.editSay = null; openDialog("edit"); cue(`Opened ${d.file}: ${d.diff.changed.length} parts changed, ${d.diff.added.length} new, ${d.diff.gone.length} gone.`); return; }
    if (d.report && S.dlg) renderDialog(); else if (d.report && !edited) cue(`Opened ${d.file}: ${d.report.kept} of the robot's parts carried over, ${d.report.lost.length} not found.`); });
  vw.on("edit", (d) => { if (SC.putBack) SC.putBack(d); dkEdit(d); S.editSay = d.log; S.editing = d.state === "running"; if (d.robot) S.robotSaid = d.robot; cue(d.log); if (S.dlg) renderDialog(); });
  vw.on("view", (d) => { const was = S.sel.join(","); viewSync(d); if (S.sel.join(",") !== was) { renderAll(); if (S.sel.length === 1) reveal(S.sel[0]); } });
  vw.on("spec", robotChanged);
  vw.on("axis_picked", axisPicked);
  vw.on("colors", () => loadColours());
  vw.on("sim", (d) => { const was = S.sim && S.sim.running; S.sim = d; simLive(); dkMove(); if (S.nav === "robot" && !S.dragging && was !== d.running) renderLinkCard(); });
  $("simpanel").addEventListener("click", () => openDialog("joints"));
  $("simhome").addEventListener("click", () => sim("home"));
  $("simoff").addEventListener("click", () => sim("off"));
  $("pickdone").addEventListener("click", () => axPickOn(false));
  vw.on("picked", (d) => {
    const L = S.spec.links[d.link]; if (!L) return;
    if (d.joint) L.joint = d.joint;
    if (d.rev && !saveT && !S.flight) S.rev = d.rev;
    const inf = d.info || {};
    S.pickSay = inf.kind === "cylinder" ? `picked: a bore or shaft Ø ${fmt(inf.radius_mm * 2)} mm, ${inf.faces} face${inf.faces > 1 ? "s" : ""}` : inf.kind === "plane" ? `picked: a flat flange (${inf.faces} face${inf.faces > 1 ? "s" : ""})` : "no bore, shaft or flange in these faces: click others";
    cue(S.pickSay); renderRobotNav(); if (S.dlg) renderDialog();
  });
  vw.on("asset", (d) => { S.asset = { ...(S.asset || {}), job: d }; if (d.state === "done") S.asset.asked = null; if (S.dlg && S.dlg.kind === "asset") renderDialog(); });
  vw.on("job", (d) => { S.job = d; if (d.state === "done") { S.jobSig = S.exportSig || specSig(); if (d.result.studio) S.studioChk = null; } renderFlow(); if (S.dlg && (S.dlg.kind === "urdf" || S.dlg.kind === "studio")) renderDialog(); if (d.state !== "running") cue(d.state === "done" ? (d.result.validation.ok ? "The URDF passed every check: the robot folder is written." : "Some checks failed: see Create URDF.") : `Export failed: ${d.error}`); });
  document.addEventListener("keydown", (e) => {
    const t = e.target; if (t && (t.isContentEditable || /^(INPUT|SELECT|TEXTAREA)$/.test(t.tagName)) || e.altKey || !S.loaded) return;
    const k = e.key.toLowerCase();
    if (k === "escape") { closeMenu(); $("viewmenu").hidden = true; if (S.mode && S.mode.startsWith("jax")) pickFaces(null); else if (S.axPick && !(S.dlg && S.dlg.kind === "joint")) axPickOn(false); else if (S.dlg) closeDialog(false); else if (S.sel.length) select([]); else if (S.isolated) exitIsolate(); return; }
    if (k === "enter" && S.dlg) { e.preventDefault(); closeDialog(true); return; }
    if (e.ctrlKey || e.metaKey) { if (k === "a" && t.closest && t.closest("#tree")) { e.preventDefault(); select(S.parts.filter(visible).map((p) => p.id)); } return; }
    if (k === "h" && e.shiftKey) { e.preventDefault(); showAll(); } else if (k === "h" && S.sel.length) { e.preventDefault(); hide(S.sel); }
    else if (k === "i") { e.preventDefault(); toggleIsolate(); } else if (k === "f") { e.preventDefault(); cam("fit"); }
    else if (k === "z" && S.sel.length) { e.preventDefault(); cam("fit", { on: "sel" }); }
    else if (k === "+" || k === "=") { e.preventDefault(); cam("zoom", { factor: 0.75 }); } else if (k === "-") { e.preventDefault(); cam("zoom", { factor: 1.33 }); }
    else if (k === " ") { e.preventDefault(); $("viewmenu").hidden = !$("viewmenu").hidden; }
    else if (k === "e") { e.preventDefault(); openDialog("explode"); }
    else if (/^[1-7]$/.test(k)) { e.preventDefault(); orient(["front", "back", "left", "right", "top", "bottom", "iso"][+k - 1]); }
    else if (k.startsWith("arrow")) { e.preventDefault(); cam("turn", { dir: k.slice(5), deg: e.shiftKey ? 90 : 15 }); }
  });
  load();
});
