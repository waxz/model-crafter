// model-crafter's page, laid out as SolidWorks and NX are:
//   ribbon (commands by task) · navigators on the left (Assembly: the parts; Robot: links and joints in their chain; Axes: the
//   detected bores and shafts) · the active command's dialog above them (OK, Apply, Cancel: Cancel undoes it) · the 3D view with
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

const S = { axMode: "sel", parts: [], byId: new Map(), spec: null, mats: {}, sel: [], shown: [], mode: null, open: new Set(), q: "", kind: "all", last: null, flat: [],
  axes: [], axActive: [], axAll: false, openLink: 1, loaded: false, nav: "assembly", dlg: null, job: null, skipSmall: true };

async function api(path, body) {
  try { return await vw.api(path, body); } catch (e) { say(String(e.message || e), "bad"); cue(String(e.message || e)); throw e; }
}
function say(t, cls) { const s = $("status"); s.textContent = t; s.className = "vw-pill " + (cls || ""); }
function cue(t) { $("cueline").textContent = t; }

// ================================================================ loading
async function load() {
  const st = await vw.api("/api/state");
  $("file").textContent = st.file; $("file").title = st.path;
  S.mats = st.materials; S.spec = st.spec; S.openLink = st.open_link || 1; S.solidcraft = st.solidcraft; S.scweb = st.solidcraft_web;
  S.tint = st.tint; S.arrows = st.arrows || "open";
  say(st.status, st.loaded ? "ok" : "");
  if (!st.loaded) return;
  S.loaded = true; S.root = null; S.axSig = null;
  S.parts = st.parts; S.byId = new Map(S.parts.map((p) => [p.id, p]));
  number(); S.depth = sharedDepth(); viewSync(st.view);
  $("st-parts").textContent = `${S.parts.length} parts`;
  for (const key of openKeys()) S.open.add(key);
  if (st.report) S.report = { ...st.report, file: st.file };
  if (st.job && (st.job.state === "done" || st.job.state === "failed")) S.job = st.job;
  if (S.job && S.job.state === "done" && !S.jobSig) S.jobSig = specSig();   // (an export from before this page: taken as current)
  vw.api("/api/edits").then((r) => { S.nedits = (r.edits || []).length; renderFlow(); }).catch(() => {});
  renderTree(); renderRobotNav(); loadAxes(); status();
  if (S.dlg) renderDialog();
  const nx = S.next;
  cue(nx ? `Next: ${nx.t} — ${nx.hint || nx.d}. (The workflow bar: a click on a step opens what it needs.)` : "The robot is built and checked: open it in robot-studio.");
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
const linkOf = (id) => (S.spec ? S.spec.links.findIndex((L) => L.parts.includes(id)) : -1);
const kindOk = (p) => S.kind === "all" || (S.kind === "nosmall" ? p.kind !== "small" : (p.kind || "part") === S.kind);
const visible = (p) => kindOk(p) && (!S.q || (p.name + " " + p.group).toLowerCase().includes(S.q));
function status() { renderFlow(); if (S.spec) $("st-robot").textContent = `robot ${S.spec.name}: ${S.spec.links.length} links, ${S.spec.links.filter((L) => L.parent).length} joints`; }

// ================================================================ the 3D view
function viewSync(v) {
  S.sel = v.selected || []; S.shown = v.shown || []; S.mode = v.mode;
  $("see").checked = !!v.see_through;
  const c = $("selchip");
  c.className = "mc-chip" + (S.sel.length ? " on" : "");
  put(c, S.sel.length ? `${S.sel.length} selected` : "nothing selected", S.sel.length ? h("span", { class: "x", title: "select nothing (Esc)", onclick: () => select([]) }, "×") : null);
}
async function view(op, extra = {}) { const r = await api("/api/view", { op, ...extra }); viewSync(r); renderAll(); return r; }
const select = (ids, mode = "set") => view("select", { ids, mode });
const isolate = (ids) => view("isolate", { ids });
const hide = (ids) => view("hide", { ids });
const showMore = (ids) => view("add", { ids });
const showAll = () => view("show", { ids: S.parts.filter(visible).map((p) => p.id), frame: true });
const zoom = (ids) => view("zoom", { ids });
const arrowsSync = () => api("/api/view", { op: "arrows", mode: S.arrows, open_link: S.openLink });
function renderAll() { renderTree(); renderProps(); if (S.nav === "axes") renderAxes(); if (S.nav === "robot") renderRobotNav(); if (S.dlg && ["link", "measure", "joint", "adelete", "amove", "areplace"].includes(S.dlg.kind)) renderDialog(); }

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
  const el = $("tree"); if (!el || !S.loaded) return;
  const keep = el.scrollTop, root = S.root || (S.root = buildTree());
  const vis = new Set(S.parts.filter(visible).map((p) => p.id)), shown = new Set(S.shown), sel = new Set(S.sel);
  const state = (ids, set) => { const n = ids.filter((i) => set.has(i)).length; return n === 0 ? "off" : n === ids.length ? "on" : "some"; };
  const eye = (ids) => { const s = state(ids, shown); return h("span", { class: "eye " + s, title: s === "off" ? "show" : "hide", onclick: (e) => { e.stopPropagation(); (s === "off" ? showMore : hide)(ids); } }, s === "off" ? "◌" : s === "some" ? "◐" : "●"); };
  const rows = []; S.flat = [];
  const part = (p, d) => {
    S.flat.push(p.id);
    const k = linkOf(p.id), [ic, kt] = KIND[p.kind] || KIND.part;
    rows.push(h("div", { class: `mc-row${sel.has(p.id) ? " sel" : ""}${p.meshed ? "" : " unmeshed"}`, style: `--d:${d}`, "data-id": p.id,
      title: `${p.name} · ${kt} · ${fmt(p.vol_cm3, 2)} cm³ · ${p.ext_mm.map(Math.round).join(" × ")} mm`,
      onclick: (e) => clickPart(e, p.id), ondblclick: () => zoom([p.id]), oncontextmenu: (e) => partMenu(e, [p.id], label(p)) },
      h("span", { class: "car" }), p.meshed ? eye([p.id]) : h("span", { class: "eye off" }, "·"), h("span", { class: "ic " + p.kind }, ic), h("span", { class: "nm" }, label(p)),
      k >= 0 ? h("span", { class: "tag", style: `--c:${rgb(k)}` }, S.spec.links[k].name) : null,
      h("span", { class: "meta" }, p.vol_cm3 >= 1 ? `${fmt(p.vol_cm3)} cm³` : `${fmt(p.vol_cm3 * 1000, 0)} mm³`)));
  };
  const walk = (n) => {
    for (const c of n.kids.values()) {
      const ids = c.all.filter((i) => vis.has(i)); if (!ids.length) continue;
      const open = !!S.q || S.open.has(c.key), s = state(ids, sel);
      rows.push(h("div", { class: `mc-row asm ${s === "on" ? "sel" : s === "some" ? "half" : ""}`, style: `--d:${c.d}`,
        onclick: (e) => select(ids, e.ctrlKey || e.metaKey ? "toggle" : e.shiftKey ? "add" : "set"), ondblclick: () => zoom(ids), oncontextmenu: (e) => partMenu(e, ids, c.name) },
        h("span", { class: "car", onclick: (e) => { e.stopPropagation(); S.open.has(c.key) ? S.open.delete(c.key) : S.open.add(c.key); renderTree(); } }, open ? "▾" : "▸"),
        eye(ids), h("span", { class: "ic asm" }, "▤"), h("span", { class: "nm" }, c.name), h("span", { class: "meta" }, ids.length)));
      if (open) { walk(c); for (const id of c.parts) if (vis.has(id)) part(S.byId.get(id), c.d + 1); }
    }
  };
  for (const id of root.parts) if (vis.has(id)) part(S.byId.get(id), 0);
  walk(root);
  put(el, rows); el.scrollTop = keep;
  renderProps();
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
function renderProps() {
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
    item("Their axes", () => { axMode("sel"); nav("axes"); }),
    item("Isolate with their axes", () => { axMode("sel"); nav("axes"); isolate(ids); }),
    h("div", { class: "t" }, "Robot"), item("New link of these parts…", () => newLink(ids)),
    ...links.map((L, k) => item(`Add to ${L.name}`, () => takeInto(k, ids))), item("Take out of its link", () => dropParts(ids)));
}
document.addEventListener("click", (e) => { if (!e.target.closest("#mc-menu")) closeMenu(); });

// ================================================================ navigators
function nav(name) {
  S.nav = name;
  for (const b of document.querySelectorAll("#navbar [data-nav]")) b.classList.toggle("on", b.dataset.nav === name);
  for (const p of document.querySelectorAll(".nv[data-pane]")) p.hidden = p.dataset.pane !== name;
  $("selbar").hidden = name !== "assembly";
  if (name === "assembly") renderTree(); else if (name === "robot") renderRobotNav(); else renderAxes();
  axLines();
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
    rows.push(h("div", { class: "mc-row" + (on ? " sel" : ""), style: `--d:${d}`, title: "click: its parts selected · double click: edit the link", onclick: () => chooseLink(k), ondblclick: () => openDialog("link", k), oncontextmenu: (e) => linkMenu(e, k) },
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
}
const axisText = (J) => { const pre = Object.entries(PRINCIPAL).find(([, v]) => v.every((x, i) => Math.abs(x - J.axis[i]) < 1e-6)); return `${pre ? pre[0] : `(${J.axis.map((x) => fmt(x, 2)).join(", ")})`} at (${J.origin_mm.map((x) => fmt(x, 0)).join(", ")})`; };
function chooseLink(k, jointOnly) { S.openLink = k; arrowsSync(); renderRobotNav(); if (!jointOnly) select(S.spec.links[k].parts); cue(jointOnly ? "Its arrow is drawn; double click to edit the joint." : "Its parts are selected; double click to edit the link."); }
function linkMenu(e, k) {
  const L = S.spec.links[k];
  openMenu(e, h("div", { class: "t" }, L.name), item("Edit link…", () => openDialog("link", k)), L.parent ? item("Edit joint…", () => openDialog("joint", k)) : null,
    item("Select its parts", () => select(L.parts)), item("Isolate its parts", () => isolate(L.parts)), S.spec.links.length > 1 ? item("Delete link", () => removeLink(k)) : null);
}

// ---- the Axes navigator (reference geometry)
async function loadAxes() {
  const r = await api("/api/axes", { min_d_mm: +$("mind").value || 0, small: $("axsmall").checked });
  S.axes = r.axes; S.axActive = []; $("naxes").textContent = S.axes.length; renderFlow(); renderRobotNav();
  renderAxes();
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
// which axes the navigator lists: those of the selected parts (the default), those through the open joint's link and its parent, or all
function axParts() {
  if (S.axMode === "all") return null;
  if (S.axMode === "joint") {
    const k = S.dlg && S.dlg.kind === "joint" ? S.dlg.k : S.openLink, L = S.spec && S.spec.links[k];
    if (!L) return new Set();
    const par = S.spec.links.find((x) => x.name === L.parent);
    return new Set([...L.parts, ...(par ? par.parts : [])]);
  }
  return new Set(S.sel);
}
function axListed() {
  const P = axParts(), shared = $("axshared") ? $("axshared").checked : true;
  const base = shared ? S.axes.filter((a) => a.parts.length >= 2) : S.axes;
  if (!P) return base;
  const hit = (a) => a.parts.filter((i) => P.has(i)).length;
  const both = (a) => {   // (for a joint: an axis through both links first)
    if (S.axMode !== "joint") return 0;
    const k = S.dlg && S.dlg.kind === "joint" ? S.dlg.k : S.openLink, L = S.spec.links[k], par = L && S.spec.links.find((x) => x.name === L.parent);
    return L && par && a.parts.some((i) => L.parts.includes(i)) && a.parts.some((i) => par.parts.includes(i)) ? 1 : 0;
  };
  return base.filter((a) => hit(a) > 0).sort((x, y) => both(y) - both(x) || hit(y) - hit(x) || y.area_mm2 - x.area_mm2);
}
function axMode(m) { S.axMode = m; vw.seg($("axmode"), m); renderAxes(); }
function renderAxes() {
  const el = $("axlist"); if (!el) return;
  const act = new Set(S.axActive), list = axListed();
  const P = axParts();
  $("axcount").textContent = `${list.length} of ${S.axes.length}`;
  const empty = !S.axes.length ? "finding the bores and shafts…" : S.axMode === "sel" && !S.sel.length ? "Select a part (in the Assembly navigator or the 3D view): its bores and shafts are listed here and drawn."
    : S.axMode === "joint" && !(P && P.size) ? "Open a joint (or choose a link in the Robot navigator): the axes through its link and its parent are listed."
    : $("axshared").checked ? "no axis shared with another part here: untick shared by 2+ parts to see the parts' own holes" : "no axis at this diameter through these parts (lower Ø ≥, or tick screws' axes)";
  const groups = new Map();   // (identical axes: same direction, diameters and parts: a bolt circle's holes, one row)
  for (const a of list) {
    const key = `${axDir(a)}|${a.diameters_mm.join(",")}|${a.parts.join(",")}`;
    if (!groups.has(key)) groups.set(key, []);
    groups.get(key).push(a);
  }
  S.axGroups = [...groups.values()];
  put(el, list.length ? S.axGroups.slice(0, 300).map((g) => {
    const a = g[0], n = g.length;
    const names = a.parts.slice(0, 3).map((i) => label(S.byId.get(i) || { name: i })).join(", ") + (a.parts.length > 3 ? ` +${a.parts.length - 3}` : "");
    return h("div", { class: "mc-row" + (act.has(a.i) ? " sel" : ""), title: `${axDia(a)} mm · along ${axDir(a)} · through (${a.origin_mm.join(", ")}) mm · ${a.faces.length} faces`,
      onclick: (e) => axClick(e, a.i), ondblclick: () => zoom(a.parts), oncontextmenu: (e) => axMenu(e, a) },
      h("span", { class: "ic ax" }, "⌀"), h("span", { class: "dia" }, axDia(a)), h("span", { class: "dir" }, axDir(a)), n > 1 ? h("span", { class: "tag", style: "--c:#64748b", title: `${n} axes alike (holes of a pattern)` }, `×${n}`) : null, h("span", { class: "nm vw-hint" }, names),
      ...jointsOn(a).map((j) => h("span", { class: "tag", style: "--c:#e0612b" }, j)), h("span", { class: "meta" }, `${a.parts.length} parts`));
  }) : h("div", { class: "vw-hint", style: "padding: 8px" }, empty));
  axLines();
}
function axClick(e, i) {
  if (S.dlg && S.dlg.kind === "joint") { S.axActive = [i]; useAxis(S.axes[i], S.dlg.k); return; }
  const measuring = S.dlg && S.dlg.kind === "measure";
  S.axActive = e.ctrlKey || e.metaKey || measuring ? (S.axActive.includes(i) ? S.axActive.filter((x) => x !== i) : [...S.axActive, i].slice(-2)) : [i];
  const parts = [...new Set(S.axActive.flatMap((k) => S.axes[k].parts))];
  if (S.axMode === "all" && parts.length) select(parts); else renderAxes();   // (filtered by the selection: the selection stays)
  if (measuring) renderDialog();
}
function axLines() {
  const show = S.nav === "axes" || S.axAll || (S.dlg && ["measure", "joint"].includes(S.dlg.kind));
  const listed = show ? axListed() : [];
  const many = S.axAll || (axParts() && listed.length <= 40);   // (the listed axes drawn when they are few: a part's own, a joint's links')
  const idx = new Set([...(many ? listed.map((a) => a.i) : []), ...S.axActive]);
  const lines = show ? [...idx].filter((i) => S.axes[i]).map((i) => { const a = S.axes[i]; return { axis: a.axis, origin_mm: a.origin_mm, length_mm: a.length_mm, active: S.axActive.includes(i), label: S.axActive.includes(i) ? `${axDia(a)} ${axDir(a)}` : "" }; }) : [];
  const sig = JSON.stringify(lines);
  if (sig !== S.axSig) { S.axSig = sig; api("/api/axes_show", { lines }); }
}
function axMenu(e, a) {
  const links = S.spec.links.map((L, k) => [L, k]).filter(([L]) => L.parent && L.joint);
  openMenu(e, h("div", { class: "t" }, `${axDia(a)} mm along ${axDir(a)}`), item("Select its parts", () => select(a.parts)), item("Isolate its parts", () => isolate(a.parts)),
    links.length ? h("div", { class: "t" }, "Use for the joint") : null, ...links.map(([L, k]) => item(`${L.joint.name} (${L.name})`, () => useAxis(a, k))));
}
function useAxis(a, k) {
  const J = S.spec.links[k].joint;
  J.axis = a.axis.map((x) => +x.toFixed(6)); J.origin_mm = a.origin_mm.map((x) => +x.toFixed(3));
  saveSpec(); arrowsSync(); renderAxes(); renderRobotNav(); if (S.dlg) renderDialog();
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
  const on = S.axes.some((a) => onLine(a, J.axis, J.origin_mm));
  const lim = J.type === "revolute" && Math.abs(J.lower + 180) < 1e-6 && Math.abs(J.upper - 180) < 1e-6;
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
    { k: "links", n: 3, t: "Links", st: !loaded ? "todo" : links.length < 2 ? "todo" : empty.length ? "bad" : loose.length ? "warn" : "done",
      d: links.length < 2 ? "make the robot's links" : empty.length ? `${empty.map((L) => L.name).join(", ")} without parts` : loose.length ? `${links.length} links · ${loose.length} parts in none` : `${links.length} links`,
      go: () => { if (links.length < 2) { ribbon("robot"); cue("Robot → Links from Sub-assemblies makes a first robot (a link a sub-assembly), or select parts and New Link."); } else if (empty.length) openDialog("link", links.indexOf(empty[0])); else { nav("robot"); if (loose.length) { select(loose.map((p) => p.id)); cue(`${loose.length} structural parts in no link are selected: add them to a link (right click → Add to …), or leave them out.`); } } },
      hint: links.length < 2 ? "Robot → Links from Sub-assemblies makes a first robot." : "" },
    { k: "joints", n: 4, t: "Joints", st: !robotOk ? "todo" : !joints.length ? "todo" : bad.length ? "warn" : "done",
      d: !joints.length ? "place the joints" : bad.length ? `${bad.length} of ${joints.length} not on a bore` : soft.length ? `${joints.length} on bores · ${soft.length} default limits` : `${joints.length} on bores`,
      go: () => { if (bad.length) openDialog("joint", links.indexOf(bad[0])); else if (!joints.length) { ribbon("robot"); cue("Robot → Joints from Axes puts each joint on the bore its link and parent share."); } else if (soft.length) openDialog("joint", links.indexOf(soft[0])); else nav("robot"); },
      hint: bad.length ? `Joint ${bad[0].joint.name}: ${jointCheck(bad[0]).why}. Robot → Joints from Axes, or edit it.` : "" },
    { k: "mass", n: 5, t: "Mass", st: !robotOk ? "todo" : "done", d: !robotOk ? "after the links" : typed ? `${typed} typed · ${links.length - typed} from material` : `from ${[...mats].join(", ")}`,
      go: () => openDialog("mass"), hint: "" },
    { k: "urdf", n: 6, t: "Create URDF", st: !robotOk || !joints.length ? "todo" : j && j.state === "running" ? "run" : current ? (j.result.validation.ok ? "done" : "bad") : j && j.state === "done" ? "warn" : j && j.state === "failed" ? "bad" : "todo",
      d: j && j.state === "running" ? "building…" : current ? (j.result.validation.ok ? `✓ ${j.result.validation.checks.length} checks · ${j.result.mass_kg} kg` : "✗ some checks failed") : j && j.state === "done" ? "out of date: the robot changed" : j && j.state === "failed" ? "failed" : "build and check it",
      go: () => openDialog("urdf"), hint: "Export → Create URDF builds the robot and checks it." },
    { k: "sim", n: 7, t: "Simulate", st: current && j.result.validation.ok ? "done" : "todo", d: current && j.result.validation.ok ? "open in robot-studio" : "after the URDF",
      go: () => { if (current) { openDialog("urdf"); cue(`In robot-studio: python -m worldstudio ${j.result.project.replace(/\/project\.yaml$/, "")}`); } else openDialog("urdf"); }, hint: "" },
  ];
}
const specSig = () => JSON.stringify(S.spec ? S.spec.links.map((L) => [L.name, L.parent, [...L.parts].sort((a, b) => a - b), L.material, L.mass_kg || null, L.joint]) : null);   // (what the URDF is made of)
function renderFlow() {
  const el = $("flow"); if (!el) return;
  const steps = flowSteps(), next = steps.find((x) => x.st !== "done" && x.st !== "opt");
  put(el, steps.flatMap((x, i) => [i ? h("span", { class: "flow-arrow" }, "›") : null,
    h("button", { class: `flow-step ${x.st}${next && next.k === x.k ? " next" : ""}`, title: x.d, onclick: x.go },
      h("span", { class: "flow-n" }, x.st === "done" ? "✓" : x.st === "warn" || x.st === "bad" ? "!" : x.n),
      h("span", { class: "flow-t" }, h("b", {}, x.t), h("span", { class: "flow-d" }, x.d)))]));
  S.next = next;
}
function ribbon(t) { const b = document.querySelector(`#rbtabs [data-rb="${t}"]`); if (b) b.click(); }

// ================================================================ the robot (the definition)
let saveT = null;
function saveSpec(now) {
  clearTimeout(saveT);
  const go = async () => { const r = await api("/api/spec", { spec: S.spec, open_link: S.openLink }); S.spec = r.spec; renderTree(); renderRobotNav(); status(); };
  if (now) return go();
  saveT = setTimeout(go, 350);
  return Promise.resolve();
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
  if (S.spec.links.some((L) => L.parts.length) && !confirm("Replace the robot's links with one a sub-assembly?")) return;
  const r = await api("/api/links_from_subs", { skip_small: true }); S.spec = r.spec; S.openLink = 1; nav("robot"); renderTree(); status();
  cue("A link a sub-assembly, each on the one before: check the chain in the Robot navigator, then Robot → Joints from Axes.");
}
async function jointsFromAxes() {
  const r = await api("/api/auto_joints", { min_d_mm: +$("mind").value || 4 }); S.spec = r.spec; nav("robot"); arrowsSync();
  cue(r.said.join(" · "));
}

// ================================================================ dialogs (PropertyManager): OK applies and closes, Apply keeps it open, Cancel undoes
const DLG = {
  link: { title: (k) => `Link · ${S.spec.links[k] ? S.spec.links[k].name : ""}`, cue: "Select the link's parts in the Assembly navigator or the 3D view, then Add selected. ✓ when done.", spec: true },
  joint: { title: (k) => `Joint · ${S.spec.links[k] && S.spec.links[k].joint ? S.spec.links[k].joint.name : ""}`, cue: "Click an axis in the Axes navigator, choose a detected axis, or Pick faces of a bore or flange in the 3D view.", spec: true },
  explode: { title: () => "Exploded View", cue: "Drag the sliders: the groups apart, then the parts apart." },
  measure: { title: () => "Measure", cue: "Click two axes in the Axes navigator: their angle and distance." },
  mass: { title: () => "Mass Properties", cue: "From the parts' meshes and each link's material or typed mass." },
  urdf: { title: () => "Create URDF", cue: "Choose the engine and Create: the URDF is checked and the robot folder written." },
  edit: { title: () => "Edit in SolidCraft", cue: "Edit the assembly in SolidCraft, then bring the STEP back: the robot's links keep their parts." },
  open: { title: () => "Open STEP", cue: "A STEP on this computer, or one from yours: the robot's links are carried over." },
  adelete: { title: () => "Delete Parts", cue: "Select the parts to take out of the assembly, then Delete. Undo Edit brings them back." },
  amove: { title: () => "Move / Rotate", cue: "Select parts (a whole sub-assembly moves as one), give a translation and a rotation, then Move." },
  areplace: { title: () => "Replace Part", cue: "Select one part, choose the STEP of its new shape, then Replace: it keeps the part's place." },
  ainsert: { title: () => "Insert Part", cue: "Choose a STEP and where it goes, then Insert." },
};
function openDialog(kind, k) {
  if (S.dlg && (S.dlg.kind !== kind || S.dlg.k !== k)) closeDialog(true);
  if (kind === "link" || kind === "joint") {
    if (k == null || k < 0 || !S.spec.links[k]) { nav("robot"); cue("Choose a link in the Robot navigator first (or Robot → New Link)."); return; }
    if (kind === "joint" && !S.spec.links[k].parent) { nav("robot"); cue(`${S.spec.links[k].name} is the base: it has no joint. Choose another link.`); return; }
    S.openLink = k; arrowsSync();
  }
  S.dlg = { kind, k, snap: DLG[kind].spec ? JSON.stringify(S.spec) : null };
  if (kind === "joint") { S.axMode = "joint"; vw.seg($("axmode"), "joint"); nav("axes"); } else if (kind === "measure") nav("axes"); else if (kind === "link") nav("assembly");
  if (kind === "mass") massCalc();
  renderDialog(); renderRobotNav(); axLines();
  cue(DLG[kind].cue);
}
async function closeDialog(ok) {
  const d = S.dlg; if (!d) return;
  S.dlg = null; $("dialog").hidden = true;
  if (S.mode && S.mode.startsWith("jax")) { const r = await api("/api/pick", { link: null }); viewSync(r); }
  if (!ok && d.snap) { S.spec = JSON.parse(d.snap); await saveSpec(true); arrowsSync(); }
  else if (d.snap) await saveSpec(true);
  renderRobotNav(); axLines();
  cue(ok ? "Done." : "Cancelled.");
}
function applyDialog() { if (S.dlg && S.dlg.snap) { saveSpec(true); S.dlg.snap = JSON.stringify(S.spec); cue("Applied: the dialog stays open."); } }
function renderDialog() {
  const d = S.dlg, el = $("dialog"); if (!d) return;
  el.hidden = false;
  const keep = el.querySelector(".dl-body") ? el.querySelector(".dl-body").scrollTop : 0;
  const head = h("div", { class: "dl-head" }, h("span", { class: "dl-title" }, DLG[d.kind].title(d.k)),
    h("button", { class: "dl-ok", title: "OK (Enter)", onclick: () => closeDialog(true) }, "✓"),
    DLG[d.kind].spec ? h("button", { class: "dl-apply", title: "Apply: keep the dialog open", onclick: applyDialog }, "Apply") : null,
    h("button", { class: "dl-cancel", title: DLG[d.kind].spec ? "Cancel: undo what this dialog changed (Esc)" : "Close (Esc)", onclick: () => closeDialog(false) }, "✕"));
  const body = { link: linkBody, joint: jointBody, explode: explodeBody, measure: measureBody, mass: massBody, urdf: urdfBody, edit: editBody, open: openBody,
    adelete: adeleteBody, amove: amoveBody, areplace: areplaceBody, ainsert: ainsertBody }[d.kind](d.k);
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
    grp("Mass", row(h("label", { class: "k" }, "Material"), h("select", { onchange: (e) => set(() => { L.material = e.target.value; }) }, ...Object.keys(S.mats).map((m) => h("option", { value: m, selected: m === L.material }, m)))),
      row(h("label", { class: "k" }, "Mass kg"), h("input", { type: "number", step: "any", min: "0", value: L.mass_kg || "", placeholder: "from the material", onchange: (e) => set(() => { L.mass_kg = +e.target.value || null; }) }))),
    L.parent && L.joint ? row(h("button", { class: "vw-btn small", onclick: () => openDialog("joint", k) }, `Its joint ${L.joint.name} →`)) : null,
  ];
}
function renameLink(k, name) {
  const old = S.spec.links[k].name; name = (name || "").replace(/[^\w-]/g, "_") || old;
  for (const L of S.spec.links) if (L.parent === old) L.parent = name;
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
      row(h("button", { class: "vw-btn small" + (pick ? " primary" : ""), onclick: () => pickFaces(pick ? null : k) }, pick ? "● Picking faces (click again to stop)" : "Pick faces in the 3D view"),
        h("button", { class: "vw-btn small", disabled: !S.sel.length, title: "the point: the middle of the selected parts' boxes", onclick: () => set(() => { J.origin_mm = selMiddle(); }) }, "Middle of the selection")),
      S.pickSay && pick ? h("div", { class: "dl-picking" }, S.pickSay) : null) : null,
    J.type === "revolute" || J.type === "prismatic" ? grp("Limits", row(h("label", { class: "k" }, J.type === "revolute" ? "lower, upper °" : "lower, upper mm"), num("lower"), num("upper"))) : null,
    J.type !== "fixed" ? grp("Drive", row(h("label", { class: "k" }, J.type === "prismatic" ? "effort N" : "effort N·m"), num("effort")), row(h("label", { class: "k" }, J.type === "prismatic" ? "speed m/s" : "speed rad/s"), num("velocity"))) : null,
    row(h("button", { class: "vw-btn small", onclick: () => openDialog("link", k) }, `← The link ${L.name}`)),
  ];
}
function selMiddle() {
  const P = S.sel.map((i) => S.byId.get(i)).filter(Boolean);
  const lo = [0, 1, 2].map((i) => Math.min(...P.map((p) => p.bbox_mm[i]))), hi = [0, 1, 2].map((i) => Math.max(...P.map((p) => p.bbox_mm[i + 3])));
  return lo.map((x, i) => +((x + hi[i]) / 2).toFixed(2));
}
async function pickFaces(k) {
  S.pickSay = k === null ? "" : "click the faces of a bore, a shaft or a flange";
  const r = await api("/api/pick", { link: k }); viewSync(r); renderDialog();
  cue(k === null ? DLG.joint.cue : "Click a cylindrical or a flat face in the 3D view (a click again takes it out). Esc stops.");
}
function explodeBody() {
  const go = () => api("/api/explode", { by: S.exBy || "subs", amount: +S.exA || 0, parts: +S.exP || 0 });
  return [grp("Explode", row(h("span", { class: "vw-seg" }, ...[["subs", "sub-assemblies"], ["links", "robot links, along their joints"]].map(([v, t]) =>
      h("button", { class: (S.exBy || "subs") === v ? "on" : "", onclick: () => { S.exBy = v; go(); renderDialog(); } }, t)))),
    row(h("label", { class: "k" }, "groups apart"), h("input", { type: "range", min: "0", max: "2", step: "0.05", value: S.exA || 0, style: "flex: 1", oninput: (e) => { S.exA = e.target.value; go(); } })),
    row(h("label", { class: "k" }, "parts apart"), h("input", { type: "range", min: "0", max: "2", step: "0.05", value: S.exP || 0, style: "flex: 1", oninput: (e) => { S.exP = e.target.value; go(); } })),
    row(h("button", { class: "vw-btn small", onclick: () => { S.exA = 0; S.exP = 0; go(); renderDialog(); } }, "Collapse (as built)")),
    h("div", { class: "vw-hint" }, "In the 3D view only; picking a joint's faces puts the parts back as built."))];
}
function measureBody() {
  const m = measure(), A = S.axActive.map((i) => S.axes[i]).filter(Boolean);
  return [grp("Selections", h("div", { class: "dl-selbox" + (A[0] ? " live" : "") }, A[0] ? `Axis 1: ${axDia(A[0])} ${axDir(A[0])}` : "Axis 1: click an axis in the Axes navigator"),
      h("div", { class: "dl-selbox" + (A[1] ? " live" : "") }, A[1] ? `Axis 2: ${axDia(A[1])} ${axDir(A[1])}` : "Axis 2: click another")),
    m ? grp("Result", h("table", { class: "dl-kv" }, h("tr", {}, h("th", {}, "Angle"), h("td", {}, `${fmt(m.ang, 2)}°${m.ang < 0.5 ? " (parallel)" : Math.abs(m.ang - 90) < 0.5 ? " (square)" : ""}`)),
      h("tr", {}, h("th", {}, "Distance"), h("td", {}, `${fmt(m.dist, 2)} mm${m.ang < 0.5 ? " between the lines" : " (closest)"}`)))) : null];
}
async function massCalc() { S.massRes = null; const r = await api("/api/masses", {}); S.massRes = r; if (S.dlg && S.dlg.kind === "mass") renderDialog(); }
function massBody() {
  const r = S.massRes;
  if (!r) return [h("div", { class: "vw-hint" }, "calculating…")];
  return [h("table", { class: "vw-table" }, h("thead", {}, h("tr", {}, ...["link", "parts", "kg", "centre of mass mm", "Ixx Iyy Izz kg·m²"].map((t) => h("th", {}, t)))),
    h("tbody", {}, ...r.links.map((x) => h("tr", {}, h("td", {}, x.link), h("td", {}, x.parts), h("td", {}, x.mass_kg ?? "–"), h("td", {}, (x.com_mm || []).join(", ")),
      h("td", { title: (x.warnings || []).join("; ") }, (x.inertia_diag || []).join(", ") + ((x.warnings || []).length ? " ⚠" : "")))),
      h("tr", {}, h("td", {}, h("b", {}, "total")), h("td", {}), h("td", {}, h("b", {}, r.total_kg)), h("td", {}), h("td", {})))),
    h("div", { class: "vw-hint" }, "From the meshes (the own engine's numbers); SolidCraft's export uses the exact solids.")];
}
function urdfBody() {
  const j = S.job, o = S.urdfOpts || (S.urdfOpts = { engine: "auto", chord: 0.1, collision: "parts", runner: "none" });
  const sel = (key, opts) => h("select", { onchange: (e) => { o[key] = e.target.value; } }, ...opts.map(([v, t]) => h("option", { value: v, selected: o[key] === v }, t)));
  const res = [];
  if (j && j.state === "running") res.push(h("div", { class: "vw-hint" }, `${fmt(j.elapsed || 0, 0)} s · ${j.log || "working…"}`));
  else if (j && j.state === "failed") res.push(h("div", { class: "mc-bad" }, j.error));
  else if (j && j.state === "done") {
    const r = j.result, v = r.validation;
    res.push(h("div", { class: v.ok ? "mc-ok" : "mc-bad" }, h("b", {}, v.ok ? "✓ every check passed" : "✗ some checks failed")),
      h("div", { class: "vw-hint" }, `${r.engine === "solidcraft" ? "SolidCraft" : "own engine"} · ${r.seconds} s · ${r.urdf_links} URDF links · ${r.mass_kg} kg · ${v.compiled_mass_kg ?? "–"} kg compiled (moving links)` + (r.matched != null ? ` · ${r.matched}/${r.parts} parts matched` : "")),
      h("table", { class: "dl-kv" }, ...v.checks.map((c) => h("tr", {}, h("th", { class: c.ok ? "mc-ok" : "mc-bad" }, c.ok ? "✓" : "✗"), h("td", {}, c.check, h("div", { class: "vw-hint" }, c.detail))))),
      r.warnings && r.warnings.length ? h("details", {}, h("summary", { class: "vw-hint" }, `${r.warnings.length} warnings`), ...r.warnings.slice(0, 30).map((w) => h("div", { class: "vw-hint" }, w))) : null,
      h("div", { class: "vw-hint" }, "URDF: ", h("code", {}, r.urdf)), h("div", { class: "vw-hint" }, "robot-studio: ", h("code", {}, `python -m worldstudio ${r.project.replace(/\/project\.yaml$/, "")}`)));
  }
  return [grp("Engine", row(sel("engine", [["auto", "auto"], ["solidcraft", "SolidCraft (exact solids)"], ["own", "own (meshes)"]])),
      h("div", { class: "vw-hint" }, S.solidcraft ? "SolidCraft is installed: auto uses it (exact masses; a URDF link a part, fixed to its robot link)." : "SolidCraft's command line is not installed (python tools/get_solidcraft.py --cli): auto uses the own engine.")),
    grp("Options", row(h("label", { class: "k" }, "mesh chord mm"), h("input", { type: "number", value: o.chord, min: "0.001", step: "0.01", style: "width: 6em", onchange: (e) => { o.chord = +e.target.value; } })),
      row(h("label", { class: "k" }, "collision"), sel("collision", [["parts", "a convex hull a part"], ["hull", "one hull a link"], ["decompose", "decomposed (V-HACD)"]])),
      row(h("label", { class: "k" }, "simulator"), sel("runner", [["none", "none"], ["mujoco", "MuJoCo"], ["steel", "Steel"], ["isaac", "Isaac Sim"]]))),
    row(h("button", { class: "vw-btn primary", id: "createurdf", disabled: j && j.state === "running", onclick: async () => {
      S.job = { state: "running", elapsed: 0, log: "starting…" }; S.exportSig = specSig(); renderDialog(); renderFlow();
      try { await api("/api/export", o); } catch (e) { S.job = null; renderDialog(); }
    } }, "Create and validate")),
    res.length ? grp("Result", ...res) : null];
}
function editBody() {
  return [grp("In SolidCraft's editor (a new tab)", h("ol", { class: "dl-steps" },
      h("li", {}, h("a", { class: "vw-btn small", href: "/api/step", download: "" }, "Download the STEP"), " ", h("span", { class: "vw-hint" }, $("file").textContent)),
      h("li", {}, h("button", { class: "vw-btn small", disabled: !S.scweb, onclick: () => window.open("/solidcraft/", "_blank") }, "Open SolidCraft"), " drag the STEP into it; edit the parts and the assembly; File → Export STEP.",
        S.scweb ? null : h("div", { class: "vw-hint" }, "Its web editor is not installed here: python tools/get_solidcraft.py --web")),
      h("li", {}, h("button", { class: "vw-btn small primary", onclick: () => $("upfile").click() }, "Load the edited STEP…"), " ", h("span", { class: "vw-hint", id: "upsay" }, S.upsay || ""))),
    h("div", { class: "vw-hint" }, "SolidCraft's web editor takes a file only from you (a drop, or its Open): no page can hand it one, so the STEP goes through your computer.")),
    grp("In place, on this computer", h("div", { class: "vw-hint" }, "SolidCraft's desktop app (or any CAD program) editing this file and saving over it: model-crafter reads it again by itself."),
      h("code", { class: "dl-path" }, $("file").title || "")),
    S.report ? grp(`Opened ${S.report.file}`, h("div", {}, `${S.report.kept} of the robot's parts found again${S.report.split ? ` (${S.report.split} split into several solids)` : ""}${S.report.lost.length ? `, ${S.report.lost.length} not found (left out of their links):` : ": none lost."}`),
      S.report.lost.length ? h("div", { class: "vw-hint" }, S.report.lost.slice(0, 40).join(", ")) : null) : null];
}
function openBody() {
  return [grp("A STEP on this computer", row(h("input", { type: "text", id: "openpath", placeholder: "/path/to/assembly.step", style: "flex: 1" }),
      h("button", { class: "vw-btn small", onclick: async () => { const path = $("openpath").value.trim(); if (path) await api("/api/open", { path }); } }, "Open"))),
    grp("A STEP from yours", row(h("button", { class: "vw-btn small primary", onclick: () => $("upfile").click() }, "Choose a file…"), h("span", { class: "vw-hint", id: "upsay" }, S.upsay || ""))),
    h("div", { class: "vw-hint" }, "The robot's links are carried over to the new file's parts (by name, volume and place).")];
}
async function uploadStep(file) {
  if (!file) return;
  const CH = 3 << 20, n = Math.max(1, Math.ceil(file.size / CH));
  const tell = (t) => { S.upsay = t; const el = $("upsay"); if (el) el.textContent = t; cue(t); };
  try {
    for (let k = 0; k < n; k++) {
      tell(`sending ${file.name}: ${Math.round((100 * k) / n)} %`);
      const bytes = new Uint8Array(await file.slice(k * CH, (k + 1) * CH).arrayBuffer());
      let bin = ""; for (let i = 0; i < bytes.length; i += 32768) bin += String.fromCharCode.apply(null, bytes.subarray(i, i + 32768));
      const r = await api("/api/upload", { name: file.name, index: k, count: n, data: btoa(bin), keep: !!S.upKeep });
      if (r.path && S.upKeep) { (S.fp || (S.fp = {}))[S.upKeep] = r.path; tell(`${file.name} kept: ready to ${S.upKeep}`); renderDialog(); }
    }
  } catch (e) { tell(`not taken: ${e.message || e}`); }
  S.upKeep = null;
  $("upfile").value = "";
}

// ================================================================ assembly edits (on the server: a new STEP version, opened, the links carried over)
async function runEdit(ops, what) {
  if (S.editing) return;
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
async function undoEdit() {
  const r = await api("/api/edits"); const last = (r.edits || []).slice(-1)[0];
  if (!last) { cue("No edit to undo."); return; }
  if (!confirm(`Undo the last edit (${last.summary || "an edit"}, ${last.time})? The version before it opens, with the robot as it was.`)) return;
  await api("/api/edit_undo", {}); cue("Opening the version before the edit…");
}

// ================================================================ the shell
const ICONS = {
  explode: "M12 3v5M12 16v5M3 12h5M16 12h5M9 9h6v6H9z", axis: "M3 21 21 3M8 12a4 4 0 1 0 8 0 4 4 0 0 0-8 0", measure: "M3 17 17 3l4 4L7 21zM7 13l2 2M10 10l2 2M13 7l2 2",
  mass: "M7 8h10l3 12H4zM9 8a3 3 0 1 1 6 0", links: "M4 18h5v-5H4zM15 11h5V6h-5zM9 15l6-6", joint: "M12 9a3 3 0 1 0 0 6 3 3 0 0 0 0-6M12 3v6M12 15v6M5 19l4-4",
  add: "M12 4v16M4 12h16", colour: "M12 3a9 9 0 1 0 0 18c1 0 2-1 1-2s0-2 1-2h3a4 4 0 0 0 4-4c0-5-4-10-9-10", arrow: "M4 20 18 6M18 6h-6M18 6v6",
  urdf: "M5 3h10l4 4v14H5zM8 12h8M8 16h8M8 8h4", edit: "M4 20h4L20 8l-4-4L4 16zM14 6l4 4", open: "M3 7h6l2 2h10v11H3z",
  trash: "M4 7h16M9 7V4h6v3M6 7l1 13h10l1-13M10 11v6M14 11v6", move: "M12 3v18M3 12h18M12 3l-3 3M12 3l3 3M12 21l-3-3M12 21l3-3M3 12l3-3M3 12l3 3M21 12l-3-3M21 12l-3 3",
  swap: "M4 8h13l-3-3M20 16H7l3 3", insert: "M12 4v12M6 10l6 6 6-6M4 20h16", undo: "M9 14 4 9l5-5M4 9h10a6 6 0 0 1 0 12h-3",
};
function icon(name) {
  const svg = document.createElementNS("http://www.w3.org/2000/svg", "svg"), p = document.createElementNS("http://www.w3.org/2000/svg", "path");
  svg.setAttribute("viewBox", "0 0 24 24"); svg.setAttribute("fill", "none"); svg.setAttribute("stroke", "#1f5fb8"); svg.setAttribute("stroke-width", "1.6");
  svg.setAttribute("stroke-linecap", "round"); svg.setAttribute("stroke-linejoin", "round"); p.setAttribute("d", ICONS[name] || ICONS.add); svg.append(p); return svg;
}
function shell() {
  const app = document.getElementById("vw-app");   // the ribbon over the whole width, the cue line under everything
  document.body.classList.add("mc-shell");
  document.body.insertBefore($("ribbon"), app);
  document.body.insertBefore($("flow"), app);
  document.body.append($("cue"));
  const hud = $("hud"), viewEl = document.getElementById("vw-view");
  viewEl.append(hud); hud.hidden = false;
  for (const b of document.querySelectorAll(".rb-big[data-icon]")) b.prepend(icon(b.dataset.icon));
  const rbTab = (t) => {
    for (const b of document.querySelectorAll("#rbtabs button")) b.classList.toggle("on", b.dataset.rb === t);
    for (const r of document.querySelectorAll("[data-row]")) r.hidden = r.dataset.row !== t;
    localStorage.setItem("mc-rb", t);
  };
  for (const b of document.querySelectorAll("#rbtabs button")) b.addEventListener("click", () => rbTab(b.dataset.rb));
  rbTab(localStorage.getItem("mc-rb") || "assembly");
  const cmd = {
    open: () => openDialog("open"), edit: () => openDialog("edit"), explode: () => openDialog("explode"),
    fromsubs: linksFromSubs, autojoints: jointsFromAxes, newlink: () => newLink(S.sel),
    editlink: () => openDialog("link", S.openLink), editjoint: () => openDialog("joint", S.openLink),
    colourlinks: () => { S.tint = !S.tint; document.querySelector('[data-cmd="colourlinks"]').classList.toggle("on", S.tint); view("tint", { on: S.tint }); },
    arrows: () => { const o = ["open", "all", "off"]; S.arrows = o[(o.indexOf(S.arrows) + 1) % 3]; arrowsSync(); cue(`Joint arrows: ${S.arrows === "open" ? "the open joint" : S.arrows === "all" ? "every joint" : "none"}.`); },
    measure: () => openDialog("measure"), mass: () => openDialog("mass"),
    tempaxes: () => { S.axAll = !S.axAll; document.querySelector('[data-cmd="tempaxes"]').classList.toggle("on", S.axAll); axLines(); },
    urdf: () => openDialog("urdf"),
    adelete: () => openDialog("adelete"), amove: () => openDialog("amove"), areplace: () => openDialog("areplace"), ainsert: () => openDialog("ainsert"), aundo: undoEdit,
  };
  for (const b of document.querySelectorAll(".rb-big[data-cmd]")) b.addEventListener("click", () => { const f = cmd[b.dataset.cmd]; if (f) f(); });
  for (const b of document.querySelectorAll("#navbar [data-nav]")) b.addEventListener("click", () => nav(b.dataset.nav));
  for (const b of hud.querySelectorAll("[data-hud]")) b.addEventListener("click", () => {
    const v = b.dataset.hud;
    if (v === "fit") zoom(S.shown); else if (v === "sel") S.sel.length && zoom(S.sel); else if (v === "hide") S.sel.length && hide(S.sel);
    else if (v === "showall") showAll(); else if (v === "isolate") S.sel.length && isolate(S.sel);
  });
  if (vw.views) vw.views($("views"));
  const sp = document.getElementById("vw-splitter"), body = document.body;   // (the panel is on the left: the shell's own drag assumes the right)
  if (sp) sp.addEventListener("pointerdown", (e) => {
    e.stopImmediatePropagation();
    sp.setPointerCapture(e.pointerId); sp.classList.add("drag"); body.classList.add("vw-dragging");
    const move = (m) => body.style.setProperty("--vw-panel", Math.max(300, Math.min(window.innerWidth - 220, m.clientX)) + "px");
    const up = () => { sp.removeEventListener("pointermove", move); sp.removeEventListener("pointerup", up); sp.classList.remove("drag"); body.classList.remove("vw-dragging");
      localStorage.setItem("vw-panel-width", parseInt(getComputedStyle(body).getPropertyValue("--vw-panel"))); };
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
  $("axshared").addEventListener("change", renderAxes);
  $("axmode").addEventListener("change", () => { S.axMode = vw.seg($("axmode")); renderAxes(); });
  $("axiso").addEventListener("click", () => { if (S.sel.length) { axMode("sel"); isolate(S.sel); } else cue("Select parts first: Isolate shows only them, with their axes."); });
  $("upfile").addEventListener("change", (e) => uploadStep(e.target.files[0]));
  vw.on("status", (d) => say(d.text, d.loaded ? "ok" : ""));
  vw.on("reloading", (d) => { S.loaded = false; say(`opening ${d.file}…`); cue(`Opening ${d.file}: reading and meshing (a few minutes for a new file).`); });
  vw.on("loaded", async (d) => { S.upsay = ""; if (d.report) S.report = { ...d.report, file: d.file }; await load(); if (d.report && S.dlg) renderDialog(); else if (d.report) cue(`Opened ${d.file}: ${d.report.kept} of the robot's parts carried over, ${d.report.lost.length} not found.`); });
  vw.on("edit", (d) => { S.editSay = d.log; S.editing = d.state === "running"; cue(d.log); if (S.dlg) renderDialog(); });
  vw.on("view", (d) => { const was = S.sel.join(","); viewSync(d); if (S.sel.join(",") !== was) { renderAll(); if (S.sel.length === 1) reveal(S.sel[0]); } });
  vw.on("picked", (d) => {
    const L = S.spec.links[d.link]; if (!L) return;
    if (d.joint) L.joint = d.joint;
    const inf = d.info || {};
    S.pickSay = inf.kind === "cylinder" ? `picked: a bore or shaft Ø ${fmt(inf.radius_mm * 2)} mm, ${inf.faces} face${inf.faces > 1 ? "s" : ""}` : inf.kind === "plane" ? `picked: a flat flange (${inf.faces} face${inf.faces > 1 ? "s" : ""})` : "no bore, shaft or flange in these faces: click others";
    cue(S.pickSay); renderRobotNav(); if (S.dlg) renderDialog();
  });
  vw.on("job", (d) => { S.job = d; if (d.state === "done") S.jobSig = S.exportSig || specSig(); renderFlow(); if (S.dlg && S.dlg.kind === "urdf") renderDialog(); if (d.state !== "running") cue(d.state === "done" ? (d.result.validation.ok ? "The URDF passed every check: the robot folder is written." : "Some checks failed: see Create URDF.") : `Export failed: ${d.error}`); });
  document.addEventListener("keydown", (e) => {
    const t = e.target; if (t && (t.isContentEditable || /^(INPUT|SELECT|TEXTAREA)$/.test(t.tagName)) || e.altKey || !S.loaded) return;
    const k = e.key.toLowerCase();
    if (k === "escape") { closeMenu(); if (S.mode && S.mode.startsWith("jax")) pickFaces(null); else if (S.dlg) closeDialog(false); else if (S.sel.length) select([]); return; }
    if (k === "enter" && S.dlg) { e.preventDefault(); closeDialog(true); return; }
    if (e.ctrlKey || e.metaKey) { if (k === "a" && t.closest && t.closest("#tree")) { e.preventDefault(); select(S.parts.filter(visible).map((p) => p.id)); } return; }
    if (k === "h" && e.shiftKey) { e.preventDefault(); showAll(); } else if (k === "h" && S.sel.length) { e.preventDefault(); hide(S.sel); }
    else if (k === "i" && S.sel.length) { e.preventDefault(); isolate(S.sel); } else if (k === "f") { e.preventDefault(); zoom(S.sel.length ? S.sel : S.shown); }
  });
  load();
});
