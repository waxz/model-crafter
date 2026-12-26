// model-crafter's panel: the assembly tree, the axis viewer, the explosion, the robot (links, joints), the export.
// The server owns the 3D view (selection, shown parts, picks: events "view" and "picked"); this page owns the robot's
// definition (S.spec, sent whole to /api/spec on each change).
"use strict";

const $ = (id) => document.getElementById(id);
function h(tag, attrs = {}, ...kids) {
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
  for (const c of kids.flat()) if (c !== null && c !== undefined && c !== false) el.append(c instanceof Node ? c : document.createTextNode(String(c)));
  return el;
}
const fmt = (x, n = 1) => (+x).toFixed(n);
const LINK_RGB = [[70, 120, 220], [230, 120, 50], [60, 170, 100], [200, 70, 150], [215, 180, 40], [50, 180, 195], [140, 100, 215], [175, 120, 80], [110, 150, 50], [225, 80, 90]];
const rgb = (k) => `rgb(${LINK_RGB[k % LINK_RGB.length].join(",")})`;
const KIND = { part: ["◧", "part"], motor: ["⚙", "motor (a solid block)"], small: ["⊙", "screw, nut, pin"] };
const PRINCIPAL = { "+x": [1, 0, 0], "-x": [-1, 0, 0], "+y": [0, 1, 0], "-y": [0, -1, 0], "+z": [0, 0, 1], "-z": [0, 0, -1] };

const S = { parts: [], byId: new Map(), spec: null, mats: {}, sel: [], shown: [], mode: null, open: new Set(), q: "", kinds: { part: true, motor: true, small: true },
  last: null, flat: [], axes: [], axActive: [], openLink: 1, loaded: false };

async function api(path, body) {
  try { return await vw.api(path, body); } catch (e) { say(String(e.message || e), "bad"); throw e; }
}
function say(t, cls) { const s = $("status"); s.textContent = t; s.className = "vw-pill " + (cls || ""); }

// ---------------------------------------------------------------- loading
async function load() {
  const st = await vw.api("/api/state");
  $("file").textContent = st.file; $("file").title = st.path;
  S.mats = st.materials; S.spec = st.spec; S.tintOn = st.tint; S.openLink = st.open_link || 1;
  vw.seg($("colours"), st.tint ? "link" : "kind"); vw.seg($("arrows"), st.arrows);
  $("enginesay").textContent = st.solidcraft ? "SolidCraft is installed: auto uses it (exact solids: exact masses and inertias; a URDF link a part, fixed to its robot link)."
    : "SolidCraft's command line is not installed (python tools/get_solidcraft_cli.py): auto uses the own engine (masses from the meshes, a URDF link a robot link).";
  say(st.status, st.loaded ? "ok" : "");
  if (!st.loaded) return;
  S.loaded = true;
  S.parts = st.parts; S.byId = new Map(S.parts.map((p) => [p.id, p]));
  number(); viewSync(st.view);
  for (const k of ["part", "motor", "small"]) $("n-" + k).textContent = S.parts.filter((p) => p.kind === k).length;
  for (const top of topLevel()) S.open.add(top);
  renderTree(); renderRobot(); loadAxes();
  if (st.job && st.job.state === "done") showResult(st.job);
}
function number() {   // same-named parts in one assembly: instances <1>, <2>
  const seen = new Map();
  for (const p of S.parts) { const k = `${p.group}|${p.name}`; seen.set(k, (seen.get(k) || 0) + 1); p._i = seen.get(k); p._k = k; }
  for (const p of S.parts) p._many = seen.get(p._k) > 1;
}
const label = (p) => (p._many ? `${p.name} <${p._i}>` : p.name);
const segs = (p) => (p.group || "").split("/").map((s) => s.trim()).filter(Boolean);
const topLevel = () => [...new Set(S.parts.map((p) => segs(p).slice(0, 1).join(" / ")).filter(Boolean))];
const linkOf = (id) => (S.spec ? S.spec.links.findIndex((L) => L.parts.includes(id)) : -1);
const visible = (p) => S.kinds[p.kind || "part"] && (!S.q || (p.name + " " + p.group).toLowerCase().includes(S.q));

// ---------------------------------------------------------------- the 3D view
function viewSync(v) {
  S.sel = v.selected || []; S.shown = v.shown || []; S.mode = v.mode;
  $("see").checked = !!v.see_through;
  const c = $("selchip");
  c.className = "mc-chip" + (S.sel.length ? " on" : "");
  c.replaceChildren(S.sel.length ? `${S.sel.length} selected` : "nothing selected", S.sel.length ? h("span", { class: "x", title: "select nothing (Esc)", onclick: () => select([]) }, "×") : null);
}
async function view(op, extra = {}) { const r = await api("/api/view", { op, ...extra }); viewSync(r); renderAll(); return r; }
const select = (ids, mode = "set") => view("select", { ids, mode });
const isolate = (ids) => view("isolate", { ids });
const hide = (ids) => view("hide", { ids });
const showMore = (ids) => view("add", { ids });
const showAll = () => view("show", { ids: S.parts.filter(visible).map((p) => p.id), frame: true });
const zoom = (ids) => view("zoom", { ids });
function renderAll() { renderTree(); renderProps(); if (vwTab() === "axes") renderAxes(); if (vwTab() === "robot") renderRobot(); }
const vwTab = () => (document.querySelector(".vw-tabs button.on") || {}).dataset?.tab;

// ---------------------------------------------------------------- the tree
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
    const k = linkOf(p.id), meshed = p.meshed, [ic, kt] = KIND[p.kind] || KIND.part;
    rows.push(h("div", { class: `mc-row${sel.has(p.id) ? " sel" : ""}${meshed ? "" : " unmeshed"}`, style: `--d:${d}`, "data-id": p.id,
      title: `${p.name} · ${kt} · ${fmt(p.vol_cm3, 2)} cm³ · ${p.ext_mm.map(Math.round).join(" × ")} mm`,
      onclick: (e) => clickPart(e, p.id), ondblclick: () => zoom([p.id]), oncontextmenu: (e) => menu(e, [p.id], label(p)) },
      h("span", { class: "car" }), meshed ? eye([p.id]) : h("span", { class: "eye off" }, "·"), h("span", { class: "ic " + p.kind }, ic), h("span", { class: "nm" }, label(p)),
      k >= 0 ? h("span", { class: "tag", style: `--c:${rgb(k)}` }, S.spec.links[k].name) : null,
      h("span", { class: "meta" }, p.vol_cm3 >= 1 ? `${fmt(p.vol_cm3)} cm³` : `${fmt(p.vol_cm3 * 1000, 0)} mm³`)));
  };
  const walk = (n) => {
    for (const c of n.kids.values()) {
      const ids = c.all.filter((i) => vis.has(i)); if (!ids.length) continue;
      const open = !!S.q || S.open.has(c.key), s = state(ids, sel);
      rows.push(h("div", { class: `mc-row asm ${s === "on" ? "sel" : s === "some" ? "half" : ""}`, style: `--d:${c.d}`,
        onclick: (e) => select(ids, e.ctrlKey || e.metaKey ? "toggle" : e.shiftKey ? "add" : "set"), ondblclick: () => zoom(ids), oncontextmenu: (e) => menu(e, ids, c.name) },
        h("span", { class: "car", onclick: (e) => { e.stopPropagation(); S.open.has(c.key) ? S.open.delete(c.key) : S.open.add(c.key); renderTree(); } }, open ? "▾" : "▸"),
        eye(ids), h("span", { class: "ic asm" }, "▤"), h("span", { class: "nm" }, c.name), h("span", { class: "meta" }, ids.length)));
      if (open) { walk(c); for (const id of c.parts) if (vis.has(id)) part(S.byId.get(id), c.d + 1); }
    }
  };
  for (const id of root.parts) if (vis.has(id)) part(S.byId.get(id), 0);
  walk(root);
  el.replaceChildren(...rows); el.scrollTop = keep;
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
  const p = S.byId.get(id); if (!p) return;
  segs(p).forEach((_, i, a) => S.open.add(a.slice(0, i + 1).join(" / ")));
  renderTree();
  const row = document.querySelector(`#tree .mc-row[data-id="${id}"]`); if (row) row.scrollIntoView({ block: "nearest" });
}
function renderProps() {
  const el = $("props"); if (!el) return;
  const P = S.sel.map((i) => S.byId.get(i)).filter(Boolean), rho = (S.mats["aluminium 6061-T6"] || 2700) / 1000;
  const kv = (k, v) => h("tr", {}, h("th", {}, k), h("td", {}, v));
  if (!P.length) { el.replaceChildren(h("span", { class: "vw-hint" }, `${S.parts.length} parts · ${S.shown.length} shown · nothing selected`)); return; }
  if (P.length === 1) {
    const p = P[0], k = linkOf(p.id), bb = p.bbox_mm;
    el.replaceChildren(h("table", {}, kv("Part", h("b", {}, label(p))), kv("Assembly", p.group || "(top)"), kv("Type", (KIND[p.kind] || KIND.part)[1]),
      kv("Volume", `${fmt(p.vol_cm3, 2)} cm³ · ${fmt(p.vol_cm3 * rho)} g in aluminium`), kv("Size", `${p.ext_mm.map((x) => fmt(x)).join(" × ")} mm`),
      kv("Box", `(${bb.slice(0, 3).map((x) => fmt(x, 0)).join(", ")}) → (${bb.slice(3).map((x) => fmt(x, 0)).join(", ")}) mm`),
      k >= 0 ? kv("Robot link", S.spec.links[k].name) : null));
    return;
  }
  const v = P.reduce((a, p) => a + p.vol_cm3, 0), by = {};
  for (const p of P) { const s = segs(p)[1] || segs(p)[0] || "(top)"; by[s] = (by[s] || 0) + 1; }
  el.replaceChildren(h("table", {}, kv("Selected", h("b", {}, `${P.length} parts`)), kv("Volume", `${fmt(v)} cm³ · ${fmt(v * rho, 0)} g in aluminium`),
    kv("In", Object.entries(by).map(([k, n]) => `${k} (${n})`).join(" · "))));
}

// ---------------------------------------------------------------- the right click menu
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
function menu(e, ids, title) {
  if (!ids.every((i) => S.sel.includes(i))) select(ids);
  const links = S.spec ? S.spec.links : [];
  openMenu(e, h("div", { class: "t" }, `${title}${ids.length > 1 ? ` (${ids.length} parts)` : ""}`),
    item("Isolate", () => isolate(ids)), item("Hide", () => hide(ids)), item("Show", () => showMore(ids)), item("Zoom to", () => zoom(ids)),
    item("Their axes", () => { $("axsel").checked = true; vw.tab("axes"); }),
    links.length ? h("div", { class: "t" }, "Add to the robot's link") : null,
    ...links.map((L, k) => item(`→ ${L.name}`, () => takeInto(k, ids))),
    item("Take out of its link", () => dropParts(ids)));
}
document.addEventListener("click", (e) => { if (!e.target.closest("#mc-menu")) closeMenu(); });

// ---------------------------------------------------------------- the axes
async function loadAxes() {
  const r = await api("/api/axes", { min_d_mm: +$("mind").value || 0, small: $("axsmall").checked });
  S.axes = r.axes; S.axActive = []; $("naxes").textContent = S.axes.length;
  renderAxes(); if (vwTab() === "robot") renderRobot();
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
const axListed = () => { const sel = new Set(S.sel); return $("axsel").checked && sel.size ? S.axes.filter((a) => a.parts.some((p) => sel.has(p))) : S.axes; };
function renderAxes() {
  const el = $("axlist"); if (!el) return;
  const act = new Set(S.axActive), list = axListed();
  el.replaceChildren(...(list.length ? list.slice(0, 300).map((a) => {
    const names = a.parts.slice(0, 3).map((i) => label(S.byId.get(i) || { name: i })).join(", ") + (a.parts.length > 3 ? ` +${a.parts.length - 3}` : "");
    return h("div", { class: "mc-row" + (act.has(a.i) ? " sel" : ""), title: `${axDia(a)} mm · along ${axDir(a)} · through (${a.origin_mm.join(", ")}) mm · ${a.faces.length} faces`,
      onclick: (e) => axClick(e, a.i), ondblclick: () => zoom(a.parts), oncontextmenu: (e) => axMenu(e, a) },
      h("span", { class: "ic ax" }, "⌀"), h("span", { class: "dia" }, axDia(a)), h("span", { class: "dir" }, axDir(a)), h("span", { class: "nm vw-hint" }, names),
      ...jointsOn(a).map((j) => h("span", { class: "tag", style: "--c:#e0612b" }, j)), h("span", { class: "meta" }, `${a.parts.length} parts`));
  }) : [h("div", { class: "vw-hint", style: "padding: 8px" }, S.axes.length ? "no axis through the selected parts" : "finding the bores and shafts…")]));
  axInfo(); axLines();
}
function axClick(e, i) {
  S.axActive = e.ctrlKey || e.metaKey ? (S.axActive.includes(i) ? S.axActive.filter((x) => x !== i) : [...S.axActive, i].slice(-2)) : [i];
  const parts = [...new Set(S.axActive.flatMap((k) => S.axes[k].parts))];
  if (!$("axsel").checked && parts.length) select(parts); else renderAxes();
}
function axLines() {
  const idx = new Set([...($("axall").checked ? axListed().map((a) => a.i) : []), ...S.axActive]);
  const lines = [...idx].map((i) => { const a = S.axes[i]; return { axis: a.axis, origin_mm: a.origin_mm, length_mm: a.length_mm, active: S.axActive.includes(i), label: S.axActive.includes(i) ? `${axDia(a)} ${axDir(a)}` : "" }; });
  const sig = JSON.stringify(vwTab() === "axes" ? lines : []);
  if (sig !== S.axSig) { S.axSig = sig; api("/api/axes_show", { lines: vwTab() === "axes" ? lines : [] }); }
}
function axInfo() {
  const el = $("axinfo"), A = S.axActive.map((i) => S.axes[i]).filter(Boolean), kv = (k, v) => h("tr", {}, h("th", {}, k), h("td", {}, v));
  if (A.length === 2) {
    const [a, b] = A, dot = Math.min(1, Math.abs(a.axis.reduce((s, x, i) => s + x * b.axis[i], 0))), ang = (Math.acos(dot) * 180) / Math.PI;
    const w = b.origin_mm.map((x, i) => x - a.origin_mm[i]), c = [a.axis[1] * b.axis[2] - a.axis[2] * b.axis[1], a.axis[2] * b.axis[0] - a.axis[0] * b.axis[2], a.axis[0] * b.axis[1] - a.axis[1] * b.axis[0]];
    const cn = Math.hypot(...c), t = w.reduce((s, x, i) => s + x * a.axis[i], 0);
    const dist = cn < 1e-6 ? Math.hypot(...w.map((x, i) => x - t * a.axis[i])) : Math.abs(w.reduce((s, x, i) => s + x * c[i], 0)) / cn;
    el.replaceChildren(h("table", {}, kv("Measure", h("b", {}, "between the two axes")), kv("Angle", `${fmt(ang, 2)}°${ang < 0.5 ? " (parallel)" : Math.abs(ang - 90) < 0.5 ? " (square)" : ""}`),
      kv("Distance", `${fmt(dist, 2)} mm${ang < 0.5 ? " between the lines" : " (closest)"}`)));
  } else if (A.length === 1) {
    const a = A[0];
    el.replaceChildren(h("table", {}, kv("Axis", h("b", {}, `${axDia(a)} mm along ${axDir(a)}`)), kv("Direction", `(${a.axis.join(", ")})`),
      kv("Through", `(${a.origin_mm.join(", ")}) mm`), kv("Length", `${a.length_mm} mm of bores and shafts`),
      kv("Parts", a.parts.map((i) => label(S.byId.get(i) || { name: i })).join(", ")), jointsOn(a).length ? kv("Joint", jointsOn(a).join(", ")) : null));
  } else el.replaceChildren(h("span", { class: "vw-hint" }, `${axListed().length} axes`));
}
function axMenu(e, a) {
  const links = S.spec.links.map((L, k) => [L, k]).filter(([L]) => L.parent && L.joint);
  openMenu(e, h("div", { class: "t" }, `${axDia(a)} mm along ${axDir(a)}`), item("Select its parts", () => select(a.parts)), item("Isolate its parts", () => isolate(a.parts)),
    links.length ? h("div", { class: "t" }, "Use for the robot's joint") : h("div", { class: "t" }, "(no joints yet: Robot tab)"),
    ...links.map(([L, k]) => item(`→ ${L.joint.name} (${L.name})`, () => useAxis(a, k))));
}
function useAxis(a, k) {
  const J = S.spec.links[k].joint;
  J.axis = a.axis.map((x) => +x.toFixed(6)); J.origin_mm = a.origin_mm.map((x) => +x.toFixed(3));
  saveSpec(); renderAxes(); if (vwTab() === "robot") renderRobot();
}

// ---------------------------------------------------------------- the robot
let saveT = null;
function saveSpec(now) {
  clearTimeout(saveT);
  const go = async () => { const r = await api("/api/spec", { spec: S.spec, open_link: S.openLink }); S.spec = r.spec; renderTree(); };
  if (now) return go();
  saveT = setTimeout(go, 400);
}
function takeInto(k, ids) {
  const skip = $("skipsmall").checked;
  ids = ids.filter((i) => !(skip && (S.byId.get(i) || {}).kind === "small"));
  for (const L of S.spec.links) L.parts = L.parts.filter((i) => !ids.includes(i));
  S.spec.links[k].parts = [...new Set([...S.spec.links[k].parts, ...ids])];
  saveSpec(); renderRobot(); renderTree();
}
function dropParts(ids) { for (const L of S.spec.links) L.parts = L.parts.filter((i) => !ids.includes(i)); saveSpec(); renderRobot(); renderTree(); }
async function arrowsSync() { await api("/api/view", { op: "arrows", mode: vw.seg($("arrows")), open_link: S.openLink }); }

function renderRobot() {
  const el = $("links"); if (!el || !S.spec) return;
  $("rname").value = S.spec.name;
  const names = S.spec.links.map((L) => L.name), subs = [...new Set(S.parts.map((p) => segs(p)[1] || "(top)"))];
  el.replaceChildren(...S.spec.links.map((L, k) => {
    const open = S.openLink === k, mass = L.mass_kg ? `${L.mass_kg} kg typed` : `${fmt(L.parts.reduce((a, i) => a + ((S.byId.get(i) || {}).vol_cm3 || 0), 0) * (S.mats[L.material] || 2700) * 1e-6, 3)} kg`;
    const hd = h("div", { class: "hd", onclick: () => { S.openLink = open ? -1 : k; arrowsSync(); renderRobot(); } }, h("span", { class: "mc-dot", style: `background:${rgb(k)}` }), h("b", {}, L.name),
      h("span", { class: "vw-hint" }, `${L.parts.length} parts · ${mass}${L.parent ? ` · ${L.joint ? L.joint.type : ""} on ${L.parent}` : " · base"}`),
      h("span", { style: "flex: 1" }), S.spec.links.length > 1 ? h("button", { class: "mc-x", style: "visibility: visible", title: "remove this link", onclick: (e) => { e.stopPropagation(); removeLink(k); } }, "×") : null);
    if (!open) return h("div", { class: "mc-link" }, hd);
    const sel = new Set(S.sel), mine = S.sel.filter((i) => L.parts.includes(i)), by = new Map();
    for (const i of L.parts) { const p = S.byId.get(i); if (!p) continue; const g = segs(p).slice(1).join(" / ") || "(top)"; if (!by.has(g)) by.set(g, []); by.get(g).push(p); }
    const plist = h("div", { class: "mc-plist" }, ...[...by].flatMap(([g, ps]) => [
      h("div", { class: "g" }, h("span", { onclick: () => select(ps.map((p) => p.id)) }, `${g} (${ps.length})`), h("button", { class: "mc-x", onclick: () => dropParts(ps.map((p) => p.id)) }, "×")),
      ...ps.sort((a, b) => b.vol_cm3 - a.vol_cm3).map((p) => h("div", { class: "p" + (sel.has(p.id) ? " sel" : ""), onclick: (e) => select([p.id], e.ctrlKey || e.metaKey ? "toggle" : "set") },
        h("span", {}, label(p)), h("span", {}, `${fmt(p.vol_cm3)} cm³`), h("button", { class: "mc-x", onclick: (e) => { e.stopPropagation(); dropParts([p.id]); } }, "×")))]));
    const body = [
      h("div", { class: "vw-row" }, h("label", {}, "Name ", h("input", { type: "text", value: L.name, style: "width: 8em", onchange: (e) => renameLink(k, e.target.value) })),
        k ? h("label", {}, " on ", h("select", { onchange: (e) => { L.parent = e.target.value || null; saveSpec(); renderRobot(); } }, h("option", { value: "" }, "—"),
          ...names.filter((n) => n !== L.name).map((n) => h("option", { value: n, selected: n === L.parent }, n)))) : null),
      h("div", { class: "vw-row" },
        h("button", { class: "vw-btn small primary", disabled: !S.sel.length, title: "the selected parts into this link (out of any other)", onclick: () => takeInto(k, S.sel) }, `+ ${S.sel.length || ""} selected`),
        h("button", { class: "vw-btn small", disabled: !mine.length, onclick: () => dropParts(mine) }, `− ${mine.length || ""} selected`),
        h("button", { class: "vw-btn small", disabled: !L.parts.length, onclick: () => select(L.parts) }, "Select"),
        h("button", { class: "vw-btn small", disabled: !L.parts.length, onclick: () => isolate(L.parts) }, "Isolate"),
        h("select", { onchange: (e) => { const g = e.target.value; if (g) takeInto(k, S.parts.filter((p) => (segs(p)[1] || "(top)") === g).map((p) => p.id)); } },
          h("option", { value: "" }, "+ a sub-assembly…"), ...subs.map((g) => h("option", { value: g }, g)))),
      L.parts.length ? plist : h("div", { class: "vw-hint" }, "No parts: select them in the tree or the 3D view, then + selected."),
      h("div", { class: "vw-row" }, h("label", {}, "Material ", h("select", { onchange: (e) => { L.material = e.target.value; saveSpec(); renderRobot(); } },
        ...Object.keys(S.mats).map((m) => h("option", { value: m, selected: m === L.material }, m)))),
        h("label", {}, " mass kg ", h("input", { type: "number", step: "any", min: "0", value: L.mass_kg || "", placeholder: "from it", style: "width: 6em", onchange: (e) => { L.mass_kg = +e.target.value || null; saveSpec(); renderRobot(); } }))),
    ];
    if (L.parent && L.joint) body.push(jointBox(L, k));
    return h("div", { class: "mc-link open" }, hd, h("div", { class: "bd" }, ...body));
  }));
}
function jointBox(L, k) {
  const J = L.joint, pick = S.mode === `jax${k}`;
  const set = (fn) => { fn(); saveSpec(); renderRobot(); arrowsSync(); };
  const num = (key, w = 5.6) => h("input", { type: "number", step: "any", value: J[key], style: `width:${w}em`, onchange: (e) => set(() => { J[key] = +e.target.value; }) });
  const vec = (key, step) => [0, 1, 2].map((i) => h("input", { type: "number", step, value: +(+J[key][i]).toFixed(4), style: "width: 5.4em", title: "xyz"[i], onchange: (e) => set(() => { J[key][i] = +e.target.value; }) }));
  const pre = Object.entries(PRINCIPAL).find(([, v]) => v.every((x, i) => Math.abs(x - J.axis[i]) < 1e-6));
  const par = S.spec.links.find((x) => x.name === L.parent), mineP = new Set(L.parts), parP = new Set(par ? par.parts : []);
  const ranked = S.axes.map((a) => ({ a, m: a.parts.filter((i) => mineP.has(i)).length, p: a.parts.filter((i) => parP.has(i)).length }))
    .sort((x, y) => (y.m > 0 && y.p > 0) - (x.m > 0 && x.p > 0) || y.m + y.p - (x.m + x.p) || y.a.area_mm2 - x.a.area_mm2).slice(0, 40);
  const cur = S.axes.find((a) => onLine(a, J.axis, J.origin_mm));
  return h("div", { class: "mc-joint" + (pick ? " picking" : "") },
    h("div", { class: "vw-row" }, h("span", { class: "k" }, "Joint"), h("input", { type: "text", value: J.name, style: "width: 6em", onchange: (e) => set(() => { J.name = e.target.value; }) }),
      h("select", { onchange: (e) => set(() => { J.type = e.target.value; }) }, ...["revolute", "continuous", "prismatic", "fixed"].map((t) => h("option", { selected: t === J.type }, t)))),
    J.type !== "fixed" ? h("div", { class: "vw-row" }, h("span", { class: "k" }, "Detected"),
      h("select", { style: "flex: 1; min-width: 0", title: "the assembly's bores and shafts: ★ through this link's and its parent's parts", onchange: (e) => { const a = S.axes[+e.target.value]; if (a) useAxis(a, k); } },
        h("option", { value: "" }, cur ? `on: ${axDia(cur)} mm ${axDir(cur)} (${cur.parts.length} parts)` : "choose a detected axis…"),
        ...ranked.map(({ a, m, p }) => h("option", { value: a.i }, `${m && p ? "★ " : ""}${axDia(a)} · ${axDir(a)} · through (${a.origin_mm.map(Math.round).join(", ")})`)))) : null,
    J.type !== "fixed" ? h("div", { class: "vw-row" }, h("span", { class: "k" }, "Axis"),
      h("span", { class: "vw-seg" }, ...Object.entries(PRINCIPAL).map(([n, v]) => h("button", { class: pre && pre[0] === n ? "on" : "", onclick: () => set(() => { J.axis = [...v]; }) }, n.replace("-", "−")))),
      h("button", { class: "vw-btn small", title: "the other way round", onclick: () => set(() => { J.axis = J.axis.map((x) => (+x ? -x : 0)); }) }, "⇄ Flip")) : null,
    J.type !== "fixed" ? h("div", { class: "vw-row" }, h("span", { class: "k" }, "direction"), ...vec("axis", 0.001)) : null,
    h("div", { class: "vw-row" }, h("span", { class: "k" }, "point mm"), ...vec("origin_mm", 0.1)),
    h("div", { class: "vw-row" },
      h("button", { class: "vw-btn small" + (pick ? " primary" : ""), title: "click a bore, shaft or flange in the 3D view: the axis and its point are fitted to the faces", onclick: () => pickFaces(pick ? null : k) },
        pick ? "● picking: click faces in the 3D view (click here or Esc to stop)" : "Pick faces in the 3D view"),
      h("button", { class: "vw-btn small", disabled: !S.sel.length, title: "the point: the middle of the selected parts' boxes", onclick: () => set(() => { J.origin_mm = selMiddle(); }) }, "middle of the selection")),
    S.pickSay && pick ? h("div", { class: "mc-picking" }, S.pickSay) : null,
    J.type === "revolute" || J.type === "prismatic" ? h("div", { class: "vw-row" }, h("span", { class: "k" }, J.type === "revolute" ? "limits °" : "limits mm"), num("lower"), num("upper"),
      h("span", {}, J.type === "prismatic" ? " effort N " : " effort N·m "), num("effort", 4.5), h("span", {}, " speed "), num("velocity", 4)) : null,
    J.type === "continuous" ? h("div", { class: "vw-row" }, h("span", { class: "k" }, "effort"), num("effort", 4.5), h("span", {}, " speed "), num("velocity", 4)) : null,
    h("div", { class: "mc-now" }, h("b", {}, "➜ "), `axis (${J.axis.map((x) => fmt(x, 3)).join(", ")}) through (${J.origin_mm.map((x) => fmt(x)).join(", ")}) mm`, h("span", { class: "vw-hint" }, " · the orange arrow")));
}
function selMiddle() {
  const P = S.sel.map((i) => S.byId.get(i)).filter(Boolean);
  const lo = [0, 1, 2].map((i) => Math.min(...P.map((p) => p.bbox_mm[i]))), hi = [0, 1, 2].map((i) => Math.max(...P.map((p) => p.bbox_mm[i + 3])));
  return lo.map((x, i) => +((x + hi[i]) / 2).toFixed(2));
}
async function pickFaces(k) { S.pickSay = k === null ? "" : "click the faces of a bore, a shaft or a flange"; const r = await api("/api/pick", { link: k }); viewSync(r); renderRobot(); }
function renameLink(k, name) {
  const old = S.spec.links[k].name; name = (name || "").replace(/[^\w-]/g, "_") || old;
  for (const L of S.spec.links) if (L.parent === old) L.parent = name;
  S.spec.links[k].name = name; saveSpec(true).then(renderRobot);
}
function removeLink(k) {
  const L = S.spec.links[k];
  if (!confirm(`Remove the link ${L.name}? Its parts go back to no link.`)) return;
  S.spec.links.splice(k, 1);
  for (const x of S.spec.links) if (x.parent === L.name) x.parent = L.parent;
  S.openLink = Math.max(0, k - 1); saveSpec(true).then(renderRobot);
}

// ---------------------------------------------------------------- export
function showResult(job) {
  const el = $("result");
  if (job.state === "failed") { el.replaceChildren(h("h3", { class: "mc-bad" }, "Failed"), h("div", {}, job.error)); return; }
  const r = job.result, v = r.validation;
  el.replaceChildren(h("h3", { class: v.ok ? "mc-ok" : "mc-bad" }, v.ok ? "✓ every check passed" : "✗ some checks failed"),
    h("div", { class: "vw-hint" }, `${r.engine === "solidcraft" ? "SolidCraft" : "own engine"} · ${r.seconds} s · ${r.urdf_links} URDF links, ${r.urdf_joints} joints · ${r.mass_kg} kg in the URDF · ${v.compiled_mass_kg ?? "–"} kg compiled in MuJoCo (moving links)` +
      (r.matched != null ? ` · ${r.matched}/${r.parts} parts matched` : "")),
    h("table", { class: "vw-table" }, h("tbody", {}, ...v.checks.map((c) => h("tr", {}, h("td", { class: c.ok ? "mc-ok" : "mc-bad" }, c.ok ? "✓" : "✗"), h("td", {}, c.check), h("td", { class: "vw-hint" }, c.detail))))),
    r.warnings && r.warnings.length ? h("details", {}, h("summary", { class: "vw-hint" }, `${r.warnings.length} warnings`), ...r.warnings.slice(0, 30).map((w) => h("div", { class: "vw-hint" }, w))) : null,
    h("div", { class: "vw-hint" }, "URDF: ", h("code", {}, r.urdf)), h("div", { class: "vw-hint" }, "robot-studio: ", h("code", {}, `python -m worldstudio ${r.project.replace(/\/project\.yaml$/, "")}`)));
}

// ---------------------------------------------------------------- wiring
document.addEventListener("DOMContentLoaded", () => {
  for (const b of document.querySelectorAll("#viewbar [data-v]")) if (b.tagName === "BUTTON" && !b.closest(".vw-seg")) b.addEventListener("click", () => {
    const v = b.dataset.v;
    if (v === "isolate" && S.sel.length) isolate(S.sel); else if (v === "hide" && S.sel.length) hide(S.sel); else if (v === "showall") showAll(); else if (v === "zoom") zoom(S.sel.length ? S.sel : S.shown);
  });
  $("see").addEventListener("change", (e) => view("see", { on: e.target.checked }));
  $("colours").addEventListener("change", () => view("tint", { on: vw.seg($("colours")) === "link" }));
  $("arrows").addEventListener("change", arrowsSync);
  $("search").addEventListener("input", (e) => { S.q = e.target.value.trim().toLowerCase(); renderTree(); });
  for (const b of document.querySelectorAll(".mc-kind")) b.addEventListener("click", () => { S.kinds[b.dataset.k] = !S.kinds[b.dataset.k]; b.classList.toggle("on", S.kinds[b.dataset.k]); renderTree(); });
  $("expand").addEventListener("click", () => { const walk = (n) => { for (const c of n.kids.values()) { S.open.add(c.key); walk(c); } }; walk(S.root); renderTree(); });
  $("collapse").addEventListener("click", () => { S.open = new Set(topLevel()); renderTree(); });
  for (const id of ["mind", "axsmall"]) $(id).addEventListener("change", loadAxes);
  for (const id of ["axsel", "axall"]) $(id).addEventListener("change", renderAxes);
  const ex = () => api("/api/explode", { by: vw.seg($("exby")), amount: +$("examount").value, parts: +$("exparts").value });
  $("exby").addEventListener("change", ex); $("examount").addEventListener("input", ex); $("exparts").addEventListener("input", ex);
  $("rname").addEventListener("change", (e) => { S.spec.name = e.target.value; saveSpec(true); });
  $("fromsubs").addEventListener("click", async () => {
    if (S.spec.links.some((L) => L.parts.length) && !confirm("Replace the links with one a sub-assembly?")) return;
    const r = await api("/api/links_from_subs", { skip_small: $("skipsmall").checked }); S.spec = r.spec; S.openLink = 1; renderRobot(); renderTree();
  });
  $("autojoints").addEventListener("click", async () => { const r = await api("/api/auto_joints", { min_d_mm: +$("mind").value || 4 }); S.spec = r.spec; $("robotsay").textContent = r.said.join(" · "); renderRobot(); });
  $("addlink").addEventListener("click", () => {
    const k = S.spec.links.length; let n = `link${k}`; while (S.spec.links.some((L) => L.name === n)) n += "_";
    S.spec.links.push({ name: n, parts: [], material: "aluminium 6061-T6", mass_kg: null, parent: S.spec.links[k - 1].name,
      joint: { name: `j${k}`, type: "revolute", axis: [0, 0, 1], origin_mm: [0, 0, 0], lower: -180, upper: 180, effort: 10, velocity: 3 } });
    S.openLink = k; saveSpec(true).then(renderRobot);
  });
  $("masses").addEventListener("click", async () => {
    const r = await api("/api/masses", {});
    $("masstable").replaceChildren(h("table", { class: "vw-table" }, h("thead", {}, h("tr", {}, ...["link", "parts", "kg", "centre of mass mm", "Ixx Iyy Izz kg·m²"].map((t) => h("th", {}, t)))),
      h("tbody", {}, ...r.links.map((x) => h("tr", {}, h("td", {}, x.link), h("td", {}, x.parts), h("td", {}, x.mass_kg ?? "–"), h("td", {}, (x.com_mm || []).join(", ")),
        h("td", { title: (x.warnings || []).join("; ") }, (x.inertia_diag || []).join(", ") + ((x.warnings || []).length ? " ⚠" : "")))),
        h("tr", {}, h("td", {}, h("b", {}, "total")), h("td", {}), h("td", {}, h("b", {}, r.total_kg)), h("td", {}), h("td", {})))));
  });
  $("export").addEventListener("click", async () => {
    $("export").disabled = true; $("jobsay").textContent = "starting…";
    try { await api("/api/export", { engine: $("engine").value, runner: $("runner").value, chord: +$("chord").value, collision: $("collision").value }); }
    catch (e) { $("export").disabled = false; $("jobsay").textContent = ""; }
  });
  vw.onTab((t) => { axLines(); if (t === "robot") renderRobot(); if (t === "axes") renderAxes(); arrowsSync(); });
  vw.on("status", (d) => { say(d.text, d.loaded ? "ok" : ""); });
  vw.on("loaded", () => load());
  vw.on("view", (d) => {
    const was = S.sel.join(","); viewSync(d);
    if (S.sel.join(",") !== was) { renderAll(); if (S.sel.length === 1) reveal(S.sel[0]); }
  });
  vw.on("picked", (d) => {
    const L = S.spec.links[d.link]; if (!L) return;
    if (d.joint) L.joint = d.joint;
    const inf = d.info || {};
    S.pickSay = inf.kind === "cylinder" ? `picked: a bore or shaft Ø ${fmt(inf.radius_mm * 2)} mm, ${inf.faces} face${inf.faces > 1 ? "s" : ""}` : inf.kind === "plane" ? `picked: a flat flange (${inf.faces} face${inf.faces > 1 ? "s" : ""})` : "no bore, shaft or flange in these faces: click others";
    renderRobot();
  });
  vw.on("job", (d) => {
    if (d.state === "running") { $("jobsay").textContent = `${fmt(d.elapsed || 0, 0)} s · ${d.log || ""}`; return; }
    $("export").disabled = false; $("jobsay").textContent = d.state === "done" ? "done" : "failed"; showResult(d);
  });
  document.addEventListener("keydown", (e) => {
    const t = e.target; if (t && (t.isContentEditable || /^(INPUT|SELECT|TEXTAREA)$/.test(t.tagName)) || e.altKey || !S.loaded) return;
    const k = e.key.toLowerCase();
    if (k === "escape") { closeMenu(); if (S.mode && S.mode.startsWith("jax")) pickFaces(null); else if (S.sel.length) select([]); return; }
    if (e.ctrlKey || e.metaKey) { if (k === "a" && t.closest && t.closest("#tree")) { e.preventDefault(); select(S.parts.filter(visible).map((p) => p.id)); } return; }
    if (k === "h" && e.shiftKey) { e.preventDefault(); showAll(); } else if (k === "h" && S.sel.length) { e.preventDefault(); hide(S.sel); }
    else if (k === "i" && S.sel.length) { e.preventDefault(); isolate(S.sel); } else if (k === "f") { e.preventDefault(); zoom(S.sel.length ? S.sel : S.shown); }
  });
  load();
});
