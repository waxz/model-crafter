// The SolidCraft view: SolidCraft's web editor fills the window, model-crafter is one side panel on its right (docs/edit-in-place.md).
//   the editor opens the STEP as a design (.sc, made once on the server: /api/design), so a big assembly is there in seconds;
//   a part selected here is selected there and the other way round, hidden and isolated parts follow the page;
//   the joint panel moves the parts there, as joints of the editor's own that a checkpoint takes out again;
//   Update the robot (Create URDF does it by itself) sends only what changed: a STEP a changed part, a matrix a moved one.
// The editor tells nothing by itself: it is asked twice a second. The fast viewer (viser) stays underneath, one click away.
// Who worked in it last finds it open: it is started ahead of the click, behind the fast viewer, when there is memory for it (dkAhead).
// The FreeCAD view (dockfc.js) is the same view with FreeCAD in the frame: DK.ed says which of the two it is.
// panel.js gives S, h, put, api, cue, wait and the sc... helpers; it calls dkView, dkMove, dkSync, dkLoaded, dkEdit, dkLeave.
"use strict";

const DK = { ed: "sc", run: 0, on: false, win: null, ready: false, dirty: false, base: null, path: new Map(), id: new Map(), line: Promise.resolve(), waiting: 0, motion: null, q: null, sending: null, said: "" };
const dkKeeps = () => DK.ed === "fc" && S.fcnative;   // (FreeCAD on this machine: what was changed there outlives the page)
const dkName = () => (DK.ed === "fc" ? "FreeCAD" : "SolidCraft");
const dkRun = (cmd, args = {}) => scRun(cmd, args, DK);
const dkErr = (e) => String((e && e.message) || e).split("\n")[0].replace(/^invalid parameters for `[^`]*`: /, "");
function dkSay(text, busy) { DK.said = text; DK.busySay = !!busy; dkBar(); }
function dkDo(fn) {   // one thing at a time in the editor
  const run = DK.run;
  DK.waiting++;
  const p = DK.line.then(() => { if (DK.run !== run) throw new Error("closed"); return fn(); });
  DK.line = p.catch(() => {}).then(() => { DK.waiting--; });
  return p;
}

// ---------------------------------------------------------------- the frame, its bar
function dkShell(viewEl) {
  viewEl.append(h("div", { id: "dock", hidden: true }, h("div", { id: "dkhold" })));
  document.getElementById("vw-panel").prepend(h("div", { id: "dkbar" }));
  document.getElementById("vw-app").append(h("button", { id: "dkstrip", title: "show the model-crafter panel", onclick: () => dkFold(false) }, "◂ model-crafter"));
  $("dkbtn").addEventListener("click", () => dkOpen("sc")); $("fcbtn").addEventListener("click", () => dkOpen("fc"));
  window.addEventListener("beforeunload", (e) => { if ((DK.dirty && !dkKeeps()) || DK.keeping || DK.sending) e.preventDefault(); });
  setInterval(dkTick, 500);
  for (const t of ["pointermove", "pointerdown", "wheel", "keydown"]) window.addEventListener(t, () => { DK.touched = Date.now(); }, { capture: true, passive: true });
  dkAheadSoon();
}
function dkSide(on) {   // one side panel: the ribbon, the workflow, the bars and the cue line go into it, and back (the frames stay where they are: moved, they would load again)
  const app = document.getElementById("vw-app"), panel = document.getElementById("vw-panel"), view = document.getElementById("vw-view"), root = document.body;
  if (root.classList.contains("mc-side") === on) return;
  const bars = [$("isobar"), $("exbar"), $("pickbar"), $("simbar")];
  root.classList.toggle("mc-side", on);
  if (on) {
    panel.prepend($("ribbon"), $("dkbar"), $("flow"), ...bars); panel.append($("cue"));
    DK.wide = root.style.getPropertyValue("--vw-panel");
    root.style.setProperty("--vw-panel", `${Math.max(300, Math.min(window.innerWidth - 220, Number(localStorage.getItem("mc-side-width")) || 380))}px`);
  } else {
    dkFold(false); root.insertBefore($("ribbon"), app); root.insertBefore($("flow"), app); root.append($("cue")); view.append(...bars);
    root.style.setProperty("--vw-panel", DK.wide);
  }
}
function dkFold(on) { document.body.classList.toggle("mc-folded", on); }
function dkBar() {
  const n = DK.changes ? DK.changes.length : 0;
  for (const [id, ed, name] of [["dkbtn", "sc", "SolidCraft"], ["fcbtn", "fc", "FreeCAD"]]) $(id).textContent = `✎ ${name}${DK.dirty && DK.ed === ed ? " •" : ""}`;
  $("dkbtn").classList.toggle("ahead", DK.ed === "sc" && !DK.on && !!(DK.ready || DK.loading)); $("dkbtn").dataset.ahead = DK.ready ? "open" : "opening…";
  $("dkbar").classList.toggle("busy", !!DK.busySay);
  put($("dkbar"), h("span", { id: "dksay", title: DK.said }, DK.said || (n ? `${n} change${n > 1 ? "s" : ""} not in the robot yet` : DK.ready ? "The robot is up to date" : "")),
    DK.closed || (!DK.ready && !DK.loading) ? h("button", { class: "vw-btn small primary", id: "dkagain", onclick: () => dkLoad() }, "Open it again") : h("button", { class: "vw-btn small primary", id: "dksync", disabled: !DK.ready || !DK.dirty || !!DK.sending, title: "the changed parts put into the assembly, the links kept (Create URDF does it by itself)", onclick: () => dkSync() }, "Update the robot"),
    DK.ed === "fc" ? h("button", { class: "vw-btn small", id: "fcedit", disabled: !DK.ready || !!DK.sending || S.sel.length !== 1, title: "the selected part made editable where it is: sketches, pockets, fillets work on it", onclick: () => fcEdit() }, "Edit this part") : null,
    h("button", { class: "vw-btn small", id: "dkoff", title: "back to the fast 3D view; the editor stays as it is", onclick: () => dkShow(false) }, "Fast viewer"),
    h("button", { class: "vw-btn small", id: "dkhide", title: "fold the panel away: only the editor", onclick: () => dkFold(true) }, "▸"));
}
function dkOpen(ed) {   // which editor: one at a time
  if (ed !== DK.ed && (DK.win || DK.loading)) {
    if (DK.sending || DK.keeping) { cue("The changes are still being put into the robot."); return; }
    if (DK.dirty && !dkKeeps() && !confirm(`What was changed in the ${dkName()} view is not in the robot yet and is lost. Switch all the same?`)) return;
    dkEnd();
  }
  DK.ed = ed; dkShow(true);
}
function dkShow(on) {
  if (on && (!S.loaded || $("sced"))) { cue("The file is still being read."); return; }
  const why = on && !DK.win && (DK.ed === "fc" ? fcWhyNot() : scWhyNot() || (S.solidcraft ? "" : "The SolidCraft view needs SolidCraft's command line: python tools/get_solidcraft.py --cli"));
  if (why) { cue(why); return; }
  DK.on = on;
  if (on) localStorage.setItem("mc-editor", DK.ed);
  $("dock").hidden = false; $("dock").classList.toggle("off", !on);   // (off: behind the viewer, still drawn, so it answers)
  dkSide(on);
  $("hud").hidden = on;
  if (on) { if (!DK.win && !DK.loading) dkLoad(); else { dkView(); dkMove(); } if (DK.ready && DK.unseen) { DK.unseen = false; dkDo(() => dkRun("view.fit")).catch(() => {}); } }
  if (S.dlg && S.dlg.kind === "edit") renderDialog();
  dkBar();
}
function dkLeave(what) { if (DK.on) { dkShow(false); cue(`${what} in the fast viewer: switched to it. ✎ ${dkName()} over the view goes back.`); } }
function dkEnd() {
  fcEnd();
  DK.run++; Object.assign(DK, { win: null, ready: false, loading: false, dirty: false, changes: null, base: null, motion: null, closed: false, line: Promise.resolve(), waiting: 0, handle: null, taking: null, selHere: "", selThere: "", shown: "" });
  put($("dkhold"));
}
// ---- started ahead of the click: most of the 17 s (reBot) are the editor's own start and drawing, which nothing outside it makes shorter
const DK_AHEAD = 6, DK_MAKE = 9;   // GB of free memory: the editor with the reBot is 2 GB, the design made on the server 3.4
function dkAheadSoon() { clearTimeout(DK.soon); DK.soon = setTimeout(dkAhead, 2000); }
async function dkAhead() {
  const no = () => DK.win || DK.loading || DK.on || localStorage.getItem("mc-editor") !== "sc";
  if (no()) return;
  if (!S.loaded || document.hidden || $("sced")) { dkAheadSoon(); return; }
  if (scWhyNot() || !S.solidcraft) return;
  try {
    const { gb } = await vw.api("/api/room"), d = await vw.api("/api/design");
    if (gb === null || gb < (d.state === "ready" ? DK_AHEAD : DK_MAKE) || d.state === "failed" || no() || !S.loaded) return;
  } catch (e) { return; }   // (an older server, or a file being opened: at the click, as before)
  DK.ed = "sc"; $("dock").hidden = false; $("dock").classList.add("off");
  dkLoad(true);
}
async function dkStill(ok) {   // until nobody works on the page (opening the design holds it for some seconds), or the view was asked for
  while (ok() && !DK.on && (document.hidden || S.editing || (S.sim && S.sim.running) || Date.now() - (DK.touched || 0) < 3000)) await wait(250);
}
async function dkLoad(ahead) {
  dkEnd(); DK.loading = true; DK.unseen = !!ahead;
  if (DK.ed === "fc") return fcLoad();
  const run = DK.run, ok = () => DK.run === run;
  let at = document.activeElement;
  const back = () => { if (DK.on || document.activeElement.tagName !== "IFRAME") return; window.focus(); document.activeElement.blur(); if (at && at.isConnected && at.tagName !== "IFRAME") at.focus({ preventScroll: true }); };   // (the editor takes the keyboard)
  try {
    dkSay("Looking for the design…", true);
    let d = await vw.api("/api/design");
    if (d.state !== "ready" || !d.kept) {
      d = await vw.api("/api/design", {});
      while (ok() && d.state === "running") { dkSay(`${d.log}. Once for this STEP (35 MB: about 2 minutes); the fast viewer works meanwhile.`, true); await wait(1000); d = await vw.api("/api/design"); }
      if (ok() && d.state !== "ready") throw new Error(d.log || "the design could not be made");
    }
    if (!ok()) return;
    dkSay("Starting the editor…", true);
    const bytes = fetch("/api/design_file").then((r) => { if (!r.ok) throw new Error(`the design could not be read (${r.status})`); return r.blob(); });
    bytes.catch(() => {});
    const frame = h("iframe", { id: "dkframe", title: "SolidCraft" });
    put($("dkhold"), frame);
    await scStart(frame, DK);
    const keys = DK.win.document.activeElement; back();   // (keys: where the editor listens to the keyboard)
    const file = await scHand(await bytes, `${$("file").textContent.replace(/\.[^.]*$/, "").replace(/[^\w\-.]/g, "_")}.sc`, DK);
    dkSay("Opening the design: the page stands still for some seconds when it is big…", true);
    if (ahead) await dkStill(ok);
    if (!ok()) return;
    if (document.activeElement.tagName !== "IFRAME") at = document.activeElement;
    await wait(150);
    if (DK.win.document.activeElement !== keys && keys && keys.focus) { DK.win.focus(); keys.focus(); await wait(100); }
    await scAsk(file, DK);
    await scUntil("the design did not open", async () => {   // (told by its bodies; while it opens, the editor refuses commands)
      try { return (await DK.win.solidcraft.inspect()).bodies.length > 0 && !!(await dkRun("component.list", { compact: true })); } catch (e) { return false; }
    }, 180, DK);
    await scEscape(DK);
    dkPaths(d);
    DK.base = await dkSnap();
    await dkPrints(DK.base);
    DK.doc = (await dkRun("document.revision")).document_id;
    await dkRun("view.fit").catch(() => {});
    if (!ok()) return;
    back(); if (DK.on) DK.unseen = false;
    DK.loading = false; DK.ready = true; DK.shown = dkSig(S.parts.map((p) => p.id));
    dkSay(""); dkView(); dkMove();
    if (DK.on) cue(d.missing.length ? `Not found in the design, so not to be selected or edited there: ${d.missing.slice(0, 6).join(", ")}` : "Edit the shapes in the view; the panels work beside it. Create URDF takes the changes along.");
  } catch (e) { if (ok() && !DK.on) { dkEnd(); dkBar(); } else if (ok()) { DK.loading = false; dkSay(`Not opened: ${dkErr(e)}`); } }
}
function dkPaths(d) {
  DK.path = new Map(Object.entries(d.paths).map(([i, p]) => [+i, p]));
  DK.id = new Map([...DK.path].map(([i, p]) => [p.join(), i]));
}

// ---------------------------------------------------------------- what is in the editor: its parts (the placements that have bodies)
const dkMul = (A, B) => A.map((_, c) => A.map((__, r) => A[0].reduce((s, ___, k) => s + A[k][r] * B[c][k], 0)));   // (column by column, as the editor gives them)
const DK_I = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
function dkInv(T) {   // a rigid placement's inverse
  const R = [0, 1, 2].map((c) => [0, 1, 2].map((r) => T[r][c]).concat(0));   // (its columns: T's rows)
  const t = [0, 1, 2].map((r) => -(R[0][r] * T[3][0] + R[1][r] * T[3][1] + R[2][r] * T[3][2]));
  return [...R, [...t, 1]];
}
async function dkSnap() {
  const [cl, bf, ins] = await Promise.all([dkRun("component.list"), dkRun("model.body_features"), DK.win.solidcraft.inspect()]);
  const comp = new Map(cl.components.map((q) => [q.id, q])), made = new Map(ins.timeline.filter((t) => t.type !== "BaseFeature").map((t) => [t.id, t.ms]));
  const own = new Map(bf.bodies.map((b) => [b.body, b.features.map((f) => f.id).filter((i) => made.has(i))]));   // (what was done to it here)
  const parts = new Map(), names = new Map();
  const add = (key, path, occs, q, bodies, W) => {
    const x = { key, path, occs, comp: q.id, name: q.name, bodies, W, own: bodies.some((b) => (own.get(b) || []).length > 0) };
    x.sig = JSON.stringify(bodies.map((b) => [b, own.get(b) || []]));
    x.when = JSON.stringify(bodies.map((b) => (own.get(b) || []).map((i) => made.get(i))));   // (worked out again: another time; the shape may be the same)
    parts.set(key, x);
  };
  const walk = (q, path, occs, W) => {
    if (q.bodies.length && path.length) add(path.join(), path, occs, q, q.bodies, W);
    for (const o of q.children) walk(comp.get(o.component), [...path, o.id], [...occs, o.name], dkMul(W, o.transform || DK_I));
  };
  const root = comp.get(0);
  for (const b of root.bodies) { add(`root:${b}`, [`root:${b}`], [], { id: `root:${b}`, name: b }, [b], DK_I); }
  walk(root, [], [], DK_I);
  const first = new Set();
  for (const x of parts.values()) {   // (a body's name there: its own at the part's first placement, with the path at the others)
    x.there = x.bodies.map((b) => (first.has(x.comp) ? `${b} (${x.occs.join("/")})` : b)); first.add(x.comp);
    for (const b of x.there) names.set(b, x.key);
  }
  return { parts, names };
}
async function dkMeasure(x) {
  const r = x.path.length === 1 && String(x.path[0]).startsWith("root:") ? await dkRun("component.properties", { component: 0, descendants: false }) : await dkRun("occurrence.properties", { occurrence: x.path[x.path.length - 1], path: x.path, descendants: false });
  return r.bodies.filter((b) => !x.key.startsWith("root:") || b.name === x.name);
}
async function dkPrint(x) {   // a part's shape in a few numbers, where it is or not
  const inv = dkInv(x.W);
  return JSON.stringify((await dkMeasure(x)).map((b) => { const c = b.center_of_mass || [0, 0, 0], I = b.inertia_g_mm2 || [[0], [0, 0], [0, 0, 0]];
    const at = [0, 1, 2].map((r) => inv[0][r] * c[0] + inv[1][r] * c[1] + inv[2][r] * c[2] + inv[3][r]);
    return [(+b.volume_mm3 || 0).toFixed(3), (+b.area_mm2 || 0).toFixed(3), ...at.map((v) => (Math.abs(v) < 5e-5 ? 0 : v).toFixed(4)), (I[0][0] + I[1][1] + I[2][2]).toPrecision(6)]; }));
}
async function dkPrints(snap, base) {   // base: only the parts it cannot tell apart without
  const one = new Map();   // (a part placed many times is measured once)
  for (const x of snap.parts.values()) {
    const b = base && base.parts.get(x.key);
    if (!x.own || (base && !(b && b.sig === x.sig && b.when !== x.when))) continue;
    if (!one.has(x.comp)) one.set(x.comp, await dkPrint(x));
    x.print = one.get(x.comp);
  }
  return snap;
}
const dkMoved = (A, B) => A.some((c, i) => c.some((v, r) => Math.abs(v - B[i][r]) > (i === 3 ? 1e-4 : 1e-7)));
const dkOther = (b, n) => (b.sig === n.sig && b.when === n.when ? false : b.print && n.print ? b.print !== n.print : b.sig !== n.sig);
function dkDiff(base, now) {
  const out = [];
  for (const [key, b] of base.parts) {
    const n = now.parts.get(key);
    if (!n) { out.push({ what: "gone", x: b }); continue; }
    if (dkOther(b, n)) out.push({ what: "changed", x: n }); else if (dkMoved(b.W, n.W)) out.push({ what: "moved", x: n, from: b });
  }
  for (const [key, n] of now.parts) if (!base.parts.has(key)) out.push({ what: "new", x: n });
  return out;
}

// ---------------------------------------------------------------- the selection and the parts shown, both ways
const dkSig = (ids) => [...ids].sort((a, b) => a - b).join();
function dkView() {   // (the page's selection or its shown parts may have changed)
  if (DK.ed === "fc") return fcView();
  if (!DK.on || !DK.ready) return;
  const sel = dkSig(S.sel), shown = dkSig(S.shown);
  if (sel !== DK.selHere) {
    DK.selHere = sel;
    const items = S.sel.map((i) => DK.path.get(i)).filter((p) => p && typeof p[0] === "number").map((path) => ({ type: "occurrence", path }));
    dkDo(async () => { await dkRun(...(items.length ? ["select.set", { items }] : ["select.clear"])); DK.selThere = dkItems(await dkRun("selection.get", { detail: false })); }).catch((e) => dkSay(dkErr(e)));
  }
  if (shown !== DK.shown) {
    const all = S.shown.length >= S.parts.filter((p) => p.meshed).length, paths = S.shown.map((i) => DK.path.get(i)).filter((p) => p && typeof p[0] === "number");
    DK.shown = shown;
    dkDo(() => dkRun("browser.visibility", all ? { visible: true, unisolate: true } : { visible: true, isolate: true, paths })).catch((e) => dkSay(dkErr(e)));
  }
}
const dkItems = (r) => JSON.stringify(r.items.map((i) => [i.type, i.name, i.body, i.path, i.index, i.point]));
async function dkTick() {
  if (DK.ed === "fc") return fcTick();
  if (!DK.on || !DK.ready || DK.waiting || DK.sending || document.hidden) return;
  try {
    await dkDo(async () => {
      const r = await dkRun("selection.get", { detail: false }), sig = dkItems(r);
      if (sig !== DK.selThere) {
        DK.selThere = sig;
        const ids = new Set(), names = (DK.now || DK.base).names;
        for (const it of r.items) {
          if (it.path) { const k = it.path.join(); for (const [key, i] of DK.id) if (key === k || key.startsWith(k + ",")) ids.add(i); }
          else { const i = DK.id.get(names.get(it.type === "body" ? it.name : it.body)); if (i !== undefined) ids.add(i); }
        }
        const here = dkSig(ids);
        if (here !== dkSig(S.sel)) { DK.selHere = here; await select([...ids]); }   // (kept: it is not sent back, or a picked face would become its part)
      }
      if (DK.motion) return;
      const rev = await dkRun("document.revision");
      if (rev.document_id !== DK.doc) { DK.closed = !(await dkRun("document.list")).documents.some((q) => q.document_id === DK.doc); dkSay(DK.closed ? "The robot's design was closed in the editor" : "Another design is open in the editor: go back to the robot's tab"); return; }
      if (/^Another design/.test(DK.said)) dkSay("");
      if (rev.revision === DK.rev) return;
      DK.now = await dkPrints(await dkSnap(), DK.base); DK.rev = rev.revision;
      dkTell(dkDiff(DK.base, DK.now));
    });
  } catch (e) { /* closed, or busy with a command of its own: asked again */ }
}
function dkTell(changes) {
  DK.changes = changes; DK.dirty = changes.length > 0; dkBar();
  if (S.dlg && S.dlg.kind === "edit") renderDialog();
}
const dkPart = (x) => { const i = DK.id.get(x.key); return i !== undefined && S.byId.get(i) ? label(S.byId.get(i)) : x.name; };
function dkBody() {
  const c = DK.changes || [], say = { changed: "shape changed", moved: "moved", gone: "deleted", new: "new part" };
  return grp(`The ${dkName()} view`, h("div", {}, c.length ? "Not in the robot yet:" : "The robot has every change made in the view."),
    c.length ? h("table", { class: "vw-table" }, ...c.slice(0, 40).map((q) => h("tr", {}, h("td", {}, dkPart(q.x)), h("td", {}, say[q.what])))) : null,
    c.length > 40 ? h("div", { class: "vw-hint" }, `and ${c.length - 40} more`) : null,
    row(h("button", { class: "vw-btn small primary", disabled: !DK.ready || !DK.dirty || !!DK.sending, onclick: () => dkSync() }, "Update the robot")),
    h("div", { class: "vw-hint" }, DK.ed === "fc" ? fcHint() : "Only the changed parts are sent; Create URDF does it by itself. To move a part of the assembly, unlock it first (right click on its assembly → Unlock Contents). New parts are in no link yet."));
}

// ---------------------------------------------------------------- the changes into the robot: the next STEP version, the design kept open
async function dkFile(blob, name) { return (await sendChunks(new File([blob], name), { keep: true }, () => {})).path; }
async function dkSync() {   // -> true: the robot has everything that is in the view
  if (!DK.ready) return true;
  if (DK.sending) { cue("The changes are being put into the robot."); return false; }
  let done, fail;
  DK.sending = { wait: new Promise((y, n) => { done = y; fail = n; }) };
  Object.assign(DK.sending, { done, fail }); DK.sending.wait.catch(() => {});
  const was = DK.on;
  try {
    if (DK.motion) { await sim("off"); DK.q = null; }
    await saveSpec(true);
    if (!was) dkShow(true);
    const sent = await dkDo(async () => {
      if (DK.ed === "fc") return fcTake();
      if (DK.motion) await dkMotionOff();
      if ((await dkRun("document.revision")).document_id !== DK.doc) throw new Error("the robot's design is not the one open in the editor");
      dkSay("Looking for what changed…", true);
      const now = await dkSnap(); await dkPrints(now);
      const list = dkDiff(DK.base, now);
      if (!list.length) { DK.base = now; return null; }
      const out = { changed: [], moved: [], deleted: [], added: [] }, id = (x) => { const i = DK.id.get(x.key); if (i === undefined) throw new Error(`${x.name} is not a part of the robot's STEP: it cannot be updated from here`); return i; };
      let k = 0;
      for (const { what, x, from } of list) {
        if (what === "gone") { out.deleted.push(id(x)); continue; }
        if (what === "moved") { const M = dkMul(x.W, dkInv(from.W)); out.moved.push({ id: id(x), matrix: [0, 1, 2].map((r) => [0, 1, 2, 3].map((c) => M[c][r])) }); continue; }
        const i = what === "new" ? null : id(x);
        dkSay(`Taking the changed parts: ${++k}…`, true);
        const [, blob] = await scGrab("file.export_step", { path: "/downloads/part.step", bodies: x.there }, DK);
        const step = await dkFile(blob, `view-${k}.step`);
        if (what === "changed") { out.changed.push({ id: i, step }); continue; }
        const m = await dkMeasure(x), box = (f, g) => [0, 1, 2].map((a) => g(...m.map((b) => b.bbox[f][a])));
        if (!m.length) throw new Error(`${x.name} could not be measured`);
        out.added.push({ name: x.name, step, path: x.path, bbox: [...box("min", Math.min), ...box("max", Math.max)], volume_mm3: m.reduce((s, b) => s + (b.volume_mm3 || 0), 0) });
      }
      dkSay("Saving the design…", true);
      const [, design] = await scGrab("file.save_as", { path: "/downloads/design.sc" }, DK, 60);
      return { now, out, design };
    });
    if (!sent) { dkTell([]); dkSay(""); return true; }
    dkSay("Putting the changes into the assembly…", true);
    await vw.api("/api/design_sync", { path: $("file").title, ...sent.out });
    const how = await DK.sending.wait;
    if (DK.ed === "fc") await fcTaken(); else { DK.base = sent.now; DK.rev = null; }
    dkTell([]);
    if (how !== "same" && DK.ed !== "fc") {
      dkPaths(await vw.api("/api/design"));
      DK.selHere = dkSig(S.sel); DK.shown = dkSig(S.shown);
      DK.keeping = true;   // (in the background; closing the page meanwhile costs the conversion again)
      dkSave(sent.design).finally(() => { DK.keeping = false; }).catch((e) => cue(`The design was not kept (${dkErr(e)}): it is made again when the view is opened next.`));
    }
    dkSay("");
    if (how !== "same" && S.diff && S.diff.given.length) cue(`⚠ Mass or inertia of ${S.diff.given.join(", ")} was given by hand and does not follow the new shape: check it (Mass, or Create URDF → Inertia).`);
    return true;
  } catch (e) { dkSay(`Not updated: ${dkErr(e)}`); cue(`The robot was not updated: ${dkErr(e)}`); return false; } finally { DK.sending = null; if (!was && DK.on) dkShow(false); dkBar(); }
}
async function dkSave(blob) {
  const CH = 3 << 20, n = Math.max(1, Math.ceil(blob.size / CH)), path = $("file").title, sender = newSender();
  for (let k = 0; k < n; k++) {
    const b = new Uint8Array(await blob.slice(k * CH, (k + 1) * CH).arrayBuffer());
    let bin = ""; for (let i = 0; i < b.length; i += 32768) bin += String.fromCharCode.apply(null, b.subarray(i, i + 32768));
    await vw.api("/api/design_save", { path, index: k, count: n, sender, data: btoa(bin) });
  }
}
function dkEdit(d) {   // (the server's edit, as it goes)
  if (!DK.sending) return;
  if (d.state === "running") dkSay(`${d.log[0].toUpperCase()}${d.log.slice(1)}…`, true);
  else if (d.state === "failed") DK.sending.fail(new Error(d.log));
  else if (d.nothing) DK.sending.done("same");
  else dkSay("Reading the new version: the changed parts are meshed again…", true);
}
function dkLoaded(d) {   // (a file was opened)
  if (DK.sending) { if (d.failed) DK.sending.fail(new Error(d.failed)); else DK.sending.done("new"); return; }
  if (!DK.win && !DK.loading) { dkAheadSoon(); return; }
  dkEnd();   // (another version, not from here: its design is opened)
  if (DK.on) dkLoad(); else { dkBar(); dkAheadSoon(); }
}

// ---------------------------------------------------------------- the joints moved: joints of the editor's own, for as long as the robot is moved
function dkMove() {   // (the simulator's newest positions)
  if (DK.ed === "fc") return fcMove();
  const st = S.sim;
  if (!DK.on || !DK.ready || DK.sending || !st) return;
  DK.q = st.running ? new Map(st.joints.map((j) => [j.name, j.q])) : null;
  if (DK.moving) return;
  if (!DK.motion && !(DK.q && [...DK.q.values()].some((q) => Math.abs(q) > 1e-6))) return;
  DK.moving = true;
  dkDo(async () => {
    if (!DK.motion) await dkMotionOn();
    for (let going = true; going && DK.q;) {
      going = false;
      for (const [name, j] of DK.motion.joints) {
        const q = DK.q && DK.q.get(name);
        if (q == null || Math.abs(q - j.at) < 0.02) continue;
        await dkRun("joint.drive", { joint: j.id, value: q, quiet: true }); j.at = q; going = true;
      }
    }
    if (!DK.q) await dkMotionOff();
  }).catch((e) => { if (dkErr(e) !== "closed") dkSay(`The joints: ${dkErr(e)}`); }).finally(() => { DK.moving = false; });
}
async function dkMotionOn() {
  const L = S.spec.links, by = new Map(L.map((l) => [l.name, l])), occ = (l) => l.parts.map((i) => DK.path.get(i)).filter((p) => p && typeof p[0] === "number").map((p) => p[p.length - 1]);
  const body = (l) => { for (let k = 0; l && k < 99; k++) { const o = occ(l); if (o.length) return o[0]; l = by.get(l.parent); } return null; };
  dkSay("Making the joints…", true);
  const before = await dkPrints(await dkSnap()), checkpoint = (await dkRun("edit.checkpoint")).checkpoint, joints = new Map(), ids = [];
  DK.motion = { before, checkpoint, joints, ids };
  try {
    const all = (await dkRun("component.list")).components;   // (what was imported is held together at its top; a refusal shows a notice in the editor, so only those)
    for (const o of all.find((q) => q.id === 0).children) if (all.find((q) => q.id === o.component).children.length) await dkRun("component.unlock", { component: o.component }).catch(() => {});
    for (const l of L) { const o = [...new Set(occ(l))]; if (o.length > 1) ids.push(...(await dkRun("joint.rigid_group", { occurrences: o })).joints); }
    const base = body(L.find((l) => !l.parent) || L[0]);
    if (base != null) await dkRun("occurrence.ground", { occurrence: base, grounded: true });
    for (const l of L) {
      const J = l.joint, a = l.parent && body(by.get(l.parent)), b = occ(l)[0];
      if (!l.parent || !J || a == null || b == null || a === b) continue;
      const kind = { prismatic: "slider", fixed: "rigid" }[J.type] || "revolute";
      const r = await dkRun("joint.as_built", { type: kind, a, b, at: { occurrence: b, point: J.origin_mm, z: J.axis }, quiet: true });
      ids.push(r.joint); if (kind !== "rigid") joints.set(J.name, { id: r.joint, at: 0 });
    }
    await dkRun("browser.visibility", { visible: false, folder: "joints" }).catch(() => {});   // (their marks cover the parts)
    dkSay("The robot is moved: press As Built before you edit shapes");
  } catch (e) { await dkMotionOff(); DK.q = null; throw e; }
}
async function dkMotionOff() {   // the design as it was before the joints; with an edit made meanwhile: only the joints out
  const m = DK.motion, now = await dkPrints(await dkSnap(), m.before), a = m.before.parts, b = now.parts;
  if (a.size === b.size && [...a].every(([k, x]) => b.has(k) && !dkOther(x, b.get(k)))) await dkRun("edit.restore_checkpoint", { checkpoint: m.checkpoint });
  else {
    for (const j of m.joints.values()) if (j.at) await dkRun("joint.drive", { joint: j.id, value: 0, quiet: true });
    await Promise.all(m.ids.map((j) => dkRun("joint.delete", { joint: j }).catch(() => {})));
  }
  DK.motion = null; DK.rev = null; dkSay("");
}
function dkFit(op) {
  if (DK.ed === "fc") return fcFit(op);
  if (!DK.ready) return Promise.resolve();
  if (op === "fit") return dkDo(() => dkRun("view.fit")).catch(() => {});
  cue("Turn and zoom in the SolidCraft view itself: its view cube is at the top right."); return Promise.resolve();
}
