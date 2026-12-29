// The FreeCAD view: as the SolidCraft view (dock.js, whose panel, bar and state DK it uses), with FreeCAD in the frame.
//   FreeCAD opens the robot's STEP itself (nothing is made beforehand), repeated parts as links; it is asked by messages
//   (freecad_bridge.js there passes them to freecad_view.py, which runs in FreeCAD's own Python);
//   Edit this part makes the selected part a Body where it is: sketches, pockets, fillets work on it;
//   With tools/get_freecad_native.py's FreeCAD (S.fcnative) it runs on this machine: the frame shows its window (freecad_native.html), the
//   requests go to the server (/api/freecad), and it is still there after a reload of the page. ?fcweb in the address: the browser's all the same.
//   Update the robot (Create URDF does it by itself) sends what changed, the way the SolidCraft view does (/api/design_sync).
"use strict";

const fcErr = (e) => String((e && e.message) || e).split("\n")[0];
async function fcAsk(m) {   // the same request to the FreeCAD on this machine
  if (!DK.win) throw new Error("closed");
  const run = DK.run, over = (v) => { if (DK.run !== run) throw new Error("closed"); return v; };
  if (m.mc === "call") return over((await vw.api("/api/freecad", { fn: m.fn, args: m.args || {} })).value);
  if (m.mc === "get") { const r = await fetch(`/api/freecad_file?path=${encodeURIComponent(m.path)}`); if (!r.ok) throw new Error(`a changed part could not be read (${r.status})`); return over(await r.arrayBuffer()); }
  throw new Error("unknown request");
}
function fcSend(m, seconds = 60, move = []) {   // a request to the frame -> its answer
  if (S.fcnative) return fcAsk(m);
  const win = DK.win, id = ++FC.n;
  if (!win) return Promise.reject(new Error("closed"));
  return new Promise((yes, no) => {
    const t = setTimeout(() => { FC.asked.delete(id); no(new Error(`FreeCAD does not answer (${seconds} s)`)); }, seconds * 1000);
    FC.asked.set(id, { yes, no, t });
    win.postMessage({ ...m, id }, location.origin, move);
  });
}
const FC = { n: 0, asked: new Map(), up: null };
const fcCall = (fn, args = {}, seconds = 60) => fcSend({ mc: "call", fn, args }, seconds);
const fcPut = (path, data) => fcSend({ mc: "put", path, data }, 60, [data]);
window.addEventListener("message", (e) => {
  const d = e.data;
  if (DK.ed !== "fc" || !DK.win || e.source !== DK.win || e.origin !== location.origin || !d) return;
  if (d.mc === "screen") { if (d.up && FC.up) FC.up(1); else if (!d.up && DK.ready) vw.api("/api/freecad", { fn: "tick" }).catch((x) => { if (DK.ready) { DK.closed = true; DK.ready = false; dkSay(`FreeCAD ended: ${fcErr(x)}`); } }); }
  else if (d.fcweb === "ready" && FC.up) FC.up(1);
  else if (d.mc === "refused" && FC.up) FC.up(String(d.why));
  else if (d.mc === "answer") { const q = FC.asked.get(d.id); if (q) { FC.asked.delete(d.id); clearTimeout(q.t); if (d.ok) q.yes(d.value); else q.no(new Error(d.error)); } }
  else if (d.mc === "save" || d.fcweb === "saved") { if (DK.dirty) dkSync(); else cue("The robot has every change already."); }   // (Ctrl + S in FreeCAD)
});
function fcWhyNot() {
  if (S.fcnative) return "";
  if (S.fcweb === undefined) return "This model-crafter was started before it had the FreeCAD view: stop it (Ctrl + C), start it again, then reload the page.";
  if (!S.fcweb) return "FreeCAD for the browser is not installed here: python tools/get_freecad.py, then reload the page.";
  if (!window.isSecureContext) return "FreeCAD runs in the browser only on a localhost or an https address.";
  const m = /Chrom(?:e|ium)\/(\d+)/.exec(navigator.userAgent);
  if (!m || +m[1] < 137) return "The FreeCAD view needs Chrome or Edge 137 or newer.";   // (a frame isolated on its own)
  return "";
}

// ---------------------------------------------------------------- opened
function fcEnd() { for (const q of FC.asked.values()) { clearTimeout(q.t); q.no(new Error("closed")); } FC.asked.clear(); FC.up = null; }
async function fcFrame(src, seconds) {   // the frame, until what is in it is ready
  const frame = h("iframe", { id: "dkframe", title: "FreeCAD", allow: "cross-origin-isolated; clipboard-read; clipboard-write; fullscreen", src });
  const up = new Promise((yes) => { FC.up = yes; });
  put($("dkhold"), frame); DK.win = frame.contentWindow;
  const came = await Promise.race([up, wait(seconds * 1000)]);
  return came === undefined ? 0 : came;
}
async function fcNative(ok) {   // the FreeCAD on this machine -> its parts, null: left
  const box = $("dkhold").getBoundingClientRect();
  dkSay("Starting FreeCAD on this machine…", true);
  const size = { width: Math.round(box.width), height: Math.round(box.height) }, r = await vw.api("/api/freecad_start", size);
  if (r.little !== undefined) {
    const why = `This computer has ${r.little} GB of memory left; FreeCAD with a big assembly needs about ${r.needs} GB. When it runs out, WSL is stopped with everything in it`;
    if (!confirm(`${why}. Close other programs first.\n\nStart FreeCAD all the same?`)) throw new Error(`${why}: close other programs, then open it again`);
    await vw.api("/api/freecad_start", { ...size, force: true });
  }
  if (!ok()) return null;
  if (await fcFrame("/freecad-native/", 30) !== 1) throw new Error("FreeCAD's window did not come (30 s)");
  if (!ok()) return null;
  const had = await fcCall("again");
  if (had.parts) return had.parts;   // (the page was loaded again: all as it was)
  if (had.changes && !confirm(`FreeCAD still has ${had.other} open, with ${had.changes} change${had.changes > 1 ? "s" : ""} that ${had.changes > 1 ? "are" : "is"} not in the robot. Close it and lose them?`)) throw new Error(`${had.other} is still open in FreeCAD, with its changes`);
  dkSay("FreeCAD is reading the STEP (35 MB: about 15 seconds)…", true);
  return fcCall("open");
}
async function fcLoad() {
  const run = DK.run, ok = () => DK.run === run;
  try {
    if (S.fcnative) { const bodies = await fcNative(ok); if (bodies && ok()) await fcOpened(bodies, ok); return; }
    dkSay("Starting FreeCAD (the first time about 115 MB are loaded)…", true);
    const step = fetch("/api/step_file").then((r) => { if (!r.ok) throw new Error(`the STEP could not be read (${r.status})`); return r.arrayBuffer(); });
    const code = fetch("/static/freecad_view.py", { cache: "no-cache" }).then((r) => { if (!r.ok) throw new Error(`freecad_view.py could not be read (${r.status})`); return r.arrayBuffer(); });
    step.catch(() => {}); code.catch(() => {});
    const force = new URLSearchParams(location.search).has("fcforce") ? "&force=1" : "";   // (FreeCAD's page refuses a browser with no mouse: a test's)
    const came = await fcFrame(`/freecad/?embed=host${force}`, 180);
    if (!ok()) return;
    if (came !== 1) throw new Error(came ? `FreeCAD's page refuses this browser: ${came}` : "FreeCAD did not start (180 s)");
    await fcPut("/tmp/mc/mc_view.py", await code);
    await fcPut("/tmp/mc/robot.step", await step);
    dkSay("FreeCAD is reading the STEP: its page stands still meanwhile (35 MB: about 20 seconds)…", true);
    await wait(100);
    const bodies = await fcCall("open", { path: "/tmp/mc/robot.step" }, 1800);
    if (ok()) await fcOpened(bodies, ok);
  } catch (e) { if (ok()) { DK.loading = false; dkSay(`Not opened: ${fcErr(e)}`); } }
}
async function fcOpened(bodies, ok) {
  const missing = await fcMatch(bodies), frame = $("dkframe");
  if (!ok()) return;
  DK.rev = S.fcnative ? -1 : (await fcCall("tick")).rev;   // (-1: what was changed before the page was loaded again is looked for)
  DK.loading = false; DK.ready = true; DK.shown = dkSig(S.parts.map((p) => p.id));
  dkSay(""); dkView(); dkMove();
  cue(!missing.length && frame.clientWidth < 600 ? "FreeCAD has little room here: make the window wider, or ▸ in the bar folds this panel." : missing.length ? `Not found in FreeCAD, so not to be selected or edited there: ${missing.slice(0, 6).join(", ")}` : "Select a part, then Edit this part: FreeCAD's sketches, pockets and fillets work on it where it is. Create URDF takes the changes along.");
}
async function fcMatch(bodies) {   // which of the robot's parts each of FreeCAD's is
  const r = await vw.api("/api/view_match", { path: $("file").title, bodies });
  DK.path = new Map(Object.entries(r.paths).map(([i, p]) => [+i, `${p.join(".")}.`]));
  DK.id = new Map([...DK.path].map(([i, k]) => [k, i]));
  return r.missing;
}

// ---------------------------------------------------------------- the selection, the shown parts, the changes
const fcKeys = (ids) => ids.map((i) => DK.path.get(i)).filter(Boolean);
function fcView() {
  if (!DK.on || !DK.ready) return;
  const sel = dkSig(S.sel), shown = dkSig(S.shown);
  if (sel !== DK.selHere) { DK.selHere = sel; const keys = fcKeys(S.sel); dkDo(async () => { DK.selThere = (await fcCall("select", { keys })).join(); }).catch((e) => dkSay(fcErr(e))); }
  if (shown !== DK.shown) {
    DK.shown = shown;
    const keys = S.shown.length >= S.parts.filter((p) => p.meshed).length ? null : fcKeys(S.shown);
    dkDo(() => fcCall("show", { keys })).catch((e) => dkSay(fcErr(e)));
  }
  dkBar();
}
async function fcTick() {
  if (!DK.on || !DK.ready || DK.waiting || DK.sending || document.hidden) return;
  try {
    await dkDo(async () => {
      const t = await fcCall("tick", {}, 600);
      if (t.closed) { DK.closed = true; DK.ready = false; dkSay("The robot's document was closed in FreeCAD"); return; }
      const sig = t.sel.join();
      if (sig !== DK.selThere) {
        DK.selThere = sig;
        const ids = t.sel.map((k) => DK.id.get(k)).filter((i) => i !== undefined), here = dkSig(ids);
        if (here !== dkSig(S.sel)) { DK.selHere = here; await select(ids); }
      }
      if (DK.motion || t.busy || t.rev === DK.rev) return;   // (busy: a sketch or a pocket is open)
      const list = await fcCall("changes", {}, 600);
      if (list.length && !DK.dirty && S.fcnative) vw.api("/api/warm", {}).catch(() => {});   // (the robot's STEP read while the edit goes on)
      DK.rev = t.rev; dkTell(list.map((c) => ({ what: c.what, x: c })));
    });
  } catch (e) { if (/has no shape/.test(fcErr(e))) dkSay(fcErr(e)); }
}
async function fcEdit() {
  if (!DK.ready || DK.sending) return;
  if (S.sel.length !== 1) { cue("Select one part to edit."); return; }
  const key = DK.path.get(S.sel[0]), name = label(S.byId.get(S.sel[0]));
  if (!key) { cue(`${name} was not found in FreeCAD.`); return; }
  try {
    if (DK.motion || (S.sim && S.sim.running)) { await sim("off"); DK.q = null; await dkDo(async () => { if (DK.motion) await fcPoseOff(); }); }   // (edited as built)
    const same = (await dkDo(() => fcCall("copies", { key }))).length;
    const every = same > 1 && confirm(`${name} is used ${same} times. Change all ${same}?\n\nOK: all of them.  Cancel: only this one.`);
    dkSay(`Making ${name} editable…`, true);
    const n = await dkDo(() => fcCall("edit", { key, every }));
    dkSay("");
    cue(`${name}${n > 1 ? ` (all ${n})` : ""} is ready to edit: click a face, then New Sketch, and Pocket or Pad; or select edges for Fillet. Close the task, then Update the robot.`);
  } catch (e) { dkSay(fcErr(e)); }
}
function fcHint() { return `Edit this part makes the selected part editable where it is; moving it (right click → Transform), deleting it and new solids work without. Only what changed is sent; Create URDF does it by itself. New parts are in no link yet. ${S.fcnative ? "FreeCAD runs on this machine: a reload of this page loses nothing, stopping model-crafter does." : "A reload of this page loses what is not in the robot."}`; }

// ---------------------------------------------------------------- the changes into the robot (DK.sending: dkSync in dock.js)
async function fcTake() {
  dkSay("Looking for what changed…", true);
  if (DK.motion) await fcPoseOff();
  const list = await fcCall("changes", { write: true }, 600);
  if (!list.length) { DK.rev = (await fcCall("tick")).rev; return null; }
  const out = { changed: [], moved: [], deleted: [], added: [] };
  const id = (c) => { const i = DK.id.get(c.key); if (i === undefined) throw new Error(`${c.name} is not a part of the robot's STEP: it cannot be updated from here`); return i; };
  let k = 0;
  const going = new Set(), send = async (step, put) => {   // (a few at a time, while the next is taken out: a screw used 64 times is 64 files)
    while (going.size >= S.uploads) await Promise.race(going);
    const one = dkFile(step.blob, step.name).then(put).finally(() => going.delete(one));
    going.add(one); one.catch(() => {});
    sends.push(one);
  }, sends = [];
  for (const c of list) {
    if (c.what === "gone") { out.deleted.push(id(c)); continue; }
    if (c.what === "moved") { out.moved.push({ id: id(c), matrix: c.matrix }); continue; }
    const i = c.what === "new" ? null : id(c);
    dkSay(`Taking the changed parts: ${++k}…`, true);
    const q = c.what === "changed" ? { id: i } : { name: c.name, path: c.path, bbox: c.bbox, volume_mm3: c.volume_mm3 };
    (c.what === "changed" ? out.changed : out.added).push(q);
    await send({ blob: new Blob([await fcSend({ mc: "get", path: c.file })]), name: `view-${k}.step` }, (path) => { q.step = path; });
  }
  await Promise.all(sends);
  return { out: { editor: "freecad", ...out } };
}
async function fcTaken() {   // (the new version is open here; FreeCAD keeps its document)
  await dkDo(async () => {
    await fcMatch(await fcCall("settle", {}, 600)); DK.rev = (await fcCall("tick")).rev;
    DK.selHere = dkSig(S.sel); DK.selThere = (await fcCall("select", { keys: fcKeys(S.sel) })).join(); DK.shown = dkSig(S.shown);
  });
}

// ---------------------------------------------------------------- the joints moved
function fcAt() {   // {link: its move from as built, 16 numbers by rows}, from the joints' positions (degrees, mm)
  const by = new Map(S.spec.links.map((l) => [l.name, l])), T = new Map();
  const mul = (A, B) => A.map((r) => [0, 1, 2, 3].map((c) => r.reduce((s, v, k) => s + v * B[k][c], 0)));
  const I = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
  const at = (l, deep = 0) => {
    if (!l || deep > 64) return I;
    if (T.has(l.name)) return T.get(l.name);
    let M = l.parent ? at(by.get(l.parent), deep + 1) : I;
    const J = l.joint, q = l.parent && J ? DK.q.get(J.name) : null;
    if (q) {
      const n = Math.hypot(...J.axis) || 1, [x, y, z] = J.axis.map((v) => v / n), p = J.origin_mm;
      let R = I;
      if (J.type === "prismatic") R = [[1, 0, 0, x * q], [0, 1, 0, y * q], [0, 0, 1, z * q], [0, 0, 0, 1]];
      else if (J.type !== "fixed") {
        const a = q * Math.PI / 180, c = Math.cos(a), s = Math.sin(a), v = 1 - c;
        const r = [[c + x * x * v, x * y * v - z * s, x * z * v + y * s], [y * x * v + z * s, c + y * y * v, y * z * v - x * s], [z * x * v - y * s, z * y * v + x * s, c + z * z * v]];
        R = [...r.map((w, i) => [...w, p[i] - (w[0] * p[0] + w[1] * p[1] + w[2] * p[2])]), [0, 0, 0, 1]];
      }
      M = mul(M, R);
    }
    T.set(l.name, M); return M;
  };
  return Object.fromEntries(S.spec.links.map((l) => [l.name, at(l).flat()]));
}
async function fcPoseOff() { await fcCall("pose_off"); DK.motion = null; DK.rev = (await fcCall("tick")).rev; dkSay(""); }
function fcMove() {
  const st = S.sim;
  if (!DK.on || !DK.ready || DK.sending || !st) return;
  DK.q = st.running ? new Map(st.joints.map((j) => [j.name, j.q])) : null;
  if (DK.moving) return;
  if (!DK.motion && !(DK.q && [...DK.q.values()].some((q) => Math.abs(q) > 1e-6))) return;
  DK.moving = true;
  dkDo(async () => {
    if (!DK.motion) {
      const list = await fcCall("changes", {}, 600); dkTell(list.map((c) => ({ what: c.what, x: c })));   // (as it is before it is moved)
      await fcCall("pose_on", { groups: Object.fromEntries(S.spec.links.map((l) => [l.name, fcKeys(l.parts)])) });
      DK.motion = { at: "" }; dkSay("The robot is moved: As Built before you edit shapes");
    }
    while (DK.q) {
      const sig = [...DK.q.values()].map((q) => q.toFixed(2)).join();
      if (sig === DK.motion.at) break;
      DK.motion.at = sig; await fcCall("pose", { at: fcAt() });
    }
    if (!DK.q) await fcPoseOff();
  }).catch((e) => { if (fcErr(e) !== "closed") dkSay(`The joints: ${fcErr(e)}`); }).finally(() => { DK.moving = false; });
}
function fcFit(op) {
  if (!DK.ready) return Promise.resolve();
  if (op === "fit") return dkDo(() => fcCall("fit")).catch(() => {});
  cue("Turn and zoom in the FreeCAD view itself: its view cube is at the top right."); return Promise.resolve();
}
