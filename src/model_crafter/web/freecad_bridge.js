// In FreeCAD's own page (freecad-web), put there by the server (app.py): model-crafter's page asks by messages, this answers.
//   {mc: "put", id, path, data}      a file written into FreeCAD's memory        -> {mc: "answer", id, ok, value}
//   {mc: "get", id, path}            a file read from it                         -> value: ArrayBuffer
//   {mc: "call", id, fn, args}       a function of mc_view.py (freecad_view.py)  -> value: what it returns
// Ctrl + S goes to model-crafter as {mc: "save"}. FreeCAD's frame is isolated (it needs shared memory), so the page cannot reach into
// it: messages are the only way. Uses fcRunPy, fcInstance and __fcPyBusy of freecad-web 1.0.10, which its project does not promise to keep.
(() => {
  "use strict";
  navigator.sendBeacon = () => true;   // (its usage counter would come to this server, which has no use for it)
  if (navigator.serviceWorker) navigator.serviceWorker.register = () => Promise.reject(new Error("not used here"));   // (it would take over model-crafter's page too)
  // Its page takes a touch screen with a side under 700 px for a phone: so also a laptop, its display enlarged by Windows. With a mouse
  // and a desktop's browser it is none: one touch point is told, which is not refused. A phone or a tablet still is, by its browser's name.
  const phone = (navigator.userAgentData && navigator.userAgentData.mobile) || /Android|iPhone|iPad|iPod|Mobile/i.test(navigator.userAgent);
  if (!phone && navigator.maxTouchPoints > 1 && matchMedia("(any-pointer: fine)").matches) Object.defineProperty(navigator, "maxTouchPoints", { value: 1, configurable: true });
  const J = JSON.stringify, DIR = "/tmp/mc", nap = (ms) => new Promise((r) => setTimeout(r, ms));
  let n = 0, line = Promise.resolve();
  const say = (m, move) => window.parent.postMessage(m, location.origin, move || []);
  async function call(fn, args) {
    const m = window.fcInstance, out = `${DIR}/answer-${++n}.json`;
    const code = ["import json as _j, sys as _s", `_s.path[:0] = [] if ${J(DIR)} in _s.path else [${J(DIR)}]`, "try:", "    import mc_view as _m",
      `    _r = {"ok": True, "value": getattr(_m, ${J(fn)})(**_j.loads(${J(J(args || {}))}))}`,
      "except Exception as _e:", "    import traceback as _t", `    _r = {"ok": False, "error": str(_e) or type(_e).__name__, "trace": _t.format_exc()[-1500:]}`,
      `open(${J(out)}, "w").write(_j.dumps(_r))`].join("\n");
    while (window.__fcPyBusy) await nap(5);   // (one at a time: FreeCAD's page runs Python of its own)
    const size = new TextEncoder().encode(code).length + 1, q = m._malloc(size);
    m.stringToUTF8(code, q, size);
    await window.fcRunPy(m, q);
    if (!m.FS.analyzePath(out).exists) throw new Error("FreeCAD stopped while it worked on this");
    const r = JSON.parse(m.FS.readFile(out, { encoding: "utf8" })); m.FS.unlink(out);
    if (!r.ok) { console.error(r.trace); throw new Error(r.error); }
    return r.value;
  }
  async function job(d) {
    const fs = window.fcInstance && window.fcInstance.FS;
    if (!fs) throw new Error("FreeCAD is not started yet");
    if (d.mc === "put") { fs.mkdirTree(d.path.replace(/\/[^/]*$/, "")); fs.writeFile(d.path, new Uint8Array(d.data)); return d.data.byteLength; }
    if (d.mc === "get") { const b = fs.readFile(d.path); return b.buffer.slice(b.byteOffset, b.byteOffset + b.byteLength); }
    if (d.mc === "call") return call(d.fn, d.args);
    throw new Error("unknown request");
  }
  window.addEventListener("message", (e) => {
    const d = e.data;
    if (e.source !== window.parent || e.origin !== location.origin || !d || typeof d.mc !== "string" || d.id === undefined) return;
    line = line.then(() => job(d)).then((value) => say({ mc: "answer", id: d.id, ok: true, value }, value instanceof ArrayBuffer ? [value] : []),
      (x) => say({ mc: "answer", id: d.id, ok: false, error: String((x && x.message) || x) }));
  });
  const text = (id) => ((document.getElementById(id) || {}).textContent || "").trim();
  const look = setInterval(() => {   // (its page refuses this browser: said in the panel at once, not after the time for a start is over)
    const wall = document.getElementById("wall");
    if (window.fcInstance) clearInterval(look);
    else if (wall && wall.classList.contains("show")) { clearInterval(look); say({ mc: "refused", why: `${text("w-title")} ${text("w-seen")}` }); }
  }, 300);
  window.addEventListener("keydown", (e) => {   // (before Qt has it)
    if ((e.ctrlKey || e.metaKey) && !e.shiftKey && !e.altKey && e.code === "KeyS") { e.preventDefault(); e.stopImmediatePropagation(); if (!e.repeat) say({ mc: "save" }); }
  }, true);
})();
