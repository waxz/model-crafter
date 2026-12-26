# Editing the STEP in place: what works, what does not (SolidCraft 0.73, 2026-12-27)

The goal: edit the open assembly (its parts, its structure) and come back to model-crafter with the robot's links kept, without
the person downloading and uploading the file.

## Tried

| Way | Result |
|---|---|
| Write the STEP into the browser's private file storage (OPFS), then `solidcraft.execute("file.insert_step", {path: "/opfs/…"})` in SolidCraft's web editor (same origin: model-crafter serves it) | ✗ SolidCraft's `/opfs/` is its own: it reads back what it saved there, but a file the page writes to OPFS is "no such file", and what SolidCraft saves does not show in the page's OPFS, IndexedDB or local storage |
| Dispatch a drop of the STEP (a `File` in a `DataTransfer`) on its canvas, document or window | ✗ ignored (dropped files land in `/upload/<name>` only from a real drop) |
| A real mouse drag (Playwright) of an element that puts the `File` into the drag | not shown: headless Chromium does not carry files through drag and drop; untried in a real browser |
| A command or control method that takes a file's bytes | ✗ none: `doc.open`, `file.insert_step`, `ui.file` take a path in its virtual file system; `document.import` takes a design's JSON (16 MiB) |
| `document.import` of the design made by SolidCraft's command line on the server | ✗ the design's JSON (270 KB) refers to the STEP as a blob kept beside it in the `.sc` container (35 MB): the web editor would have the structure without the geometry |
| SolidCraft's command line on the server, driven by model-crafter (delete a part, export the assembly again) | ✓ 12 s; the edited file opened in model-crafter with 70 of 71 linked parts found again (5 split into several solids), the deleted one reported |
| The open STEP saved over on this computer (SolidCraft's desktop app, any CAD program) | ✓ model-crafter's watcher reads it again by itself (about a minute for this file) |

## What follows

1. **In place, no file through the person's computer, today**: assembly edits run on the server (with OpenCascade, see below; or
   SolidCraft's command line), from model-crafter's own commands: delete or suppress parts, move or rotate a part, replace a part
   with another STEP, insert a part, rename; then the assembly written again and reopened (links carried over). Assembly-level
   edits only: no sketching.
2. **On the same computer**: SolidCraft's desktop app opens the file by its path and saves over it; the watcher does the rest.
   Not for a page opened from another computer (through a tunnel).
3. **Shape edits in the browser** (fillets, holes, sketches) stay with SolidCraft's web editor and one manual step each way (drag
   the STEP in, export it out), until SolidCraft offers a way for a host page to hand it a file (a `file.put {path, bytes}`
   command, or an open-this-URL parameter): worth asking upstream.

## Other CAD tools for editing in place (2026-12-27)

The questions: can model-crafter hand the tool the STEP (no download), can it edit the assembly and the shapes, does the edited
STEP come back by itself, does it run here and under what licence. ✓ yes · ◐ partly · ✗ no · ? not checked.

| Tool | What it is | STEP handed over | Assembly edits | Shape edits | Back by itself | Here, licence | Verdict |
|---|---|---|---|---|---|---|---|
| **OpenCascade XCAF** (OCP, in model-crafter's venv already) | the kernel model-crafter reads STEP with, on the server | ✓ (it is our file) | ✓ tried: a part deleted, a sub-assembly moved, 20 s on the reBot | ◐ by code (booleans, fillets, holes), no interactive sketching | ✓ | ✓ LGPL-2.1, installed | **best for assembly edits in place**: the names and the parts stay as they were (325 parts, none split); the edit knows its own moves, so the links follow exactly (70 of 70 kept, only the deleted part lost) |
| SolidCraft web (0.73) | full CAD in the browser | ✗ no way for a page | ✓ | ✓ | ✗ (download) | ✓ MIT/Apache | the editor to use by hand; one manual step each way |
| SolidCraft command line | its kernel, scripted, on the server | ✓ | ✓ tried | ✓ by script | ✓ | ✓ | works; its STEP writer splits multi-solid parts into parts named SOLID and doubles the file size |
| SolidCraft desktop / FreeCAD desktop, streamed to the browser (Xvfb + VNC + noVNC, proxied on the same port) | a full CAD program on this machine, its window in a page | ✓ (opens the server's file by path) | ✓ | ✓ | ✓ (saves over it: the watcher) | needs installing (the app, Xvfb, x11vnc, websockify, noVNC) | **the way to full shape editing in place from another computer**; a remote-desktop feel, not a web UI |
| [Chili3D](https://github.com/xiangechen/chili3d) | open-source CAD in the browser (OpenCascade in WebAssembly), 5.1k ★, active | ◐ only after adding a host API to our copy (open source) | ? (part modelling first) | ✓ | ◐ same | AGPL-3.0: a modified copy served to others must offer its source | possible as a fork; licence and assembly support to weigh |
| [replicad](https://github.com/sgenoud/replicad), [occt-wasm](https://github.com/andymai/occt-wasm)/[brepjs](https://github.com/andymai/brepjs), [opencascade.js](https://github.com/donalffons/opencascade.js), [CascadeStudio](https://github.com/zalo/CascadeStudio) | OpenCascade in the browser: libraries, or code CAD | ✓ (bytes from our page) | ◐ we would build it | ◐ by code | ✓ | MIT/Apache wrappers, OpenCascade LGPL | the same kernel as the server's, in the page, with a 30–60 MB download: no gain over the server here |
| [FreeCAD](https://github.com/FreeCAD/FreeCAD) headless (FreeCADCmd) | a full CAD program, scripted | ✓ | ✓ by script | ✓ by script | ✓ | not installed, LGPL-2.1 | heavier than OCP for the same assembly edits; its value is its GUI (streamed, above) |
| [Onshape](https://onshape-public.github.io/docs/api-adv/translation) | cloud CAD with a REST API (STEP import and export translations) | ✓ by its API | ✓ | ✓ | ✓ by its API | the file goes to their cloud; an account, OAuth | not local: left out |
| ClassCAD | commercial headless CAD engine (WebAssembly), free on localhost | ✓ by design (an SDK) | ? | ✓ | ✓ | not open source; terms on its site | possible, not open; left out for now |
| Zoo Design Studio (KittyCAD) | CAD app with a cloud geometry engine | ? | ? | ✓ | ? | MIT app, cloud engine | not local: left out |

**Recommended**

1. **Assembly edits in model-crafter itself, on the server with OpenCascade** (no new dependency): delete or suppress a part, move
   or rotate a part or sub-assembly (by numbers, or along a detected axis), replace a part with another STEP, insert a part; a new
   STEP version written and reopened, the robot's links carried over exactly (the edit knows what it moved). The proof:
   [tools/proofs/ocp_assembly_edit.py](../tools/proofs/ocp_assembly_edit.py) (deleting a placement leaves its definition as a free
   shape: remove it too; a move is the sub-assembly placed again, the old placement removed).
2. **Full shape editing in place**: a desktop CAD program (SolidCraft's or FreeCAD) on this machine, its window streamed into a page
   through noVNC on model-crafter's port, the server's file opened by path; saving over it reopens it here.
3. SolidCraft's web editor stays for editing by hand with the manual step; ask SolidCraft for a host API.

## Built (2026-12-27)

Recommendation 1 is in model-crafter: Assembly → Delete Parts, Move / Rotate, Replace Part, Insert Part, Undo Edit
(`src/model_crafter/assembly_edit.py`). The scan records each part's placement (its XCAF label entries), the edit finds the
placements by them, edits them, writes a new STEP version and model-crafter opens it. On the reBot: a delete and a 20 mm move of
the gripper in one edit, 20 s, then 36 s to open; 70 of 70 linked parts carried over; Undo Edit back to the original.
