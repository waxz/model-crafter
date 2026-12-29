# Editing the STEP in place: what works, what does not (SolidCraft 0.76, FreeCAD 1.1.3; 2026-12-29)

The goal: edit the open assembly (its parts, its structure) and come back to model-crafter with the robot's links kept, without
the person downloading and uploading the file.

## Built (2026-12-28): the SolidCraft view, one page for editing and building

*✎ SolidCraft* over the 3D view: the editor fills the window, everything of model-crafter's goes into one side panel on its right (`dkSide`
in `web/dock.js`; the frame itself is never moved, or the editor would load again; `design.py` and `/api/design…` in `app.py`):

1. **The design.** SolidCraft's command line turns the STEP into a `.sc` once (`OUT/solidcraft/import.sc`); the editor opens that in
   seconds instead of the STEP in minutes. Its placements are matched to the page's parts by name, place and volume.
2. **What changed** is found by asking twice a second (SolidCraft tells nothing by itself): the features of each body, the placements,
   and the volume, area, centre and inertia of the edited parts (so an undone edit is no change).
3. **Create URDF / Update the robot** sends a STEP for each changed or new part and a matrix for each moved one. The server puts them into
   the assembly as the next version (`steps/NAME.eN.step`), the links kept, and the design is kept beside it (`OUT/design/`, 38 MB a version
   for the reBot). The editor stays open. Undo Edit opens the version before, and its design.
4. **The joint panel** makes joints of the editor's own from the robot's links and drives them; As Built takes them out with a checkpoint.
   With an edit made while the robot is moved, the joints are deleted one by one and the edit stays.

| Tried (headless Chrome) | Result |
|---|---|
| Three-part assembly: a slot cut, the base moved 5 mm, a new part, in one go | ✓ 180 → 171 cm³, moved, added (in no link yet); links kept; 6 s |
| reBot (326 parts) | ✓ 326 of 326 parts matched; opens in 23–37 s once converted |
| reBot: isolate a link; three joints moved; As Built | ✓ 1.1 s; the joints made in 1.5 s, then 0.1–0.3 s a step for each joint (a slide show, not smooth motion); back in under 2 s |
| reBot: a plate cut, then Create URDF | ✓ 28.02 → 27.59 cm³, URDF valid; 48 s for the new version (mostly reading and writing the 35 MB STEP) + 19 s for the URDF |
| reBot: a screw that is placed 60 times cut | ✓ all 60 changed, 326 parts kept; 71 s |
| A shape made while the robot is moved; the design closed in the editor | ✓ kept; the bar says so and opens it again |

Where the time goes when it is opened (reBot, SolidCraft 0.76.0, 2026-12-29, headless Chrome on an integrated Radeon 610M). The conversion is not
the slow part: it is made once on the server (about a minute) and kept.

| Step | First time in a browser | Later |
|---|---|---|
| The editor started: its 300 MB program, then its drawing programs made by the graphics driver (the browser keeps them) | 11-13 s | 4.5-7 s |
| The design opened: read (1.5 s), its shapes prepared by the editor's one helper thread (7 s, then 4 s: it keeps them), the scene built (4.5 s, the page stands still) | 12-14 s | 10 s |
| Together | 23-26 s | 17-18 s |

- From the second time on it stood still for more than 40 s: the editor's start page draws a picture of each recent design, here the reBot. The file
  handed to it and its "recent" entry are now taken away before it starts (`scForget`).
- Who worked in the SolidCraft view last finds it open: with 6 GB of memory free (9 when the design has to be made first) it is started behind the
  fast viewer, and the design opened when nothing was touched for 3 s. The click then takes 0.05 s. The page still stands still for some seconds
  once, in that pause. Opening the FreeCAD view turns this off until SolidCraft is opened again.
- Tried without effect: more pictures a second while it opens; the design not compressed; fewer questions from the page.

Limits: a localhost or https address; faces for a joint axis are picked in the fast viewer (the page switches to it); contacts, forces and
playback are drawn there only. A part of the assembly has to be unlocked before it is moved (right click → Unlock Contents). A mass or inertia
given by hand does not follow a new shape (the page warns). Closing the page before the design is kept (some seconds after an update) costs the
conversion again. The page has SolidCraft's dark look (its colours measured from the
screen, as tokens at the top of `panel.css`); it does not follow a theme changed in SolidCraft. The names of placements were checked on 31 of the reBot's repeated ones. The command line and the web editor are
to be of one version (both 0.76.0 since 2026-12-29: `python tools/get_solidcraft.py`); an older editor opens a newer design with a warning.
Not tried: a person's own mouse, Firefox, Safari.

## Built (2026-12-28): the FreeCAD view

*✎ FreeCAD* over the 3D view: FreeCAD 1.1.3 compiled to WebAssembly (freecad-web 1.0.10, LGPL-2.1-or-later, `tools/get_freecad.py`), with the
same side panel. The page's side is `web/dockfc.js`, the frame's `web/freecad_bridge.js`, what runs in FreeCAD `web/freecad_view.py`.

The whole page is isolated too (`Cross-Origin-Embedder-Policy`), for browsers that cannot isolate one frame, such as the Claude app's browser pane.
A laptop with a touch screen and an enlarged display (a side under 700 px) is taken for a phone by FreeCAD's page: the bridge corrects that when there
is a mouse. It needs a window about 1000 px wide to be of use.

1. **The frame is isolated** (`Document-Isolation-Policy`; FreeCAD needs shared memory), so the rest of the page works as before and the two
   talk only by messages, from the page's own address.
2. **The STEP is read by FreeCAD itself**, repeated parts as links to one shape. Its parts are matched to the page's by name, place and volume.
3. **Edit this part** makes a PartDesign Body from the STEP's shape, in its place; for a repeated part, links of the Body stand at the other places.
4. **Only what changed goes back**: a STEP for each changed or new part, a matrix for a moved one. Equal copies share one definition again
   in the new version. FreeCAD's document stays open, its features too.
5. **Joints** move the biggest groups that hold only one link's parts; As Built puts every placement back exactly.

| Tried (headless Chrome) | Result |
|---|---|
| Eight-part assembly: all 5 screws cut, a part moved, one deleted, one new, in one go; a second edit; Undo Edit | ✓ every part in its place, links kept; 3–4 s an update |
| Only one of the 5 screws; undone in FreeCAD; cut again and Ctrl+S | ✓ one changed; no change and the part seen again; 2.4 s |
| Edited parts with a joint at 40°, then As Built | ✓ where the rotation puts them (0.001 mm); back exactly |
| reBot (326 parts) | ✓ 326 of 326 matched, volumes equal; opens in 47–57 s in these tests (start 12–20 s, reading 28–33 s) |
| reBot: isolate a link; move the joints | ✓ 1.1 s; a step of the joints takes milliseconds |
| reBot: the wrist bracket cut, then Create URDF | ✓ 23.89 → 23.40 cm³, URDF valid; 18 s for the URDF itself |
| reBot: a screw that is placed 64 times cut | ✓ all 64 changed, 326 parts kept, one definition in the file; 50 s (6 to take them, 12 for the new version, 32 to read it) |

Limits: Chrome or Edge 137 or newer (Firefox and Safari not tried), a localhost or https address. About 115 MB to load the first
time, 1.1–1.3 GB of memory with the reBot. The view stands still while the STEP is read. Nothing is saved in the browser: reloading the page loses what is
not in the robot yet (the browser asks first). New parts are in no link yet. The view uses functions freecad-web does not promise to keep, so its version is
pinned. A mass or inertia given by hand does not follow a new shape (the page warns). Not tried: a person's own mouse, a phone.

**The new version's file** is written without the edges' second curves on the faces (`write.surfacecurve.mode` 0; OpenCascade makes them again when it
reads): the reBot 33 MB instead of 81, written in 2.2 s instead of 4.7, and volumes and areas as near to the original's as before (0.014 %). With them
the file also grew with each edit. This serves every assembly edit, SolidCraft's too.

## Built before (2026-12-28, SolidCraft web 0.62): the editor over the page, saved back by hand

**Assembly → Edit in SolidCraft → Edit this STEP**: the editor opens over the page with the open STEP in it; **Save back to the robot**
opens the edited STEP as the next version (`steps/NAME.eN.step`) with the links kept, and lists what changed. Undo Edit opens the one
before. How (`scOpen`, `scSave` in `web/panel.js`; `_take_edited` in `app.py`): SolidCraft asks the browser for files, and
model-crafter serves the editor from its own address, so its page answers instead:

1. The editor in a frame of the page. While it loads, `showOpenFilePicker` is replaced **inside the frame** (made with the frame's own
   `eval`: SolidCraft refuses a promise or a list from the outer page). It answers once with a real file handle: the STEP from
   `/api/step` written to the browser's private storage (a made-up handle object is refused). Afterwards its Open asks the person as ever.
2. Ctrl+O sent to the editor, again until it asks: the STEP is then `/upload/<name>`. `file.insert_step` puts it into the design; Escape
   closes SolidCraft's Open STEP dialog and its start page.
3. `file.export_step {path: "/downloads/…"}`: the editor makes a download link; the page keeps its bytes and sends them to `/api/upload`
   (`edited`, refused when another file was opened meanwhile). An edited file that cannot be read leaves the version before open.

**Only the selected parts** (the quick way: *Edit the N selected parts*): `assembly_edit.take` writes them alone, where they are in the
assembly, each named `NAME__p<id>`; back from the editor, the op `reshape` puts each one whose shape changed into its old placement,
under its old name and colour. A part whose volume, area and centre are as before is left alone, one that is missing is deleted, one
without such a name is added as new. If no name came back, nothing is done; the editor stays open until the parts are in. The rest of the
assembly is not touched and does not go through SolidCraft. A part inside a sub-assembly that is placed more than once is refused before
the editor opens. Colours given to single faces of a changed part are lost.

A part is found again in its link by name, volume and place; a reshaped one (another volume) by its name on one part only, or on the one
part whose box is mostly the old one. The table of changes covers all the parts, in a link or not.

| Tried, through the page's own buttons (headless Chrome) | Result |
|---|---|
| Three-part assembly, a 30 × 10 mm slot cut through a 30 mm part | ✓ that part 180 → 171 cm³ (exactly the slot) and still in its link, the others unchanged; Undo Edit brings the first back |
| ABB IRB 1200 (26 MB) there and back, no edit | ✓ 7 of 7 linked parts, middles within 0.003 mm. 135 s to open in the editor (the page stands still 126 s), 14 s to save back and open. ✗ the drawn working space (in no link) came back with another volume (0.11 → 3.05 m³): the table lists it |
| reBot B601-DM (35 MB, 326 parts) there and back, no edit | ✓ 326 of 326 linked parts, some split into their solids (a given mass is shared among them by volume); the robot still agrees with Seeed's URDF. **7 minutes to open** in the editor (the page stands still nearly all of it), 40 s to save back and open. The table lists 4 parts nobody edited: three 6803ZZ bearings 0.947 → 0.956 cm³, 03_Link3_L middle 0.35 mm off (its volume the same) |
| reBot, selected parts: a plate (28 cm³) cut and a screw left alone | ✓ **14 s to open**, 45 s to save back and open (13 s to put it in, the rest reading the new version). The plate 28.02 → 26.82 cm³, 325 parts as they were, 326 of 326 linked, the robot agrees with Seeed's URDF |
| reBot, selected parts: a whole finger (10 parts, one of 5 solids) | ✓ 31 s to open; nothing edited, nothing listed as changed |
| reBot, one motor (DM-J4340P: 18 MB of the 35) | ✓ but 2 minutes to open: the size of the chosen parts counts, not their number |
| Two edits one after the other; closing without saving; an unreadable file; another file opened meanwhile | ✓ versions e1, e2; closed; the version before stays open; refused. Each save puts the assembly one or two levels deeper in the tree (Untitled / asm.e1 / …) |

Limits: a localhost or https address only (elsewhere the page says so and the way by hand stays); the editor answers only while its tab is
in front; Firefox, Safari and a person's own mouse not tried; it leans on how SolidCraft 0.62 asks for files, so a new version has to be
tried again (0.76.0 was tried with the view beside the panels, not with this way by hand).

## Tried before (2026-12-27)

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
3. **Shape edits in the browser** (fillets, holes, sketches): SolidCraft's web editor over the page, as built above. A supported way
   for a host page to hand it a file (a `file.put {path, bytes}` command, or an open-this-URL parameter) is still worth asking upstream.

## Other CAD tools for editing in place (2026-12-27)

The questions: can model-crafter hand the tool the STEP (no download), can it edit the assembly and the shapes, does the edited
STEP come back by itself, does it run here and under what licence. ✓ yes · ◐ partly · ✗ no · ? not checked.

| Tool | What it is | STEP handed over | Assembly edits | Shape edits | Back by itself | Here, licence | Verdict |
|---|---|---|---|---|---|---|---|
| **OpenCascade XCAF** (OCP, in model-crafter's venv already) | the kernel model-crafter reads STEP with, on the server | ✓ (it is our file) | ✓ tried: a part deleted, a sub-assembly moved, 20 s on the reBot | ◐ by code (booleans, fillets, holes), no interactive sketching | ✓ | ✓ LGPL-2.1, installed | **best for assembly edits in place**: the names and the parts stay as they were (325 parts, none split); the edit knows its own moves, so the links follow exactly (70 of 70 kept, only the deleted part lost) |
| SolidCraft web (0.62) | full CAD in the browser | ✓ the page answers its file picker | ✓ | ✓ | ✓ the page takes its export | ✓ MIT/Apache | **built in** for shape edits (above); slow to open a big file |
| SolidCraft command line | its kernel, scripted, on the server | ✓ | ✓ tried | ✓ by script | ✓ | ✓ | works; its STEP writer splits multi-solid parts into parts named SOLID and doubles the file size |
| SolidCraft desktop / FreeCAD desktop, streamed to the browser (Xvfb + VNC + noVNC, proxied on the same port) | a full CAD program on this machine, its window in a page | ✓ (opens the server's file by path) | ✓ | ✓ | ✓ (saves over it: the watcher) | needs installing (the app, Xvfb, x11vnc, websockify, noVNC) | **the way to full shape editing in place from another computer**; a remote-desktop feel, not a web UI |
| [Open CAD Studio](https://github.com/HakanSeven12/OpenCADStudio) web app (2026.53, tried 2026-12-28) | DWG/DXF drafting with solids, in Rust; its solids run on Solidcore, SolidCraft's kernel | ◐ only through its Import window; its documented bridge for a host page (`?embed=1`) takes drawings, not STEP | ◐ sub-assemblies come in as named blocks | ✓ | ✗ STEP export leaves out what is in blocks ("no 3D mesh data"); exploded first, it is one flat product, the parts' names lost, volumes right | GPL-3.0-or-later | not for our round trip: the reBot froze the page about 4½ minutes; its host bridge is the best of these, worth a look for 2D drawings |
| [Chili3D](https://github.com/xiangechen/chili3d) | open-source CAD in the browser (OpenCascade in WebAssembly), 5.1k ★, active | ◐ only after adding a host API to our copy (open source) | ? (part modelling first) | ✓ | ◐ same | AGPL-3.0: a modified copy served to others must offer its source | possible as a fork; licence and assembly support to weigh |
| [replicad](https://github.com/sgenoud/replicad), [occt-wasm](https://github.com/andymai/occt-wasm)/[brepjs](https://github.com/andymai/brepjs), [opencascade.js](https://github.com/donalffons/opencascade.js), [CascadeStudio](https://github.com/zalo/CascadeStudio) | OpenCascade in the browser: libraries, or code CAD | ✓ (bytes from our page) | ◐ we would build it | ◐ by code | ✓ | MIT/Apache wrappers, OpenCascade LGPL | the same kernel as the server's, in the page, with a 30–60 MB download: no gain over the server here |
| [freecad-web](https://github.com/Virtastic/freecad-web) (FreeCAD 1.1.3 in WebAssembly) | the full FreeCAD in the browser | ✓ (written into its file system) | ✓ | ✓ PartDesign, Part, Sketcher | ✓ by its Python | LGPL-2.1-or-later, 780 MB unpacked | **built in** (above): reads the STEP itself, keeps repeated parts linked |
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
   *(Since then FreeCAD runs in the page itself: the FreeCAD view above. No streaming needed.)*
3. SolidCraft's web editor stays for editing by hand with the manual step; ask SolidCraft for a host API.

## Built (2026-12-27)

Recommendation 1 is in model-crafter: Assembly → Delete Parts, Move / Rotate, Replace Part, Insert Part, Undo Edit
(`src/model_crafter/assembly_edit.py`). The scan records each part's placement (its XCAF label entries), the edit finds the
placements by them, edits them, writes a new STEP version and model-crafter opens it. On the reBot: a delete and a 20 mm move of
the gripper in one edit, 20 s, then 36 s to open; 70 of 70 linked parts carried over; Undo Edit back to the original.

## Safer and faster (2026-12-29)

One process (`src/model_crafter/worker.py`) reads, scans and edits, and keeps the open STEP in memory for the next edit (about 0.6 GB for the
reBot; it ends after 15 minutes without a job). Parts placed many times are meshed and weighed once (64 different of the reBot's 326).

| reBot B601-DM (35 MB, 326 parts), measured on the server, without the browser | |
|---|---|
| First open | 15.8 s, the colours with it (the reading alone 12 s; 20 s before, and the colours read from the file once more) |
| Move a part, until it is seen | 5.7–8.1 s (the first edit after a start 13–17 s: the file is read into memory first) |
| … until its file is checked | 17–21 s (the first 27 s); an edit or export asked before waits for it |
| Undo Edit | 0.4 s |
| Same parts, boxes, masses and colours as before the change | ✓ (centres within 1e-12 mm; 3 placements have another triangle count, from sharing one mesh) |

An edit is seen from memory, then its file is read back and compared: every part's name, faces, volume, centre, inertia and box. Writing a STEP
changes curved surfaces a little (volumes by up to 0.014 %, centres by 0.0008 mm); after the check the numbers are the file's. A file that
differs more is opened as it is; one that cannot be read takes the edit back, and the robot as it was by then is kept beside it
(`steps/<file>.eN.unsaved.robot.json`). A server that ends before the check reads the file at its next start.

One thing at a time: opening, an edit, an undo and an export refuse each other. A file that cannot be read leaves the open one open. The
page's files are written whole or not at all. Not timed again since: a shape changed in the FreeCAD or SolidCraft view (48–50 s before).

## FreeCAD on this machine (2026-12-29)

FreeCAD in the browser needs several GB there; with little memory left the browser ended its frame, and SolidCraft stood still at its start.
So FreeCAD 1.1.3 itself can run beside the server (`src/model_crafter/freecad_native.py`): on a screen of its own (TigerVNC's X server, no
network port, a Unix socket only this user can open), its window shown in the page by noVNC over the page's own port and checks. The panel
and `freecad_view.py` are the same as for the browser's; `freecad_boot.py` answers the requests in FreeCAD's Python. The page can call that file's
functions only.

| Tried (WSL, RTX 5060 Laptop) | |
|---|---|
| Start of FreeCAD | 2–5 s, 0.7 GB with its screen |
| reBot (326 parts) opened | 15–17 s, 326 of 326 matched, 1.0 GB |
| The view turned with the mouse | 24 pictures a second in the page; from the mouse wheel to the new picture 0.08–0.1 s |
| One picture drawn | 27 ms by the graphics card (Mesa's d3d12), 150 ms by the processor |
| reBot: a cut in the wrist bracket, then Update the robot | ✓ 23.89 → 23.78 cm³, 326 parts in their links; 31 s (the STEP read again for the first edit; now read ahead as soon as something is changed, not timed since) |
| Eight parts: a cut, the page loaded again, Update, Undo Edit | ✓ the cut still there after the reload; 0.7 s an update |

Limits: dialogs have no title bar (no window manager) and stay in front in the middle; copy and paste between FreeCAD and the browser is not
joined; one FreeCAD for all open pages; tried in headless Chrome only, not by hand, and not from another computer. Twice while testing with the
reBot, Windows ran out of memory: once FreeCAD's view did not open, once WSL was stopped.
