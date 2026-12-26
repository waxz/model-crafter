# model-crafter

A STEP assembly in the browser, made into a robot. One local web page: the 3D view (viser) and an HTML panel on one port
([viser-webui](https://github.com/waxz/viser-webui)).

```
./run.sh ARM.step [OUT_DIR] [PORT]          # this machine: the venv, viser-webui and SolidCraft set up; http://127.0.0.1:8300
python -m model_crafter ARM.step [--out DIR] [--port 8300]
```

![The workflow bar under the ribbon, the Robot navigator with its marks, the joints' axes in the 3D view](docs/images/1-overview.png)

| | |
|---|---|
| ![A motor selected and isolated: its axes listed and drawn](docs/images/2-part-axes.png) | ![A joint's dialog: its axis from the bores its links share](docs/images/3-joint-dialog.png) |
| **Axes of the selected part**: select a part, Isolate: its bores and shafts listed (shared by 2+ parts; a bolt circle as one row) and drawn | **Joint dialog**: the axis from a detected bore (the Axes navigator lists the joint's links' axes first), its point, limits; ✓ Apply ✕ |
| ![Create URDF: the engine, the checks](docs/images/4-create-urdf.png) | ![Move / Rotate: an assembly edit on the STEP itself](docs/images/5-assembly-edit.png) |
| **Create URDF**: the engine (SolidCraft's exact solids or the own), the checks it passed | **Assembly edits** on the STEP itself (server side, OpenCascade): delete, move or rotate, replace, insert, undo |


A **workflow bar** under the ribbon leads the work: Open STEP › Prepare › Links › Joints › Mass › Create URDF › Simulate, each step
with its state and what it lacks, the next one outlined; a click on a step opens what it needs.

Laid out as SolidWorks and NX are: a **ribbon** of commands by task over the whole width (Assembly, Robot, Evaluate, Export);
on the left the **navigators** (Assembly: the parts; Robot: links and joints as a chain; Axes: the detected bores and shafts) with
a **selection bar** (type filter, search); a command opens its **dialog** above the navigators (PropertyManager / docked dialog:
✓ OK, Apply, ✕ Cancel, which undoes what the dialog changed); the 3D view has the **heads-up toolbar** (view commands only); a **cue
line** at the bottom says what to do next, beside the status (selection, parts, robot, MMGS).

- **Parts**: the assembly tree (assemblies, sub-assemblies, parts; same-named parts numbered `<1>`, `<2>`). A click selects (Ctrl
  adds, Shift a range), a double click zooms, the eye hides or shows, a right click isolates, hides or puts the parts into a robot
  link. A click in the 3D view selects too (Ctrl + click adds, Shift + drag a box). The heads-up toolbar over the 3D view: zoom
  to fit or to the selection, Top / Front / Side / Iso, hide, show all, isolate, transparency. Keys: H, Shift + H, I, F, Esc.
- **Axes**: the bores and shafts found on the meshes; coaxial cylinder faces of several parts (within 2° and 1 mm) are one axis,
  so a joint shows as one line through the motor, its bearing and the next link's bore. The navigator lists the axes of the
  **selected parts** (or of the open joint's links, or all), only those **shared by 2+ parts** unless asked (the joint
  candidates), alike holes (a bolt circle) as one row, and draws them; **Isolate** shows the selected parts alone with their axes.
  Ctrl + click a second axis measures the angle and distance between them; a right click uses it for a joint.
- **Explode**: sub-assemblies, or robot links along their joints, apart; then the parts apart.
- **Robot**: links (their parts, a material or a typed mass), joints (parent, type; the axis from a detected axis, faces picked in
  the 3D view, ±x/±y/±z or typed, ⇄ Flip; its point; limits, effort, speed). *Links from sub-assemblies* and *Joints from axes*
  make a first guess. Masses and inertia from the meshes.
- **Export**: create and validate the URDF with one of two engines, then write a robot folder.
- **Edit the assembly** (Assembly → Delete Parts, Move / Rotate, Replace Part, Insert Part, Undo Edit): done on the server with
  OpenCascade (`assembly_edit.py`), on the STEP itself: each edit writes a new version (`DIR/steps/<file>.eN.step`) and opens it;
  the robot's links are carried over exactly (the edit moves the robot's record of the parts it moved); Undo Edit opens the
  version before, with the robot as it was. A sub-assembly whose parts are all selected is deleted or moved as a whole.
- **Edit** (the round trip with [SolidCraft](https://github.com/tangency-labs/solidcraft)): *Download STEP*, *Edit in SolidCraft*
  (its web editor, served by model-crafter on the same port, in a new tab: drag the STEP in, edit the parts and the assembly,
  File → Export STEP), *Load Edited STEP* (uploaded in chunks), or *Open STEP…* by its path (SolidCraft's desktop app). The open
  file is watched: saved over, it is read again. The robot's links keep their parts: each part found again by name, volume and
  place, a renamed part by volume and place, a part written as several solids by the solids inside its box whose volumes add up;
  what is not found is reported and left out of its link.

| engine | masses and inertias | URDF links | needs |
|---|---|---|---|
| own (`urdf_builder`) | from the parts' meshes (a part whose mesh is not a closed solid: its convex hull, with a warning) | one a robot link, its parts' meshes merged; collision hulls | nothing more |
| [SolidCraft](https://github.com/tangency-labs/solidcraft) | exact, from the solids | one a part placement, fixed to its robot link | its command line: `python tools/get_solidcraft_cli.py` |

*auto* uses SolidCraft when its command line is there. The SolidCraft engine reads the STEP itself (a few minutes the first time,
seconds after), matches its placements to the parts here by name, volume and box, puts each link's parts into a component of its
own, deletes the parts in no link, gives each link a material (its density, or the typed mass over its volume), makes the joints
as built at their axes, and exports.

**Validation** (both engines): moving joints; the mesh files; link masses above 0; physical inertias (positive, triangle
inequality); limits in order; Pinocchio loads it; MuJoCo compiles it and its compiled mass equals the URDF's moving links (MuJoCo
fuses the base and what is fixed to it into the world); it holds its pose: each joint's gravity torque at the zero pose within
its effort.

**The output folder** (`DIR`, default `./<file>_robot`): `cache/` (the parts, read and meshed once), `robot.json` (the robot's
definition, saved as it is edited; robot-studio's `cad_robot.json` is the same format: `--spec` starts from one), `robot/`
(`<name>.urdf`, its meshes, `<name>.yaml`: a robotnode config with the joints, the tip and drives from the efforts) and
`project.yaml`: [robot-studio](https://github.com/waxz/robot-studio) opens `DIR` and moves the robot in MuJoCo, Steel or Isaac Sim.

## Install

```
pip install -e .            # numpy, trimesh, viser, viser-webui, cadquery-ocp (OpenCascade)
pip install -e .[check]     # MuJoCo and Pinocchio for the validation
python tools/get_solidcraft.py      # optional: SolidCraft (pinned, checked): its command line (exact masses, Linux x86_64) and its web editor (Edit)
```

`step_parts.py` and `urdf_builder.py` come from robot-studio's worldstudio (2026-12-26), copied so this runs on its own.

## Checked (2026-12-27, the reBot B601-DM's STEP: 326 parts)

Read and meshed in a few minutes (kept after); 164 axes at Ø ≥ 4 mm, the arm's six joint lines among the first seven. Links from
the sub-assemblies and joints from the axes gave 8 links and 7 joints. Both engines' URDFs passed every check: own 7.00 kg in
5 s, SolidCraft 6.87 kg in about 45 s (71 of 71 parts matched); the 0.13 kg between them is two motor parts whose meshes are not
closed solids (their convex hulls). The page: the tree, selection both ways, Isolate and Show all, the axes and a measure (j2 to
j3: parallel, 264.00 mm), a joint's detected axis, faces picked by a click in the 3D view, the export. Tried in a headless
browser with software rendering, not with a mouse on a real screen.

The round trip (2026-12-27): SolidCraft's command line deleted one linked part (the arm handle) and wrote the assembly again (a
69 MB STEP, 336 parts: SolidCraft writes each solid of a multi-solid part as a part of its own, named SOLID). Loaded in the page
(uploaded, then again by its path): 70 of the robot's 71 parts found again, 5 of them split into several solids, the handle
reported missing; the URDF from it passed every check. Saving over the open file (touched) read it again by itself in about a
minute. SolidCraft's web editor opened from the page with its API; editing in it by hand was not tried here.

Editing the STEP in place without a download: what was tried and what works, [docs/edit-in-place.md](docs/edit-in-place.md).

Assembly edits (2026-12-27, the reBot): the arm handle deleted and the gripper (49 parts) moved 20 mm in one edit: written in about
20 s, opened in about 36 s (read and meshed again); 70 of 70 linked parts carried over, link3 one part fewer; the new file has
325 parts with their names, the gripper 20 mm along; Undo Edit brought the original and the robot back.
