# model-crafter

A STEP assembly in the browser, made into a robot. One local web page: the 3D view (viser) and an HTML panel on one port
([viser-webui](https://github.com/waxz/viser-webui)).

```
python -m model_crafter ARM.step [--out DIR] [--port 8300]      # http://127.0.0.1:8300
```

- **Parts**: the assembly tree (assemblies, sub-assemblies, parts; same-named parts numbered `<1>`, `<2>`). A click selects (Ctrl
  adds, Shift a range), a double click zooms, the eye hides or shows, a right click isolates, hides or puts the parts into a robot
  link. A click in the 3D view selects too (Ctrl + click adds, Shift + drag a box). One **view bar** for every tab: Isolate, Hide,
  Show all, Zoom, see-through, colours by kind or by robot link, the joints' arrows. Keys: H, Shift + H, I, F, Esc.
- **Axes**: the bores and shafts found on the meshes; coaxial cylinder faces of several parts (within 2° and 1 mm) are one axis,
  so a joint shows as one line through the motor, its bearing and the next link's bore. A click draws it and selects its parts;
  Ctrl + click a second measures the angle and distance between them; a right click uses it for a joint.
- **Explode**: sub-assemblies, or robot links along their joints, apart; then the parts apart.
- **Robot**: links (their parts, a material or a typed mass), joints (parent, type; the axis from a detected axis, faces picked in
  the 3D view, ±x/±y/±z or typed, ⇄ Flip; its point; limits, effort, speed). *Links from sub-assemblies* and *Joints from axes*
  make a first guess. Masses and inertia from the meshes.
- **Export**: create and validate the URDF with one of two engines, then write a robot folder.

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
python tools/get_solidcraft_cli.py   # optional: SolidCraft's command line (Linux x86_64, about 180 MB, pinned and checked)
```

`step_parts.py` and `urdf_builder.py` come from robot-studio's worldstudio (2026-12-26), copied so this runs on its own.

## Checked (2026-12-27, the reBot B601-DM's STEP: 326 parts)

Read and meshed in a few minutes (kept after); 164 axes at Ø ≥ 4 mm, the arm's six joint lines among the first seven. Links from
the sub-assemblies and joints from the axes gave 8 links and 7 joints. Both engines' URDFs passed every check: own 7.00 kg in
5 s, SolidCraft 6.87 kg in about 45 s (71 of 71 parts matched); the 0.13 kg between them is two motor parts whose meshes are not
closed solids (their convex hulls). The page: the tree, selection both ways, Isolate and Show all, the axes and a measure (j2 to
j3: parallel, 264.00 mm), a joint's detected axis, faces picked by a click in the 3D view, the export. Tried in a headless
browser with software rendering, not with a mouse on a real screen.
