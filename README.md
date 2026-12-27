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
| ![A part selected and isolated: its axes listed under it and drawn; Exit Isolation over the view](docs/images/2-part-axes.png) | ![A joint's dialog: its axis from the bores its links share](docs/images/3-joint-dialog.png) |
| **Axes of the selected part**: select a part, Isolate: its bores and shafts listed under it (shared by 2+ parts; a bolt circle as one row) and drawn | **Joint dialog**: the axis from a detected bore (the joint's links' axes drawn, both links' first), its point, limits; ✓ Apply ✕ |
| ![Create URDF: the engine, the checks](docs/images/4-create-urdf.png) | ![Move / Rotate: an assembly edit on the STEP itself](docs/images/5-assembly-edit.png) |
| **Create URDF**: the engine (SolidCraft's exact solids or the own), the checks it passed | **Assembly edits** on the STEP itself (server side, OpenCascade): delete, move or rotate, replace, insert, undo |
| ![The exploded view along the joints: the joint arrows and the axes move with the links](docs/images/6-explode.png) | ![The joint panel: the arm moved by its joints, each joint's gravity load against its effort](docs/images/7-joint-panel.png) |
| **Exploded view**: robot links out of their parents along their joints, the joint arrows and bores' axes with them; Distance, Spread, Animate, Collapse | **Joint panel** (Motion): a slider each, the parts moved by the joints, each joint's gravity load against its effort; Home, Sweep, Random, As built |


A **workflow bar** under the ribbon leads the work: Open STEP › Prepare › Links › Joints › Mass › Create URDF › Simulate, each step
with its state and what it lacks, the next one outlined; a click on a step opens what it needs.

Laid out as SolidWorks and NX are: a **ribbon** of commands by task over the whole width (Assembly, Robot, Evaluate, Export);
on the left the **navigators** (Assembly: the parts, each with its bores and shafts under it; Robot: links and joints as a chain)
with a **selection bar** (type filter, search, the axis filter); a command opens its **dialog** above the navigators (PropertyManager / docked dialog:
✓ OK, Apply, ✕ Cancel, which undoes what the dialog changed); the 3D view has the **heads-up toolbar** (view commands only); a **cue
line** at the bottom says what to do next, beside the status (selection, parts, robot, MMGS).

- **Parts**: the assembly tree (assemblies, sub-assemblies, parts; same-named parts numbered `<1>`, `<2>`). A click selects (Ctrl
  adds, Shift a range), a double click zooms, the eye hides or shows, a right click isolates, hides or puts the parts into a robot
  link. A click in the 3D view selects too (Ctrl + click adds, Shift + drag a box). The heads-up toolbar over the 3D view: zoom
  to fit, to the selection, in, out; the **view orientation** menu (Front, Back, Left, Right, Top, Bottom laid out as an unfolded
  cube, two isometric views, aim at the selection, turn 90° left, right, up, down, roll); hide, show all; **Isolate**, which
  becomes **Exit Isolation**, with an "Isolated: N of M parts shown · Exit Isolation" bar over the view (as SolidWorks has it);
  transparency; the exploded view. Keys: H, Shift + H, I (isolate / exit), F (fit), Z (zoom to the selection), + and −, 1–7 (the
  standard views), arrow keys (turn 15°, with Shift 90°), Space (the view menu), E (explode), Esc (also exits isolation).
- **Axes**: the bores and shafts found on the meshes; coaxial cylinder faces of several parts (within 2° and 1 mm) are one axis,
  so a joint shows as one line through the motor, its bearing and the next link's bore. Each axis is listed **under the parts it
  goes through** in the Assembly navigator (a part with axes has a ⌀N badge and opens to them; a selected part opens by itself),
  with the other parts it is shared with and the joint on it; only those **shared by 2+ parts** unless asked (the joint
  candidates), alike holes (a bolt circle) as one row. The selected parts' axes are drawn; **Isolate** shows the parts alone with
  them. A click on an axis draws it red; Ctrl + click a second measures the angle and distance; a right click uses it for a joint.
  In a joint's dialog the axes through its link and its parent are drawn, those through both first.
- **Axes picked in the 3D view**: every drawn axis line can be clicked (a faint tube round it takes the click). While picking (on
  by itself in a joint's dialog; Robot → *Joint Axis from 3D*; a link's right click → *Joint axis from the 3D view…*), a click on a
  part takes the axis nearest the click among the shown parts (the clicked part's own first; none if the click is further than
  6 % of what is shown). In a joint's dialog the picked axis becomes that joint's axis and point at once; otherwise a menu at the
  click offers the joints it may be for (★ through both the link and its parent, then through either; the rest folded), and the
  choice opens that joint's dialog. A bar over the view says what a click does; Done or Esc stops.
- **Explode**: sub-assemblies out from the middle, or robot links out of their parents along their joints (a screw in no link goes
  with its assembly's link); a Distance slider with its number (%), 0 / 50 / 100 / 200 % steps, Spread (each group's parts apart),
  ▶ Animate and Collapse (eased), the view fitted after a change. **The axes and the joint arrows move with their parts** (an axis
  through parts pulled apart is drawn in each of them). While exploded, a bar over the view keeps a slider and Collapse.
- **Binding** (which link a part is in): in the Assembly navigator a part in a link has the link's colour down its left edge and
  its tag (**link3 →**: a click opens the link in the Robot navigator); a structural part in no link is marked ⚠ (not in the
  URDF), a screw or nut in none ○; an assembly shows its link's tag (all its parts in one), or "N links", and ⚠N for its parts in
  none. A **status card** on top: structural parts in links (a bar), those in none (Select, List them: the "Not in a link"
  filter), screws and nuts left out (their mass not counted), axes.
- **Robot navigator**: choosing a link highlights its parts, draws its joint's arrow and its own axes in the 3D view, and fills
  the **details card** on top: parts (→ to them in the Assembly), mass, the links it carries, its joint (type, axis, state:
  on a bore or not, limits, effort, speed; while the simulator runs, its slider and load), and Edit link, Edit joint, Axis from 3D,
  Zoom to, Isolate with parent, Move.
- **Motion** (a light simulator, `sim.py`: plain Python and NumPy, 50 Hz, no physics engine): the **Joint Panel** has a slider and a
  number for each joint's target, where it is, and its **gravity load** against its effort (green, amber above 70 %, red over: the
  joint is marked overloaded, it does not sag). Each joint moves at its speed (the joint's velocity) with a smooth start and stop,
  in its limits; the parts move with their links (T(child) = T(parent) · M(joint, q), the chain the URDF will have), the joint
  arrows and axes with them. Home, Sweep (each joint to its limits and back), Random pose, Stop, As built; a speed factor. Not
  here: dynamics, contacts, self-collision (Create URDF, then robot-studio's MuJoCo, Steel or Isaac Sim).
- **Robot**: links (their parts, a material or a typed mass), joints (parent, type; the axis from a detected axis, faces picked in
  the 3D view, ±x/±y/±z or typed, ⇄ Flip; its point; limits, effort, speed). *Links from sub-assemblies* and *Joints from axes*
  make a first guess. Masses and inertia from the meshes.
- **One thing at a time on the left**: with no command open, the navigator and its card (Assembly: the status card, the filters,
  the parts with their axes; Robot: the link's details card and the chain); a command that is a panel of its own (Joint Panel,
  Exploded View, Mass Properties, Create URDF, Export to Studio, Open, Edit, Insert) takes the whole left side; one that works on a
  selection (Link, Joint, Delete, Move, Replace, Measure) keeps the navigator under it, without the cards.
- **Colours**: the STEP's own colours are read (OpenCascade XCAF, `step_colors.py`: a part's, and a face's when it has its own),
  and a colour can be bound to a part (its swatch in the Assembly navigator, or right click → Colour…) or to a link (the link's
  dialog: the colour of its parts that have none). A part's colour: bound > the STEP's > its link's > grey; its faces keep the STEP's
  own colours unless one is bound to the part. Robot → **Part Colours** shows them. In the URDF (own engine) each link's visual is
  split by colour: a mesh and a `<material><color rgba>` a colour.
- **Export**: create and validate the URDF with one of two engines, then write a robot folder. **Export to Studio** does the same
  and writes the project into robot-studio's examples workspace (`$STUDIO_EXAMPLES`, by default
  `robot_studio-commands/examples`): `<name>/project.yaml` (the robot, the STEP as its CAD model), `robot/` (URDF, coloured meshes,
  robotnode config), `cad_robot.json`; open it with `worldstudio/run.sh studio examples/<name>`. It writes only a new folder or one
  it wrote before (marked `.model-crafter`).
- **Simulation options** (Create URDF and Export to Studio): the **simulator** (runner.kind: none, MuJoCo, Steel, Isaac Sim), the
  **drives** (robot/<name>_actuator.yaml: the simulator's position drive, `implicit`; an explicit PD on a DC motor's torque-speed
  line, `pd_dc_motor`; an MIT-mode drive, `mit`: q*, dq*, kp, kd and a feed-forward torque each cycle, quantised on the MIT frame,
  with a bus delay and a current loop) and the robotnode **controller** (the task controller: position, a setpoint with its gains;
  or MIT, the drive's gains and the feed-forward torque each cycle). The gains give the full effort at about 6° off; for an explicit
  drive (1 ms step) they follow robotnode's own stability rule from each joint's inertia (Pinocchio: kd dt / J at most 0.5, 0.2 with
  the MIT drive's delay; kp at most kd² / 4J), an MIT drive's inside its frame's ranges; what was lowered is written in the file.
  Isaac Sim takes no MIT drive. Checked with robotnode's selftest in MuJoCo on the reBot: all three drives put the gripper within
  0.06 mm of a target 3 cm below its built pose in 4 s.
- **Link frames** (the link dialog → Frame): each link's x, y, z, not only its joint axis. Presets: *as the robot's frame*
  (the default: parallel to the base's frame as built), *z along the joint* (x the CAD axis most square to it), or z and x chosen
  from the CAD's ±x, ±y, ±z and the joint axis (y = z × x). The base's frame is the robot's own, the URDF's root: *face CAD −x* turns
  a robot drawn facing −x (the reBot's STEP) to face +x, as ROS expects. A frame's origin stays at its joint's point, and the joint
  axis keeps its direction in space; the open link's frame is drawn in the 3D view (x red, y green, z blue). Both engines get the
  same frames (`frames.reframe` rewrites the URDF: joint origins and axes, visuals, collisions, inertias turned into the new frames;
  masses, inertia matrix and gravity torques unchanged, checked to 1e-8).
- **End effector** (the link dialog → End effector): the link robotnode moves (its `tip`; default: the end of the longest chain),
  a tool point on it (typed, or the middle of the selected parts: the fingertips) and the tool's own frame. With a point or a frame,
  a fixed link `tcp` is added there and is the tip. Drawn in the 3D view with the link's frame.
- **Simplify for simulation** (Create URDF, Export to Studio): always one URDF link a robot link (SolidCraft writes one a part
  placement, 114 for the reBot: folded into their robot links, masses and inertias added; the massless sub-assembly links go), the
  visuals of a link joined, one mesh a colour, cut down to a detail (normal ~25 k faces a link, fine, coarse, or full), and convex
  collisions (a hull a part, or one a link: what MuJoCo and Isaac Sim collide anyway). On the reBot: 114 → 8 links, 1.53 M → 175 k
  visual faces, 41 → 12 MB; robot-studio's view moves the robot in 3.4 ms a frame instead of 32 (viser's URDF moves a node a joint),
  MuJoCo steps 4x faster; the physics is unchanged.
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
