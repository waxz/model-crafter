# model-crafter

A STEP assembly in the browser, made into a robot. One local web page: the 3D view (viser) and an HTML panel on one port
([viser-webui](https://github.com/waxz/viser-webui)).

```
./run.sh ARM.step [OUT_DIR] [PORT]          # this machine: the venv, viser-webui and SolidCraft set up; http://127.0.0.1:8300
python -m model_crafter ARM.step [--out DIR] [--port 8300]
```

The page opens, reads and writes files as you. On this machine only (the default) it asks for nothing, and
refuses the machine's other accounts (Linux). With `--host` for other machines or
`--allowed-hosts` (a tunnel) it asks for a key: open the address it prints (`…/?key=…`) once in each browser. The key is new at each start,
or `$MODEL_CRAFTER_KEY` (when that is set, it is asked for on this machine too). An export replaces `DIR/robot/` and `DIR/project.yaml` only
when model-crafter wrote them. The page may be open twice: a change made in one shows in the other, and one made on an older robot is refused. Without https the key and the files travel unencrypted.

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
  make a first guess. A file with no sub-assemblies (a maker's arm, one body a link) gives a link a part, in the order of their names. Masses and inertia from the meshes.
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
  it wrote before (marked `.model-crafter`; a README or other files of yours in it are left). Where: both dialogs (Create URDF: *also write
  it as a studio project*) pick the **workspace** (the studios beside this repository, or any folder typed) and the **project** in it (one
  model-crafter wrote, or a new name). Without the page: `build ... --studio NAME --workspace DIR`.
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
- **Masses of a simplified STEP** (Evaluate → Mass): a vendor's STEP is simplified, so a part's volume times a density is often
  not its mass. A bought part (a motor, a bearing) is a plain solid where the real one is a housing with windings, magnets and air;
  a printed part is solid where the print is walls and infill. The parts are sorted by the STEP's own groups (printed, bought,
  machined): printed parts take a filament and a fill, bought parts their datasheet mass (one a kind, for every copy; spread over
  the part's exact shape, so its inertia keeps its form), the rest a material; any selection can take a material, a fill or a mass.
  Volumes, centres and inertias are exact (the STEP's solids). On the reBot: 7.34 kg with everything aluminium, 4.64 kg with the
  printed parts PLA at 50 % fill, the Damiao motors at their listed 0.375 and 0.300 kg and the bearings and rail steel (Seeed's
  own URDF: 4.93 kg; the 253 screws left out of the links weigh about 0.2 kg more).
- **One view at a time**: the open command is a tab beside the Assembly and Robot navigators (its OK, Apply, Cancel there); each
  takes the panel's whole height, none is stacked on another, and a long command is split into tabs across its top (Link: Parts,
  Frame, End effector, Mass; Mass: Links, Printed, Bought, Machined, Selection; Create URDF: Engine, Simplify, Simulation, Reference,
  Result). The 3D view shows what the step needs: the detected axes while exploring the assembly or editing a link, a joint or a
  measure; elsewhere the parts, the joints' arrows and every link's origin frame (the open link's larger, the tool frame tcp).
  Over the view: ⌀ Axes (everywhere) and ⊥ Frames (all, the open link's, none).
- **First mass estimates**: each part from its exact volume and a density for its kind (printed: PLA at 50 % fill; a motor:
  2.9 g/cm³, an actuator's mass over its outer solid, as Damiao's 43xx have it; bearings, rails, gears, pins: steel; machined:
  aluminium), marked "estimate" until a datasheet's mass or your own replaces it; a link's typed mass is marked "typed" (it replaces
  its parts' masses). On the reBot the estimates alone give 5.06 kg (Seeed's URDF: 4.93 kg; the motors 0.372 and 0.287 kg against
  the listed 0.375 and 0.300).
- **Reference URDF kept with the robot** (Check Robot → Reference): the vendor's URDF compared with the definition all along (no
  URDF built): each joint's place, its sense, its limits and drive, each link's mass, the robot's facing; **Make it agree** flips the
  joints that turn the other way, turns the base's frame, takes the reference's limits, efforts and speeds, and (if asked) its link
  masses. The reBot then agrees with Seeed's URDF but for two link masses.
- **Motors** (Joint → Drive → motor; Check Robot → Motors): robot-studio's actuator library (robotnode/actuator_library.yaml,
  datasheet numbers with their sources). The motor on each joint's bore is found by its part's name (the reBot: DM-J4340P on j1–j3,
  DM-J4310 on j4–j6); a joint's motor gives it its torque limit and speed, the motor parts their mass, and the drive file its armature
  (rotor inertia × ratio²: 0.032 and 0.0018 kg·m²), friction and damping (the library's estimates where no datasheet gives them).
- **Agreeing with the vendor's URDF**: Make it agree can also take the reference's joint frames and points (the URDF's joint origins
  and link lengths as its) and its link inertias (mass, centre, inertia given to each link; the reference's extra joints, a gripper's
  fingers, with the last link). The URDF made is then checked against the reference number by number (`review.agreement`): each joint's
  origin, frame, sense, link length, limits, torque and speed, each link's mass, centre and inertia. On the reBot, after Make it agree
  with every option: every origin and frame 0 mm and 0° off, lengths 20.08 / 264 / 248.54 / 78.31 mm as Seeed's, masses, centres and
  inertias equal (4.929 kg), torques 27 and 7 N·m. Without them, the CAD's own joints already give Seeed's link lengths to 0.1 mm.
- **Builder Config** (Robot or Export → Builder Config): a robot saved before for the same STEP is loaded instead of starting from
  nothing: its links and parts, joints, frames, limits, masses, reference and the builder's options. Looked for beside the STEP
  (`<file>.robot.json`), in this repository's [examples/](examples) and in robot-studio's examples; it fits when its parts (name, volume,
  place) are in the STEP. An output folder with no robot.json takes the first by itself; a robot already begun is never replaced by
  itself (the Assembly card offers it), and is kept beside as `robot.before-….json` when a config is loaded over it.
- **Take the reference's robot** (Check Robot → Reference; `build --reference URDF`): the robot made the vendor's, whole: its links and
  joints by its names (fixed joints, a gripper's fingers and the joint that mimics the other too), frames, limits, drives, inertias and
  colours. The STEP is laid on the reference's meshes (turned about z, shifted) and each part goes to the link whose mesh it lies on; a
  STEP drawn in another pose than the URDF's zero is refused. Create URDF then says whether the URDF is the same robot, link by link
  and joint by joint. The shapes stay the STEP's. On the reBot (examples/rebot_b601_dm) against Seeed's URDF: 10 links and 9 joints,
  4.929 kg, limits equal, origins within 0.000001 mm, frames within 0.0003°; over 200 poses the gravity torques within 4e-6 N·m. The
  surfaces are 0.15 mm apart (median); link6's gripper connector differs by 3.5 mm (the STEP's part is not quite the mesh's).
- **Masses and inertias, the reference's and still live** (Create URDF → Inertia): an inertial taken from the reference is exact but dead:
  another motor does not change it. "Weigh the parts, corrected to the reference" keeps the difference instead: each link is what its
  parts and motors weigh (materials, fills, datasheet masses) plus a fixed correction in mass, centre and inertia (`calibrate.py`,
  robot.json `correction`). As it stands the URDF has the reference's numbers; a motor 100 g heavier adds its 100 g, where it sits. The
  reBot's config is made so: 7 motors at their datasheet mass (3 × 0.375, 4 × 0.300 kg), the parts by Seeed's bill of materials, 4.609 kg
  in all, corrections of 0.320 kg (most in end_link, 0.233, and link2, 0.122). A correction is not a body: it may be negative (the
  fingers). With given inertials, `build.inertia: parts` writes the bare weighing, and the result tells the two apart.
- **The controller's joints** (Create URDF): with a tip chosen, the robotnode config commands the joints down to it; those past it (a
  gripper's fingers) and those that mimic another are left out, and said so.
- **Reproducible**: everything a robot is made from (links, joints, frames, tip, part masses, motors, given inertials, the reference,
  the builder's options) is in robot.json; the export puts a copy beside the URDF (robot/<name>.model-crafter.json) and Export to
  Studio as the project's cad.spec (cad_robot.json). `python -m model_crafter build STEP [--spec robot.json] --out DIR` makes it again
  without the page; on the reBot the URDF and the drive file came out byte for byte the same.
- **The builders' options in the robot's file**, kept as they are changed, so that the next export, by the page or the command line, is made
  the same way:

  | Dialog | robot.json |
  |---|---|
  | Create URDF | `build`: engine, visual detail, collision, colours, inertia, simulator, drives, controller; `to_studio`: also write the studio project; `reference` |
  | Export to Studio | `build.studio`, `build.workspace`: the project and its workspace |
  | Export Asset | `asset`: name, folder (`to`), group, use, description, up, turn, origin, detail, joints, the parts it is made of |
  | Collision Parts | `collide`: for the URDF and the asset |

  `build` uses `build`, and writes the studio project it names only with `--studio`. `asset` uses `asset`; an option given there is kept.
  In the copies that go with an export, a folder in the studio's examples or your home is written from `$STUDIO_EXAMPLES` or `~`.
- **Check Robot** (Evaluate → Check Robot, and the workflow bar): the robot reviewed (`review.py`), each finding with its step, why,
  and a button to its fix: ✗ wrong (a simulator would be fed nonsense), ⚠ most likely wrong, ⓘ worth a look. Links: links with no
  parts, structural parts in none, screws left out (their mass). Joints: off every bore, default ±180° limits, every joint on the
  default drive, a joint that cannot hold the arm as built. Frames and tip: the robot facing CAD −x or ±y instead of its +x (with an
  Apply that turns the base's frame), a frame whose x and z are along each other, no tool point. Mass: printed parts weighed as
  solid, bought parts with no datasheet mass, a link whose density is outside 300–8000 kg/m³. The workflow bar takes its states from
  these (a step ! when it has a warning; Frames · tip is a step of its own); a URDF is out of date when anything it is made of
  changes (links, joints, frames, tip, masses, colours).
- **URDF checks and a reference** (Create URDF): the checks (✓ / ✗) and the URDF's warnings (too many URDF links or visual faces for
  the studio's view, a link of under a gram, an inertia too big for the link's size). Given the vendor's own URDF, each moving joint
  is compared in order: where its axis is, and the sense it turns (with the reference turned about z to fit: a robot built facing
  another way is the same robot), and the mass each carries. On the reBot it finds j3–j6 turning the other way from Seeed's URDF
  (flip them to match the real motors), the robot turned 180°, and the mass.
- **Edit the assembly** (Assembly → Delete Parts, Move / Rotate, Replace Part, Insert Part, Undo Edit): done on the server with
  OpenCascade (`assembly_edit.py`), on the STEP itself: each edit writes a new version (`DIR/steps/<file>.eN.step`) and opens it: seen at once, the saved file read back
  and compared after (another edit or an export waits for that; a file that cannot be read back takes the edit back);
  the robot's links are carried over exactly (the edit moves the robot's record of the parts it moved); Undo Edit opens the
  version before, with the robot as it was; Free Disk Space removes the files of undone edits (about 54 MB an edit for the reBot). A sub-assembly whose parts are all selected is deleted or moved as a whole. A link whose parts
  all moved takes its joint, frame, given inertia, correction and tool point along (the links on it stay unless they are moved too); one
  moved in part keeps its joint, and the cue line says so. A part inside a sub-assembly that is placed more than once is refused: the edit
  would change every copy.
- **The SolidCraft view** (*✎ SolidCraft* over the 3D view): the editor fills the window, model-crafter is one side panel on its right (commands,
  workflow, navigators, the open command; dragged wider, or folded away with ▸), in the same dark look. A
  part selected in the tree is selected there and the other way round, isolated parts too; the joint panel moves the parts there. Edit
  shapes, move, delete or add parts: the bar counts what is not in the robot yet, and *Create URDF* takes it along (*Update the robot*
  does only that), the links kept, with no saving back by hand. *Fast viewer* goes back. The first time, a STEP is converted once
  (the 35 MB reBot: about 2 minutes); after that it opens in about 25 s. Needs SolidCraft's web editor and its command line.
- **The FreeCAD view** (*✎ FreeCAD* beside it): the same side panel and the same way of saving, with FreeCAD 1.1 running in the browser as
  the editor ([freecad-web](https://github.com/Virtastic/freecad-web), LGPL). It reads the STEP itself (no conversion before; the 35 MB reBot
  opens in 40–60 s). Select a part and press *Edit this part*: FreeCAD's sketches, pockets, pads and fillets then work on it where it is; a part
  that is used many times is changed in all its places or only in this one, as you choose. Moving, deleting and new solids work without.
  Ctrl+S or *Update the robot* puts the changes into the robot, *Create URDF* does it by itself. Install once with
  `python tools/get_freecad.py` (443 MB). Needs Chrome or Edge 137 or newer. **Reloading the page loses what is not in the robot yet.**
- **The same view with FreeCAD on this machine** (Linux or WSL; recommended): `python tools/get_freecad_native.py` once (785 MB, no root), then *✎ FreeCAD*
  uses it by itself: FreeCAD runs here and the page shows its window. The browser holds only a picture; FreeCAD and the reBot take about 1 GB
  here. A reload of the page loses nothing, stopping model-crafter does. In WSL it asks first when Windows has less than 2.5 GB of
  memory left: when that runs out, WSL is stopped with everything in it. `?fcweb` in the address: the browser's FreeCAD; `MC_FREECAD_GL=cpu`: not
  drawn by the graphics card.
- **Edit in SolidCraft** (the shapes, with [SolidCraft](https://github.com/tangency-labs/solidcraft)'s web editor): *Edit the
  selected parts* opens them in the editor over the page, where they are in the assembly and without the rest; *Save back to the robot* puts
  the changed ones into the assembly and opens it as a new version, the links kept, with a list of what changed; Undo Edit opens the one
  before. *Edit the whole STEP* does it with every part (minutes for a big file). No download or upload; a localhost or https address is needed ([docs/edit-in-place.md](docs/edit-in-place.md)). By hand: *Download the STEP*, edit it anywhere, *Load the
  edited STEP*, or *Open STEP…* by its path. The open
  file is watched: saved over, it is read again. The robot's links keep their parts: each part found again by name, volume and
  place, a renamed part by volume and place, a reshaped part by its name (when only one part can be meant), a part written as several solids by the solids inside its box whose volumes add up;
  what is not found is reported and left out of its link.

| engine | masses and inertias | URDF links | needs |
|---|---|---|---|
| own (`urdf_builder`) | exact, from the STEP's solids (OpenCascade's BRepGProp: `step_mass.py`, kept in the cache; a part with no solid found: from its mesh) | one a robot link; collision hulls | nothing more |
| [SolidCraft](https://github.com/tangency-labs/solidcraft) | exact, from the solids | one a part placement, folded into its robot link | its command line: `python tools/get_solidcraft_cli.py` |

*auto* uses the own engine. On the reBot both agree to 0.01 % on every link's mass, centre of mass and inertia (7.338 kg); the
own engine takes 5 s, SolidCraft 44 s. The meshes alone were 1.7 % heavy in all, a part up to 85 % off (a mesh that is not a
closed solid). SolidCraft stays for the edit round trip and as a second opinion. The SolidCraft engine reads the STEP itself (a few minutes the first time,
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

## A fixed asset instead of a robot (`asset.py`)

A STEP of equipment that stands still (a table, a cabinet, a bin, a fence, a fixture) becomes an asset of robotnode's world without links or
joints: *Export → Export Asset*, or

```
python -m model_crafter asset FILE.step --out DIR [--name N] [--to .../robotnode/assets/library] [--up z|y|x] [--turn DEG] [--kind work_table]
```

It writes `<name>/<name>.urdf` (one fixed link), `meshes/` and `asset.yaml`. What is seen: a mesh a colour, cut down to the detail. What
collides, a part at a time: a box or a cylinder when the part fills 97 % of one; a part of flat square faces cut into boxes (a bin stays
open); a slim profile or tube as the bar round it; the rest in convex pieces, small or nearly convex parts as their hull. Fasteners and
parts under 3 % of the size do not collide. The result is compared with what is seen, looking straight down, and a closed hollow or a
part that does not collide is said. That check does not see an opening in a side.

**Which parts collide is yours to choose** (*Export → Collision Parts*, or a right click on a part): only a pusher's plate, the wheels, a
belt and its rails, say. The view shows it: orange collides, grey is only seen (things pass through it), red is a sensor's beam. A part collides
as it fits, as a box, a cylinder or a hull round it (however small it is), or not at all; the parts without a choice do as one setting
says: collide as they fit, in convex pieces, or not at all. The choices are kept in `robot.json` ("collide") and hold for Create URDF too, where
the shapes are always convex hulls (the own engine; SolidCraft's ignores them). Change them and export again: what was written by hand into the
asset.yaml stays. Without the page, by the parts' names:

```
python -m model_crafter asset FILE.step --out DIR --collision none --collide plate --collide "*_tyre=cylinder" --collide "ray_*=curtain" --no-collide "leg_*"
```

**A sensor's beam** collides with nothing: robotnode's sensors look along a line. Draw a slim rod from where the sensor looks to where it ends
and choose it as *Sensor beam* (a photo-eye) or *Light curtain* (all such rods together: one laser banner; 16, 24 or 32 of them). It becomes the
asset.yaml's `sensors`, not a shape: not drawn, not weighed. A beam on a link that moves does not move with it; the export says so.

- `--to` a library of robot-studio's: listed there by its name. Elsewhere: named in project.yaml by its URDF's path. A folder model-crafter
  did not write is never replaced; the sensors (beams) and description written by hand into asset.yaml are kept by the next export.
- Flat sheets, frames and boxes take under a second. Curved castings are split by V-HACD: the reBot's 326 parts, the worst case tried,
  took 69 s and made 641 shapes, too many for a busy world.
- **A machine** (a belt, a pusher, a lift, a turntable): `--joints` writes one link a link of the robot definition (`DIR/robot.json`, made in the
  page as a robot's is, or `--spec FILE`), with its joints, limits and masses. The asset.yaml then also has `surfaces` (which links carry
  parcels, how fast), `actuators` (each joint's motor and what its positions are called; one a joint is written when there is none) and
  `accel`: yours to change, kept by the next export; a new one starts with what `robot.json` says under `asset.machine` (robotnode/README.md "Machines from files" has the format). Export it without
  `--joints` again: refused, its joints would be lost. In the page: Export Asset, "a machine: with its links and their joints". world-studio's `examples/crafted_line`
  is a line of seven such machines.

## Examples

[examples/](examples): eight machines of a parcel line with their STEPs, and three robots (reBot B601-DM, OpenArm 2.0, ABB IRB 1200) whose
STEPs come from their makers. Each has its links, joints and the builders' options in its robot.json.

```
./run.sh examples/machines/push_diverter.step
```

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
minute.

Editing the STEP in place without a download: what was tried and what works, [docs/edit-in-place.md](docs/edit-in-place.md).

Assembly edits (2026-12-27, the reBot): the arm handle deleted and the gripper (49 parts) moved 20 mm in one edit: written in about
20 s, opened in about 36 s (read and meshed again); 70 of 70 linked parts carried over, link3 one part fewer; the new file has
325 parts with their names, the gripper 20 mm along; Undo Edit brought the original and the robot back.
