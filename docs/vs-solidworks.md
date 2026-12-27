# model-crafter (with SolidCraft) against SolidWorks

What a SolidWorks user does with an assembly on the way to a robot model, step by step: what SolidWorks offers, what model-crafter
offers, and what SolidCraft (0.73, its desktop or web app, and its command line that model-crafter drives) adds. The SolidWorks
column is written from SolidWorks' documented features, not checked side by side against an installation. The SolidCraft column
is from its own feature list (`solidcraft-cli commands`, 1 247 commands) and what was tried here.

✓ done · ◐ partly · ✗ not there · — on purpose not there.

## 1. Open and browse an assembly

| | SolidWorks | model-crafter | SolidCraft |
|---|---|---|---|
| Open a STEP assembly, keep its tree | ✓ | ✓ (OpenCascade; read once, cached) | ✓ (its own reader; products become nested components) |
| Assembly tree (FeatureManager) | ✓ | ✓ assemblies, parts, instances `<1>` `<2>` | ✓ Browser |
| Search / filter the tree | ✓ | ✓ search + kind chips (structural, motors, screws) | ✓ `browser.find` |
| Tree opens to a part clicked in the view | ✓ | ✓ | ✓ |
| Rename, reorder, regroup in the tree | ✓ | — (read only) | ✓ `browser.move`, `browser.group`, `occurrence.reparent` |
| Large assembly mode, lightweight parts | ✓ | ◐ meshes only, cached | ◐ reuses imports from a cache |

## 2. Select and display

| | SolidWorks | model-crafter | SolidCraft |
|---|---|---|---|
| One selection for tree and view; Ctrl, Shift, box | ✓ | ✓ (box: Shift + drag) | ✓ |
| Hide / show (eye, Tab) | ✓ | ✓ eye; H, Shift + H | ✓ |
| Isolate | ✓ Isolate, Exit Isolate bar | ✓ I; Isolate becomes Exit Isolation, and a bar over the view says how many parts are shown, with Exit Isolation | ✓ Ctrl + I, Exit Isolation |
| Transparency | ✓ per component | ◐ everything not selected | ✓ `browser.opacity` per body or placement |
| Zoom to selection / fit | ✓ F | ✓ F, Z, double click, + and − | ✓ |
| Standard views, view selector | ✓ view orientation (Space), view cube | ✓ a view menu laid out as an unfolded cube (Front, Back, Left, Right, Top, Bottom), two isometric views, aim at the selection; keys 1–7, Space; turns of 90° (arrow keys: 15°) and roll | ✓ |
| Heads-up view toolbar | ✓ | ✓ over the 3D view: zoom to fit, selection, in, out; view orientation; hide, show, isolate / exit isolation, transparency, exploded view | ✓ |
| Ribbon (CommandManager), navigators on the left, a command's options in the left pane (PropertyManager; NX: docked dialog, OK/Apply/Cancel), cue line | ✓ | ✓ the same: ribbon (Assembly, Robot, Evaluate, Export), navigators (Assembly with the axes under the parts, Robot), dialogs with OK, Apply, Cancel, a cue line | ✓ its own ribbon |
| Selection bar with a type filter (NX) | ✓ | ✓ kind filter and search over the Assembly navigator | ◐ |
| Colours, appearances | ✓ | ◐ by kind, by robot link | ✓ appearances, materials |
| Display states, configurations | ✓ | ✗ | ◐ configurations (`config.*`), no display states |
| Named views | ✓ | ✗ | ✓ `view.save`, `view.apply` |

## 3. Inspect

| | SolidWorks | model-crafter | SolidCraft |
|---|---|---|---|
| Measure | ✓ | ◐ between two axes only | ✓ `inspect.measure` |
| Temporary axes (every cylinder's axis) | ✓ | ✓ coaxial faces of several parts as one axis, listed under each part it goes through (in the Assembly navigator), filtered, drawn, measured | ◐ hole and round-face origins when picking |
| Section view | ✓ | ✗ | ✓ `inspect.section` (saved sections, measured) |
| Mass properties | ✓ | ✓ per robot link, exact from the solids | ✓ exact, per body and assembly (`assembly.mass_properties`) |
| Interference, clearance | ✓ | ✗ | ✓ `inspect.interference`, `inspect.clearance` |
| Bill of materials | ✓ | ✗ (robot-studio's BOM check) | ✓ `assembly.bom` |

## 4. Explode and motion

| | SolidWorks | model-crafter | SolidCraft |
|---|---|---|---|
| Exploded view | ✓ steps, directions | ◐ one explosion: sub-assemblies, or robot links along their joints, then parts; a distance slider with steps, animate, collapse; axes and joint arrows move with their parts; not saved | ✓ `explode.create`, saved |
| Animate the explosion | ✓ | ◐ in the view (▶ Animate, Collapse), not recorded | ✗ (no command for it in its list) |
| Mates (concentric, coincident, distance…) | ✓ | — joints only | ✓ `assembly.constraint.create` (mate, flush, distance, concentric, insert, parallel, angle, tangent…) |
| Joints, driven motion | ✓ Motion Study | ✓ robot joints (axis from a detected axis, picked faces, ±x/y/z, typed; limits, effort) | ✓ `joint.create`, `joint.as_built`, `joint.drive`, limits, dynamics |
| Simulate the motion | ✓ Motion (physics add-in) | ✓ through robot-studio: MuJoCo, Steel, Isaac Sim | ✗ |

## 5. Edit the model and the assembly

| | SolidWorks | model-crafter | SolidCraft |
|---|---|---|---|
| Sketch, extrude, revolve, fillet, shell… | ✓ | — (Edit in SolidCraft, round trip) | ✓ parametric, with a timeline |
| Edit an imported part's shape | ✓ (FeatureWorks, direct edit) | — | ◐ direct edits on imported solids (fillet, shell, booleans) |
| Add, move, delete parts in the assembly | ✓ | ✓ on the STEP itself (OpenCascade on the server): Insert Part, Move / Rotate (a whole sub-assembly when all its parts are chosen), Delete Parts; Undo Edit | ✓ `component.insert_design`, `occurrence.move`, `occurrence.copy`, `component.delete` |
| Replace a part | ✓ | ✓ Replace Part (its shape from another STEP, in its place) | ◐ `component.replace_with_link` |
| Save the assembly as STEP | ✓ | ✓ the open STEP downloaded | ✓ `file.export_step` |
| Edit, then carry on where you were | ✓ (one program) | ✓ an edited STEP loaded (uploaded, by path, or saved over and watched): the robot's links keep their parts (by name, volume, place; split parts too) | — |

## 6. Make the robot

| | SolidWorks | model-crafter | SolidCraft |
|---|---|---|---|
| Links from the assembly's parts | ◐ the URDF exporter add-in (sw_urdf_exporter) | ✓ from sub-assemblies, by hand, by right click; a link's parts list | ✓ one link a component |
| Joint axes found from the geometry | ◐ the add-in's reference axes | ✓ detected axes, "joints from axes"; an axis picked in the 3D view (its line, or a part near its bore) set as a joint's axis | ◐ faces and holes picked |
| Masses and inertia | ✓ exact | ✓ exact from the solids (both engines: OpenCascade, SolidCraft) | ✓ exact |
| Link frames (x, y, z of each link) | ◐ the add-in's coordinate systems, made by hand | ✓ the robot's frame, z along the joint, or chosen axes; the base's frame turns the robot; drawn in the view | ◐ z along the joint (its export) |
| Tool frame (TCP) | ◐ a coordinate system | ✓ a point and a frame on the end-effector link: a `tcp` link, robotnode's tip | ✗ |
| URDF export | ◐ the add-in (ROS 1 layout) | ✓ two engines, one URDF link a robot link, light visuals, convex collisions; robot folder with a robotnode config | ✓ `file.export_urdf` (also MJCF, SDF; a link a part) |
| The URDF validated (Pinocchio, MuJoCo, gravity hold) | ✗ | ✓ | ✗ |
| Opened in a simulator | ✗ | ✓ robot-studio | ✗ |

## 7. How the work is led

| | SolidWorks | model-crafter |
|---|---|---|
| The order of the work shown | Simulation's study tree: each step (parts, connections, fixtures, loads, mesh, results) with a mark when it is set or wrong; add-ins such as the URDF exporter walk their steps | the **workflow bar** under the ribbon: Open STEP › Prepare (optional) › Links › Joints › Mass › Create URDF › Simulate, each with its state (✓ done, ! needs work, a number: not yet), a one-line reason, the next step outlined; a click opens what the step needs (the dialog, the navigator, the parts to deal with selected) |
| What needs work, where it is | marks in the trees (a red mark on a feature or a study item that fails, a yellow one with a warning) | marks in the Robot navigator: a link with no parts (!), a joint not on any bore or shaft (!), a joint with the default ±180° limits (◐), ✓ otherwise |
| What to do now | the PropertyManager's message box; the status bar's prompts | the cue line: "Next: Links — 8 links · 2 parts in none", and each dialog's own prompt |
| A result made from what has changed since | a study marked out of date (to run again) when the model changes | Create URDF marked "out of date: the robot changed" when the links, parts, masses or joints change after it was made |

## The split

- **SolidWorks** is the full CAD program. Robots come out of it only through an add-in, and it does not check the URDF.
- **SolidCraft** covers most of the CAD: browse, inspect, section, mates, explode, part and assembly editing, STEP and URDF out.
- **model-crafter** covers what is specific to a robot from a vendor's STEP: the detected joint axes, links from sub-assemblies,
  a validated URDF with exact or mesh masses, and the robot folder that robot-studio simulates. It does not edit geometry.

So editing goes to SolidCraft and the robot goes to model-crafter: **edit the part or the assembly in SolidCraft, save it as STEP,
open that STEP in model-crafter** (the Edit command tab: Download STEP, Edit in SolidCraft, Load Edited STEP, Open STEP…; or save
over the open file). The robot's links are carried over to the edited file's parts.
