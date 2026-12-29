# Examples

A project is a STEP and its `robot.json`: the links, joints, what collides, and the options of the three builders (Create URDF, Export to
Studio, Export Asset). The page opens with them and keeps what you change in the output folder's own `robot.json`; the files here stay as
they are.

| Folder | What | STEP |
|---|---|---|
| [machines](machines) | Eight machines of a parcel line: belts, diverters, a turntable, a lift, sensors | here |
| [rebot_b601_dm](rebot_b601_dm) | Seeed's reBot arm with its gripper, 6 joints | from Seeed |
| [openarm_v2_left](openarm_v2_left) | Enactic's OpenArm 2.0, the left arm, 7 joints | from Enactic |
| [abb_irb1200](abb_irb1200) | ABB IRB 1200-5/0.9 Gen2, 6 joints | from ABB |

Open a STEP of any of them, wherever it is: its robot is found by its parts. From this repository's folder:

    ./run.sh examples/machines/push_diverter.step

The robots' options name a project in robot-studio's examples (`crafter_...`) and the maker's URDF to compare with, from
`$STUDIO_EXAMPLES` (`run.sh` sets it when world-studio is beside this repository). Without it the robot is still built, only not compared.
