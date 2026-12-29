# reBot B601-DM

Seeed's reBot arm with its gripper: 326 parts in 10 links, 6 joints and 2 fingers, 4.929 kg. The robot built equals Seeed's own URDF
(joints, frames, limits, torques, masses, inertias). A link's mass is what its parts and motors weigh plus a fixed correction, so another
part or motor changes it.

The STEP is not here: `hardware/reBot_B601_DM/reBot_B601_DM_v1.1_20260625.step` of
[Seeed-Projects/reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm). From this repository's folder:

    ./run.sh STEP
    python -m model_crafter build STEP --out OUT [--studio]

`--studio` also writes the project `crafter_rebot_dm` in robot-studio's examples.

Source: Seeed-Projects/reBot-DevArm, CERN-OHL-W-2.0.
