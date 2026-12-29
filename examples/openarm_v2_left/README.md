# OpenArm 2.0, the left arm

Enactic's OpenArm 2.0: the left arm and its gripper, 262 of the STEP's 564 parts in 10 links, 7 joints and 2 fingers, 6.13 kg. The robot
built equals Enactic's own URDF. Its masses are given, not weighed: the STEP's motors are simplified and no part has its material, so
changing a part does not change the mass.

The STEP is not here: `OpenArm 2.0/OpenArm_2.0.STEP` of
[enactic/openarm_hardware](https://github.com/enactic/openarm_hardware) 2.0.0. From this repository's folder:

    ./run.sh STEP
    python -m model_crafter build STEP --out OUT [--studio]

`--studio` also writes the project `crafter_openarm` in robot-studio's examples.

Sources: the shapes from enactic/openarm_hardware, CERN-OHL-S-2.0; the numbers from enactic/openarm_description, Apache-2.0.
