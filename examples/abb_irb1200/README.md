# ABB IRB 1200-5/0.9 Gen2

A STEP with no sub-assemblies, one body a link: 7 links, 6 joints, 44 kg.

- **Joint axes** from the bores between the links; limits, speeds and the 44 kg from ABB's datasheet 9AKK108471A3483.
- **Estimated:** each link's mass (the 44 kg shared by volume; the STEP is only the outer shape) and the joint torques (ABB gives none).
  Good for reach, layout and motion. Do not size a motor or judge a load with it.

The STEP is not here and has no open licence: download it from ABB (document 9AKK108471A3961), and do not put it or the meshes made from it
in a public repository. From this repository's folder:

    ./run.sh STEP
    python -m model_crafter build STEP --out OUT [--studio]

`--studio` also writes the project `crafter_irb1200` in robot-studio's examples.
