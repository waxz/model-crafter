# Machines of a parcel line

Each `NAME.step` has its `NAME.robot.json` beside it.

| Machine | Moves | Collides, or sees |
|---|---|---|
| belt_2m | a belt, 2 m long, 0.75 m high | belt, rails |
| belt_high | a belt, 1.5 m long, 1.75 m high | belt, rails; a photo-eye |
| push_diverter | a belt, and a paddle that slides 650 mm across it | belt, rails, paddle |
| wheel_diverter | 24 driven wheels that turn 60 degrees each way | wheels, rails |
| turntable | a round deck of belts, 0 to 180 degrees | belts |
| elevator | a belt deck, up 1 m | deck |
| photo_eye | nothing | one beam |
| laser_gate | nothing | a light curtain of 24 beams, looking down |

Open one:

    ./run.sh examples/machines/push_diverter.step

*Export > Export Asset* has its settings filled in. Or make the asset without the page, in `OUT/assets/push_diverter`:

    python -m model_crafter asset examples/machines/push_diverter.step --out OUT

`asset.machine` in the robot.json says what robotnode is to know of it (how fast its belt runs, its motors' named positions); a new
`asset.yaml` starts with that.

world-studio's `examples/crafted_line` is a line of these machines; its `cad/make.py` draws them (simple boxes and cylinders, no maker's CAD).
