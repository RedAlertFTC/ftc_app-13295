# BIOBUZZ Field Positions (Pedro coordinates)

Measured from `assets/2026BiobuzzFieldLayout.png` at ~3.18 px per inch and cross-checked against the manual (97 in ALLIANCE AREA, 23 x 11 in LOADING ZONE). Accuracy is about **+/-2 in**: verify anything a path depends on with the Field CAD or a tape measure.

## Coordinate system
- Inches. Origin = audience-left corner. +X to the right (0-144), +Y toward the far wall (0-144).
- Audience wall is Y = 0 (bottom of the layout image). Red ALLIANCE AREA is on the left (X < 0), blue on the right (X > 144).
- Heading in radians, CCW positive, 0 = facing +X. Red robots start facing 0, blue facing pi.

```
  Y=144  far wall            [FLOWER (48,144)]      [GARDEN blue x121-144]
   ^
   |  [LOADING red x0-11, y96-120]
   |                 |HIVE leg|       |HIVE leg|              [FLOWER (144,95)]
   |  RED area        x44-52          x92-100         BLUE area
   |  [FLOWER (0,48)]    HIVE center (72,72)
   |                                          [LOADING blue x133-144, y24-48]
   |  [GARDEN red x0-23]          [FLOWER (96,0)]
  Y=0  audience wall  ----------------------------------> X=144
```

## Alliance zones
| Item | Red | Blue |
|---|---|---|
| ALLIANCE AREA (outside field) | left side, y ~23-120 | right side, y ~23-120 |
| LOADING ZONE | x 0-11, y ~96-120 (far-left) | x 133-144, y ~24-48 (audience-right) |
| GARDEN | x 0-23, y 0-2 (audience wall, left corner) | x 121-144, y 142-144 (far wall, right corner) |
| Staged NECTAR (in ALLIANCE AREA) | left wall near y 72 | right wall near y 72 |
| Starting side (G304) | x 0-72 (columns A-C) | x 72-144 (columns D-F) |

The two alliances' elements are 180-degree rotations of each other about (72, 72), not mirrors.

## FLOWERS (opening at the perimeter wall)
| Wall | Position |
|---|---|
| Far wall | (48, 144) |
| Right wall | (144, 95) |
| Left wall | (0, 48) |
| Audience wall | (96, 0) |

## HIVE
- Frame centered at (72, 72), spanning about x 47-97, y 47-97.
- Red HIVE on the left half, blue HIVE on the right half. Each HIVE has one CELL toward the far wall and one toward the audience wall.
- At staging, red's upward CELL (3 NECTAR) is toward the audience wall; blue's is toward the far wall. The CELLS flip as the HIVE tips.

## Keep-out zones (no robot entry)
Team-supplied, **not in the TU13 manual text**: a 42 x 8 in box surrounds each of the two HIVE legs, long axis along Y.

| Zone | x range | y range |
|---|---|---|
| left_leg | 44 - 52 | 51 - 93 |
| right_leg | 92 - 100 | 51 - 93 |

Position is estimated from the image (size is as stated by the team). Treat as obstacles in every path. `python scripts/convert.py keepout <x> <y>` tests a point. In robot code use `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/season2026/KeepOut.java`:

```java
KeepOut.contains(x, y, padding);                      // is a robot center within padding of a zone?
KeepOut.segmentCrosses(x0, y0, x1, y1, padding);      // does a straight path leg enter a zone?
```
If you change the zone numbers, change them in both `KeepOut.java` and `scripts/convert.py` (`KEEP_OUT_ZONES`).

Pad by the robot's half-width when checking path points; a robot center that is clear of the box can still have its body inside it.

## Not yet known
- Exact start poses: any spot touching your own-side wall that is not in the LOADING ZONE and not touching a FLOWER (G304).
- AprilTag cluster positions/headings on the CELLS (see FIELD.md for IDs).
- The HIVE opening positions you must stand at to LAUNCH into the upward CELL; find these empirically.
