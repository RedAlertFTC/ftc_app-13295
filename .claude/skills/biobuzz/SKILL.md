---
name: biobuzz
description: BIOBUZZ 2026-2027 FTC game reference (presented by RTX). Use whenever the user mentions BIOBUZZ, the 2026-27 game, POLLEN, NECTAR, HIVE tips, FLOWERS, GARDEN, LOADING ZONE, CELLs, or asks about scoring, point values, ranking points, autonomous routines, field layout or coordinates, Pedro paths for this season, keep-out zones, AprilTags on the HIVE, or whether a robot action is legal under the game rules. Use it even when the user doesn't say "BIOBUZZ" but is writing season2026 auto/teleop code that shoots or places game pieces.
metadata:
  version: "0.1.0"
  season: "2026-2027"
  source: "FIRST Tech Challenge Competition Manual TU13 (2026BiobuzzCompManual.txt) + team field layout image"
---

# BIOBUZZ 2026-2027 FTC Game

2 alliances of 2 teams collect **POLLEN** and **NECTAR**, **LAUNCH** them into their **HIVE** to tip it (20 pts each tip, and each tip unlocks more NECTAR), and in the last minute place NECTAR in **FLOWERS** to own them. This is a different game from DECODE: no artifacts, goals, classifier or motif. Don't reuse DECODE assumptions.

## Quick Start

| Element | Fact |
|---|---|
| Match | 30 s AUTO, 8 s transition (robot motionless, G403), 2:00 TELEOP |
| POLLEN | 40 total, yellow, ~2.8 in. 4 preloaded in each robot |
| NECTAR | 8 red + 8 blue, ~3.6 in. Only your own color may be CONTROLLED (G408) |
| Mass (team-measured) | POLLEN 25.4 g, NECTAR 41.3 g. A HIVE tips at ~178-203 g total in the CELL: **8 POLLEN or 5 NECTAR**. At match start, the 4 preloaded POLLEN launched into the staged CELL tip it (verified); see [MEASUREMENTS.md](MEASUREMENTS.md) |
| Control limit | Max **4** elements CONTROLLED at once (G407) |
| Field | 144 x 144 in, 36 tiles of 24 in. Red alliance on the left from the audience view |
| Tip a HIVE | LAUNCH into the upward-facing CELL only (G417) |
| FLOWER scoring | NECTAR may not enter FLOWERS until **60 s remain** (G410, MAJOR FOUL each) |

## Points at a glance (full table in [SCORING.md](SCORING.md))

AUTO: LEAVE 3, PARK 5, HIVE TIP 20. TELEOP: PARK 5, HIVE TIP 20, item left in upward CELL 2, Bottom NECTAR bonus 5, item in an owned FLOWER 2, item in GARDEN 1. Tips are the dominant score; they also drive ranking points (POLLINATOR 1 at 4 tips, POLLINATOR 2 at 7 tips) and unlock NECTAR.

## Field and coordinates

Pedro coordinates: inches, origin at the audience-left corner, +X right, +Y toward the far wall, heading 0 = +X. The audience wall is Y = 0. Red starts on the left (X near 0, heading 0), blue on the right (heading 180 deg).

**The field is rotationally symmetric (180 deg about (72,72)), not mirror symmetric.** Convert a red pose to blue with `x -> 144-x`, `y -> 144-y`, `heading + pi`. A DECODE-style "mirror X only" is wrong here: the red LOADING ZONE is far-left, the blue one is audience-right.

- [FIELD_POSITIONS.md](FIELD_POSITIONS.md) - zones, FLOWERS, HIVE, GARDENS in Pedro coordinates (measured from the field layout image, about +/-2 in) and the **HIVE-leg keep-out zones**
- [FIELD.md](FIELD.md) - dimensions, staging, HIVE/FLOWER/CELL specs, AprilTag IDs
- `assets/2026BiobuzzFieldLayout.png` - the source image

### Keep-out zones (important for paths)
Each of the two HIVE legs has a 42 x 8 in no-entry box. Autonomous paths and any auto-drive must route around them; a Pedro path that crosses the middle of the field between x=44-52 or x=92-100 and y=51-93 is invalid. Check candidate waypoints with `python scripts/convert.py keepout <x> <y>`. The size comes from the team; verify exact placement against the official Field Setup Guide.

## Scripts

```bash
python scripts/convert.py rotate-blue 7 72 0     # red pose -> blue pose
python scripts/convert.py keepout 48 72          # is a point inside a HIVE-leg keep-out zone?
python scripts/convert.py ftc-to-pedro 0 0 90    # FTC (meters, center origin) -> Pedro
python scripts/convert.py tile-center 2 4        # tile center in Pedro inches
python scripts/convert.py all 72 72              # every system for one point
```

## Reference Documentation

- [SCORING.md](SCORING.md) - point values, RP thresholds, when each thing is assessed
- [MEASUREMENTS.md](MEASUREMENTS.md) - team-measured ball masses and HIVE weight-to-tip
- [GAME_RULES.md](GAME_RULES.md) - the rules that change how you write robot code
- [STRATEGY.md](STRATEGY.md) - cycle structure, auto and teleop priorities
- [FIELD.md](FIELD.md), [FIELD_POSITIONS.md](FIELD_POSITIONS.md)

For path-following and command-based code, use the `pedro-pathing` and `ftclib` skills; this skill only supplies game facts. Repo code for this season lives under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/season2026` and the shared `corelib` package.

## Anti-Patterns

### Don't: Hard-code field positions
Centralize poses in one constants class (red values plus a `toBlue()` that rotates 180 deg), so a position is fixed in one place.

### Don't: Mirror red to blue
```java
// BAD - DECODE-style mirror; wrong for BIOBUZZ
new Pose(144 - x, y, Math.PI - heading);
// GOOD - rotate 180 deg about the field center
new Pose(144 - x, 144 - y, heading + Math.PI);
```

### Don't: Route through the HIVE legs
Never generate a path segment that enters a keep-out box. Check waypoints and the straight line between them.

### Don't: Exceed the 4-element control limit
Cap intake logic at 4 held elements. Holding 5+ repeatedly is treated as STRATEGIC (G407).

### Don't: Put NECTAR in a FLOWER early
Gate FLOWER placement on match time (60 s left or less). Early NECTAR is a MAJOR FOUL (20 pts to the opponent) per piece.

### Don't: Move mechanisms in the AUTO-to-TELEOP transition
No powered movement for the 8 s gap (G403). Start TELEOP OpMode INIT after TELEOP begins if INIT twitches servos.

### Don't: Mix coordinate systems
Convert FTC (meters, center origin) to Pedro (inches, corner origin) once at the boundary.

## Open items (do not guess)
- Exact legal start poses (any spot touching your own-side wall, not in the LOADING ZONE, not touching a FLOWER; see G304) - measure on your field.
- AprilTag cluster x/y/heading on the CELLs - the manual gives only IDs and which CELL; use the Field CAD.
- Keep-out box placement - size is team-supplied, position estimated from the image.
- Regional/Championship RP thresholds - manual says TBA.

## Official Resources
- Competition Manual: https://ftc-resources.firstinspires.org/ftc/game/manual
- Team Q&A: https://ftc-qa.firstinspires.org/
