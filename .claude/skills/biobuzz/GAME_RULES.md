# BIOBUZZ Rules That Affect Robot Code and Design

Source: Competition Manual TU13. Rule numbers in parentheses. The Head REFEREE has final say. Penalties: MINOR FOUL = 5 pts, MAJOR FOUL = 20 pts to the opponent. "STRATEGIC" means done to gain advantage (deliberate or reckless).

## Size
- **R102**: starting configuration fits an 18 x 18 x 18 in cube, fully stationary and self-supported. An OpMode may hold servos/motors in position (R103) - beware stalling motors against hard stops while waiting.
- **R105 / G416**: after the match starts, the robot must stay within 18 x 24 x 29 in tall at all times, and must be mechanically constrained to that (software limits do not count). No deliberately detached parts.
- No weight limit (R104).

## Pre-match
- **G304**: robot fully on its own alliance side (columns A-C red, D-F blue), touching the perimeter wall, not touching or in a FLOWER's scoring volume, not in the LOADING ZONE, in starting configuration, touching **exactly 4 preloaded POLLEN**, and fully motionless after INIT.
- **G305**: an OpMode must be selected and INIT-ed. An AUTO OpMode needs the 30 s timer enabled.

## AUTO
- **G401**: no driver interaction except pressing start/stop.
- **G402**: stay on your own side of the field during AUTO. Contacting an opposing robot or CONTROLLING elements on the opponent's side is an interference MAJOR FOUL (YELLOW CARD if STRATEGIC). Plan autonomous routes inside your side (red x < 72, blue x > 72).

## Transition and end
- **G403**: no powered movement of the robot or any mechanism during the 8 s AUTO to TELEOP transition. Gravity/inertia are fine.
- **G404**: no powered movement after TELEOP ends.

## Game pieces
- **G405**: don't deliberately eject elements from the field (MAJOR FOUL each).
- **G407**: max **4** CONTROLLED at once. CONTROL = fully supported by the robot, or pushed in a preferred direction with a flat/concave face. Repeated CONTROL of 5+ is likely STRATEGIC even with a "keep 4, discard the rest" mechanism. Add a count limit in intake code.
- **G408**: don't CONTROL opponent NECTAR (repeated is likely STRATEGIC).
- **G409**: don't catch or deflect elements released by a tipped HIVE until they hit something else. Don't park under the HIVE waiting for spill.
- **G410**: NECTAR may enter FLOWER scoring volume only in the last 60 s (MAJOR FOUL per NECTAR).
- **G411**: don't hoard (keep opponents from reaching more than 8 elements).

## HIVE and FLOWER
- **G417**: only LAUNCHING into the upward-facing CELL may move the HIVE. No ramming the frame, no launching at the exterior of a CELL, no contacting the HIVE (including through a CONTROLLED element). Missing and hitting the CELL's outside accidentally is not STRATEGIC.
- **G418**: enter POLLEN/NECTAR only through the top of a FLOWER; remove only POLLEN, only from the bottom.
- **G415**: no grabbing, attaching to, or hanging from field elements (except scoring elements).

## Robot interaction
- **G419/G420/G421**: no damaging, tipping or entangling opponents. PIN count: 3 s, then a MAJOR FOUL per additional 3 s.

## Human players / drive team
- **G426**: NECTAR enters the field only: one per tip of your HIVE, or all remaining when 60 s or less remain (MINOR FOUL per NECTAR if early).
- **G427**: NECTAR enters by hand, no tools, landing on the tile inside your LOADING ZONE before touching a robot or field element.
- **G428**: humans don't remove elements from the field.
- **G422/G425**: drive team stays in its ALLIANCE AREA and doesn't contact robots, field elements, or elements on the field.

## Not in the manual text
The 42 x 8 in keep-out boxes around the two HIVE legs come from the team, not from TU13's text. See [FIELD_POSITIONS.md](FIELD_POSITIONS.md).
