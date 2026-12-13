# BIOBUZZ Scoring Reference

Source: Competition Manual TU13, Section 10.5 (Table 10-2, 10-3). Scoring is assessed by human volunteers, so make achievements obvious.

## Match point values

| Achievement | AUTO | TELEOP | Condition |
|---|---|---|---|
| LEAVE | 3 | - | Robot no longer contacting the perimeter wall at end of AUTO |
| PARK | 5 | 5 | Robot at least partially in its LOADING ZONE (AUTO: end of AUTO, TELEOP: end of match) |
| HIVE TIP | 20 | 20 | Per tip. HIVE moves to its other stable state, then the damper contacts the frame |
| POLLEN/NECTAR remaining in upward CELL | - | 2 | Each, counted after everything is at rest at match end |
| Bottom NECTAR bonus | - | 5 | Alliance with the bottom-most scoring NECTAR of its color in a FLOWER |
| POLLEN/NECTAR in an owned FLOWER | - | 2 | Each; owner = alliance with the top-most NECTAR of its color in that FLOWER, regardless of who placed the pieces |
| POLLEN/NECTAR in your GARDEN | - | 1 | Each, at least partially in the GARDEN; either alliance's NECTAR and any POLLEN counts for the GARDEN's color |

HIVE TIPS complete before TELEOP starts are scored as AUTO. FLOWER scoring (NECTAR) cannot begin until 60 s remain; achievements earlier are still scored but penalized (G410).

## Ranking points

| RP | Earned when | Threshold (most events / Regional Champs) | FIRST Championship |
|---|---|---|---|
| SWARM | Combined LEAVE + PARK points | 16 points | TBA |
| POLLINATOR 1 | Number of tips | 4 | TBA |
| POLLINATOR 2 | Number of tips | 7 | TBA |
| WIN | More match points than opponent | 3 RP | |
| TIE | Equal match points | 1 RP | |

Premier events set their own thresholds. LEAVE+PARK points per alliance: 2 robots x (3 + 5 + 5) = 26 max, so SWARM's 16 needs most of both robots' LEAVE and PARK.

## Penalties (credited to the opponent)

| Foul | Points |
|---|---|
| MINOR FOUL | 5 |
| MAJOR FOUL | 20 (equal to a HIVE tip) |

A MAJOR FOUL costs as much as a tip, so avoid risky rules edge cases (see [GAME_RULES.md](GAME_RULES.md)).

## Assessment timing

- HIVE tips: throughout, until everything is at rest after the match.
- CELL contents, GARDEN, FLOWER final: after all robots and elements come to rest.
- LEAVE, AUTO PARK: end of AUTO. TELEOP PARK: end of match.
- Launching at the downward CELL while a HIVE is tipping can disrupt the tip; pause launching so the tip is unambiguous.

## HIVE tip threshold (team-measured)
The manual does not say how many elements tip a HIVE ("enough"). The team measured it: **8 POLLEN (25.4 g each) or 5 NECTAR (41.3 g each)** in the CELL, about 178-203 g total. The 3 NECTAR already staged in the upward CELL count toward that total, so the 4 preloaded POLLEN launched at match start tip it (verified). Other mixes are unverified. Details in [MEASUREMENTS.md](MEASUREMENTS.md).
