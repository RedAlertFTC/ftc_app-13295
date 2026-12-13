# BIOBUZZ Strategy Notes

Derived from the scoring table and rules in the manual, not from competition data. Adjust after real matches.

## What the scoring says
- A HIVE tip (20) is worth as much as one MAJOR FOUL and ~10x a FLOWER/CELL item. Tips also unlock NECTAR and reach RP thresholds (4 and 7 tips).
- Every tip unlocks one more of your NECTAR (5 start in your ALLIANCE AREA; all remaining unlock at 60 s). Late-match FLOWER ownership needs NECTAR, so early tips feed the endgame.
- LEAVE (3) and PARK (5) are cheap and make up SWARM RP (16 combined points).

## Autonomous (30 s)
Priority order:
1. **LEAVE** (3): move off the wall. Trivial, never skip.
2. **Tip your HIVE** (20): LAUNCH the 4 preloaded POLLEN into the upward CELL. With the 3 staged NECTAR already in the CELL this tips the HIVE (team-verified: 225.5 g total), so **one robot's preload alone is worth 20 points in AUTO**. Tips completed before TELEOP count as AUTO.
   - Hit all 4: a miss leaves the CELL near the threshold (3 POLLEN = 200.1 g is uncertain, 2 POLLEN = 174.7 g will not tip). Do not catch spill from the tip (G409).
   - A tip flips the HIVE, so the newly upward CELL is empty (no staged NECTAR). Inferred from the measurements, not tested: a second tip then needs the empty-CELL load of ~8 POLLEN or 5 NECTAR, so the partner robot's 4 preloaded POLLEN will not tip it alone.
3. **Pick up nearby POLLEN** on your own side only (G402) and launch it.
4. **PARK** (5) in your LOADING ZONE at the end if time allows (the red zone is far-left, the blue zone audience-right).

Constraints: stay on your side, avoid the HIVE-leg keep-out zones, keep mechanisms still for the 8 s transition (G403).

## Teleop (2:00)
1. Cycle: collect POLLEN (FLOWER bottoms, GARDENs, floor) -> drive to a launch spot -> LAUNCH into the upward CELL -> repeat. Never hold more than 4.
2. Each tip: your human player may enter one NECTAR via the LOADING ZONE (G426/G427). Do not stand idle waiting for it.
3. Leave pieces in the upward CELL at the end for 2 pts each, but do not interrupt a tip with more launches.

## Endgame (last 60 s)
- All remaining NECTAR unlocks. NECTAR may now go into FLOWERS (G410).
- FLOWER points: the top-most NECTAR owner gets 2 per item in that FLOWER (any alliance's items). The bottom-most NECTAR of a color gets 5. So order matters: get your NECTAR in first so it is bottom-most, finish with the top-most NECTAR, and watch for the opponent stacking over you.
- Return and PARK in your LOADING ZONE (5) before the buzzer and stop moving (G404).

## Design implications
- **4-piece cap** in intake/indexer code matches G407 and the 4-POLLEN preload, which is exactly one tip from a staged CELL.
- The launcher needs a repeatable aim at the upward CELL (opening ~20 x 14 in, 12 in deep). AprilTags are on the CELL underside, so vision aimed at the HIVE must look up at it.
- The field is 180-degree symmetric; red and blue routines are rotations of each other, so write red once and rotate (`convert.py rotate-blue`).
- A robot must not catch tipped-HIVE spill (G409), so don't wait under the HIVE.
