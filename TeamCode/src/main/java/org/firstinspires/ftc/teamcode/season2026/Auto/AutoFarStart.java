package org.firstinspires.ftc.teamcode.season2026.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * BIOBUZZ AUTO, FAR start: the robot starts touching its wall far from its LOADING ZONE ("the box").
 * It moves off the wall and out of the hive's view, crosses the field on its own alliance side, then
 * ends partly inside the LOADING ZONE without touching the wall (LEAVE 3 + PARK 5).
 * <p>
 * Keep the path on our own side of the field (manual G402: don't disrupt the opponent's AUTO).
 * Assumes the robot starts with its back against the wall, front facing the field. All values are
 * placeholders: see BioBuzzAutoConfig.
 */
@Autonomous(name = "Auto Far Start", group = "BioBuzz")
public class AutoFarStart extends BioBuzzAutoBase {

    // All timings/powers live in BioBuzzAutoConfig (editable live from Panels, or in code).

    @Override
    protected String startName() {
        return "Far Start";
    }

    @Override
    protected String[] segmentNames() {
        return new String[]{"Clear wall", "Turn away from hive", "Cross field", "Move to box", "Settle in box"};
    }

    @Override
    protected void runSegments() {
        segmentClearWall();
        segmentTurnAwayFromHive();
        segmentCrossField();
        segmentMoveToBox();
        segmentSettleInBox();
    }

    private void segmentClearWall() {
        announce("Clear wall");
        driveFor(BioBuzzAutoConfig.FAR_DRIVE_POWER, 0, 0, BioBuzzAutoConfig.FAR_CLEAR_WALL_MS);
    }

    private void segmentTurnAwayFromHive() {
        announce("Turn away from hive");
        driveFor(0, 0, alliance.sign * BioBuzzAutoConfig.FAR_TURN_POWER, BioBuzzAutoConfig.FAR_TURN_AWAY_MS);
    }

    private void segmentCrossField() {
        announce("Cross field");
        driveFor(BioBuzzAutoConfig.FAR_CROSS_POWER, 0, 0, BioBuzzAutoConfig.FAR_CROSS_FIELD_MS);
    }

    private void segmentMoveToBox() {
        announce("Move to box");
        driveFor(0, alliance.sign * BioBuzzAutoConfig.FAR_DRIVE_POWER, 0, BioBuzzAutoConfig.FAR_TO_BOX_MS);
    }
}
