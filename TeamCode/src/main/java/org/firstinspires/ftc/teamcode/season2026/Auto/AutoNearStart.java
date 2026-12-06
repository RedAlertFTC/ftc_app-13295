package org.firstinspires.ftc.teamcode.season2026.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * BIOBUZZ AUTO, NEAR start: the robot starts touching its wall close to its LOADING ZONE ("the box").
 * It moves briefly off the wall, then slides over and ends partly inside the LOADING ZONE
 * without touching the wall (LEAVE 3 + PARK 5).
 * <p>
 * Assumes the robot starts with its back against the wall, front facing the field. All values are
 * placeholders: see BioBuzzAutoConfig.
 */
@Autonomous(name = "Auto Near Start", group = "BioBuzz")
public class AutoNearStart extends BioBuzzAutoBase {

    // All timings/powers live in BioBuzzAutoConfig (editable live from Panels, or in code).

    @Override
    protected String startName() {
        return "Near Start";
    }

    @Override
    protected String[] segmentNames() {
        return new String[]{"Clear wall", "Move to box", "Settle in box"};
    }

    @Override
    protected void runSegments() {
        segmentClearWall();
        segmentMoveToBox();
        segmentSettleInBox();
    }

    private void segmentClearWall() {
        announce("Clear wall");
        driveFor(BioBuzzAutoConfig.NEAR_DRIVE_POWER, 0, 0, BioBuzzAutoConfig.NEAR_CLEAR_WALL_MS);
    }

    private void segmentMoveToBox() {
        announce("Move to box");
        driveFor(0, alliance.sign * BioBuzzAutoConfig.NEAR_DRIVE_POWER, 0, BioBuzzAutoConfig.NEAR_TO_BOX_MS);
    }
}
