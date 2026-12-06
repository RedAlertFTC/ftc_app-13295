package org.firstinspires.ftc.teamcode.season2026.Auto;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Every tunable value for the BIOBUZZ autonomous programs, in one place.
 * <p>
 * The fields are public static (not final) and the class is {@code @Configurable}, so they can be
 * edited live from the Panels dashboard without redeploying, or changed here in code. The programs
 * read them at the moment each segment runs, so a change takes effect on the next run.
 * <p>
 * All values are placeholders: TUNE ON FIELD. Times are in milliseconds, powers are 0..1.
 * Goal at the end of AUTO: robot partly inside its LOADING ZONE (PARK 5) and NOT touching the wall (LEAVE 3).
 */
@Configurable
public class BioBuzzAutoConfig {

    // ---- Shared final approach (both programs) ----
    /** Power for the slow creep into the LOADING ZONE. */
    public static double SETTLE_POWER = 0.2;
    /** How long to creep into the LOADING ZONE. */
    public static int SETTLE_MS = 250;

    // ---- Near start ----
    public static double NEAR_DRIVE_POWER = 0.4;
    /** Drive straight off the wall just far enough to stop touching it. */
    public static int NEAR_CLEAR_WALL_MS = 400;
    /** Slide sideways toward the LOADING ZONE. */
    public static int NEAR_TO_BOX_MS = 700;

    // ---- Far start ----
    public static double FAR_DRIVE_POWER = 0.4;
    public static double FAR_CROSS_POWER = 0.5;
    public static double FAR_TURN_POWER = 0.4;
    /** Drive straight off the wall just far enough to stop touching it. */
    public static int FAR_CLEAR_WALL_MS = 400;
    /** Turn away from the hive's line of sight (about 90 degrees). */
    public static int FAR_TURN_AWAY_MS = 600;
    /** Long drive across the field toward the box side. */
    public static int FAR_CROSS_FIELD_MS = 2500;
    /** Slide sideways into line with the LOADING ZONE. */
    public static int FAR_TO_BOX_MS = 700;
}
