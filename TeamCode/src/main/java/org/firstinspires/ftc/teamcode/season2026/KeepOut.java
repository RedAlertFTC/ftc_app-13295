package org.firstinspires.ftc.teamcode.season2026;

/**
 * BIOBUZZ HIVE-leg keep-out zones in Pedro coordinates (inches, origin at the
 * audience-left corner, +X right, +Y toward the far wall).
 *
 * Each of the two HIVE legs has a 42 x 8 in no-entry box with its long axis along Y.
 * The size is team-supplied (not in the TU13 manual text); the position is estimated
 * from the field layout image. Verify against the official Field Setup Guide.
 *
 * Pass a padding of at least the robot's half-width when checking a robot center,
 * otherwise the robot body can be inside a zone while its center is not.
 */
public final class KeepOut {

    private KeepOut() {}

    /** {xMin, yMin, xMax, yMax} in inches. */
    public static final double[][] ZONES = {
            {44, 51, 52, 93},   // left HIVE leg
            {92, 51, 100, 93}   // right HIVE leg
    };

    /** True if the point is inside (or within padding of) any keep-out zone. */
    public static boolean contains(double x, double y, double padding) {
        for (double[] z : ZONES) {
            if (x >= z[0] - padding && x <= z[2] + padding
                    && y >= z[1] - padding && y <= z[3] + padding) {
                return true;
            }
        }
        return false;
    }

    public static boolean contains(double x, double y) {
        return contains(x, y, 0);
    }

    /**
     * True if the straight segment from (x0, y0) to (x1, y1) enters any zone.
     * Uses the slab method against each box expanded by padding, so a path that
     * clips a corner is caught even if both endpoints are clear.
     */
    public static boolean segmentCrosses(double x0, double y0, double x1, double y1, double padding) {
        for (double[] z : ZONES) {
            if (segmentHitsBox(x0, y0, x1, y1,
                    z[0] - padding, z[1] - padding, z[2] + padding, z[3] + padding)) {
                return true;
            }
        }
        return false;
    }

    private static boolean segmentHitsBox(double x0, double y0, double x1, double y1,
                                          double minX, double minY, double maxX, double maxY) {
        double dx = x1 - x0;
        double dy = y1 - y0;
        double tMin = 0;
        double tMax = 1;

        double[] p = {-dx, dx, -dy, dy};
        double[] q = {x0 - minX, maxX - x0, y0 - minY, maxY - y0};
        for (int i = 0; i < 4; i++) {
            if (p[i] == 0) {
                if (q[i] < 0) return false; // parallel to this slab and outside it
            } else {
                double t = q[i] / p[i];
                if (p[i] < 0) {
                    if (t > tMax) return false;
                    if (t > tMin) tMin = t;
                } else {
                    if (t < tMin) return false;
                    if (t < tMax) tMax = t;
                }
            }
        }
        return true;
    }
}
