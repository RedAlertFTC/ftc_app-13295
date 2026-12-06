package org.firstinspires.ftc.teamcode.season2026.Auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Shared code for the 2026-27 BIOBUZZ autonomous programs.
 * <p>
 * Scoring in AUTO (manual 10.5): LEAVE = 3 (robot must NOT be touching the perimeter wall at the end of
 * AUTO) and PARK = 5 (robot must be at least partially in its LOADING ZONE at the end of AUTO).
 * So every program here ends partly inside the LOADING ZONE tape but off the wall.
 * <p>
 * No localization is available yet, so all moves are time based. Every duration/power constant is a
 * placeholder to be tuned on the real field; they all live in {@link BioBuzzAutoConfig}.
 * <p>
 * On init, gamepad1 selects the alliance: B = RED, X = BLUE. Alliance mirrors strafe/turn directions.
 */
public abstract class BioBuzzAutoBase extends LinearOpMode {

    /** Alliance; {@code sign} mirrors strafe/turn so one routine serves both sides. */
    public enum Alliance {
        RED(1),
        BLUE(-1);

        public final int sign;

        Alliance(int sign) {
            this.sign = sign;
        }
    }

    /** AUTO is 30 s; stop a little early so we never run past it. */
    protected static final double AUTO_LIMIT_MS = 29500;

    protected Alliance alliance = Alliance.RED;
    protected final ElapsedTime autoTimer = new ElapsedTime();

    private DcMotor frontLeftDrive;
    private DcMotor backLeftDrive;
    private DcMotor frontRightDrive;
    private DcMotor backRightDrive;

    /** Name shown on the driver station during init (e.g. "Near Start"). */
    protected abstract String startName();

    /** Ordered segment names, shown during init. */
    protected abstract String[] segmentNames();

    /** Runs this program's segments in order. */
    protected abstract void runSegments();

    @Override
    public void runOpMode() {
        initDrive();

        // Init-time selection: B = RED, X = BLUE
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.b) {
                alliance = Alliance.RED;
            } else if (gamepad1.x) {
                alliance = Alliance.BLUE;
            }

            telemetry.addData("Program", startName());
            telemetry.addData("Alliance", alliance + "   (B = RED, X = BLUE)");
            telemetry.addData("Segments", String.join(" > ", segmentNames()));
            telemetry.addLine("Robot must start touching its own wall. Press START when ready.");
            telemetry.update();
            sleep(20);
        }

        if (isStopRequested()) {
            return;
        }

        autoTimer.reset();
        runSegments();
        stopDrive();
    }

    // ---- Shared segments -------------------------------------------------------------------------

    /**
     * Final approach: slow creep toward the LOADING ZONE so the robot ends partly inside the taped
     * zone (PARK) without touching the wall (LEAVE). TUNE ON FIELD.
     */
    protected void segmentSettleInBox() {
        announce("Settle in box");
        driveFor(0, alliance.sign * BioBuzzAutoConfig.SETTLE_POWER, 0, BioBuzzAutoConfig.SETTLE_MS);
    }

    // ---- Helpers -----------------------------------------------------------------------------------

    protected void announce(String segment) {
        telemetry.addData("Segment", segment);
        telemetry.addData("Time (s)", "%.1f", autoTimer.seconds());
        telemetry.update();
    }

    /**
     * Drives the mecanum base for a fixed time, then stops. Uses the same wheel formulas and the same
     * stick convention as MainTeleOp (strafeRight > 0 behaves like pushing the left stick right).
     *
     * @param axial       forward (+) / backward (-), -1..1
     * @param strafeRight right (+) / left (-), -1..1
     * @param yaw         turn right (+) / left (-), -1..1
     * @param ms          how long to drive; trimmed so the 30 s AUTO limit is never exceeded
     */
    protected void driveFor(double axial, double strafeRight, double yaw, long ms) {
        long duration = (long) Math.min(ms, AUTO_LIMIT_MS - autoTimer.milliseconds());
        if (duration <= 0 || !opModeIsActive()) {
            return;
        }

        double lateral = -strafeRight; // same sign convention as MainTeleOp

        double frontLeftPower = axial + lateral + yaw;
        double frontRightPower = axial - lateral - yaw;
        double backLeftPower = axial - lateral + yaw;
        double backRightPower = axial + lateral - yaw;

        double max = Math.max(Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower)));
        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        frontLeftDrive.setPower(frontLeftPower);
        frontRightDrive.setPower(frontRightPower);
        backLeftDrive.setPower(backLeftPower);
        backRightDrive.setPower(backRightPower);

        ElapsedTime moveTimer = new ElapsedTime();
        while (opModeIsActive() && moveTimer.milliseconds() < duration) {
            idle();
        }

        stopDrive();
    }

    protected void stopDrive() {
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
    }

    private void initDrive() {
        frontLeftDrive = hardwareMap.get(DcMotor.class, "fl");
        backLeftDrive = hardwareMap.get(DcMotor.class, "bl");
        frontRightDrive = hardwareMap.get(DcMotor.class, "fr");
        backRightDrive = hardwareMap.get(DcMotor.class, "br");

        // Same directions as MainTeleOp
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        // Brake so the robot stops where we expect (it must not drift into the wall)
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }
}
