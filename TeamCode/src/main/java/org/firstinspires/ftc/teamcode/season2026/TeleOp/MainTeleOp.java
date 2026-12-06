package org.firstinspires.ftc.teamcode.season2026.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.corelib.control.DebouncedButton;
import org.firstinspires.ftc.teamcode.corelib.control.DisasterGamePad;
import org.firstinspires.ftc.teamcode.corelib.control.IOnOffButton;
import org.firstinspires.ftc.teamcode.corelib.hardware.ContinuousServoHelper;

@TeleOp(name="MainTeleOp", group="Linear OpMode")

public class MainTeleOp extends LinearOpMode
{

    private ElapsedTime runtime = new ElapsedTime();

    // Defining the main motors
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    private DcMotor intakeMotor = null;
    private DcMotorEx LaunchMotor = null;

    // Important Values
    private double intakePower = 0.0;
    private double currentRPM = 0.0;
    private double targetRPM = 0.0;
    private double ticksPerRevolution = 28.0;

    // Shooting setup
    private static final double DEFAULT_SHOOT_RPM = 2700.0;   // flywheel speed while A is held
    private static final double SHOOT_RPM_STEP = 25.0;        // D-pad micro adjustment per press
    private static final double SHOOT_RPM_TOLERANCE = 50.0;   // "at speed" window below the setpoint
    // Feature flag: set to true to use the xfer servo from the start. When false, press Y to enable it at runtime.
    // If the servo isn't in the robot configuration it is simply skipped (no crash).
    private static final boolean XFER_ENABLED_DEFAULT = true;
    private static final double TRANSFER_SERVO_POWER = -1.0;   // transfer servo power; flip the sign if it feeds the wrong way
    private static final double SHOOT_SERVO_POWER = -1.0;    // shooter servo power while firing
    private double shootRPM = DEFAULT_SHOOT_RPM;
    private boolean _aHeld = false;          // A state this loop
    private boolean _shooting = false;       // A state last loop
    private boolean _shooterAtSpeed = false; // latched once flywheel reaches speed, cleared on release
    private boolean _xferEnabled = false;    // xfer servo feature flag (runtime state)
    private String _xferStatus = "";         // extra xfer info for telemetry (e.g. not found)


    // Input System
    private DisasterGamePad _driverOneGamepad;
    private DebouncedButton _increaseLaunchPower;
    private DebouncedButton _decreaseLaunchPower;
    private DebouncedButton _stopLauncher;
    private IOnOffButton _shootButton;
    private DebouncedButton _toggleXfer;
    private DebouncedButton _toggleIntake;
    private boolean intakeEnabled = false;

    // Other Classes
    private ContinuousServoHelper _servoHelper;
    private ContinuousServoHelper _transferServo = null; // null until enabled; sits between the intake and the shooter servo

    @Override
    public void runOpMode() {

        // Initialize the hardware variables. Note that the strings used here must correspond
        // to the names assigned during the robot configuration step on the DS or RC devices.
        frontLeftDrive = hardwareMap.get(DcMotor.class, "fl");
        backLeftDrive = hardwareMap.get(DcMotor.class, "bl");
        frontRightDrive = hardwareMap.get(DcMotor.class, "fr");
        backRightDrive = hardwareMap.get(DcMotor.class, "br");

        intakeMotor = hardwareMap.get(DcMotor.class,"intakeMotor");

        LaunchMotor = hardwareMap.get(DcMotorEx.class, "launch_motor");
        LaunchMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        LaunchMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Setting the direction for the 4 main drive motors
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        // Setting the direction for the intake motor
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        // Initialize
        initialize();

        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive())
        {
            double max;

            double axial = -gamepad1.left_stick_y;
            double lateral = gamepad1.left_stick_x;
            double yaw = gamepad1.right_stick_x;

            double frontLeftPower = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower = axial - lateral + yaw;
            double backRightPower = axial + lateral - yaw;

            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower /= max;
                frontRightPower /= max;
                backLeftPower /= max;
                backRightPower /= max;
            }

            //update main components
            updateIntake();
            updateLauncher();
            updateShootingServo();
            updateTransferServo();

            // Send calculated power to wheels
            frontLeftDrive.setPower(frontLeftPower);
            frontRightDrive.setPower(frontRightPower);
            backLeftDrive.setPower(backLeftPower);
            backRightDrive.setPower(backRightPower);

            // Show the elapsed game time and wheel power.
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Front left/Right", "%4.2f, %4.2f", frontLeftPower, frontRightPower);
            telemetry.addData("Back  left/Right", "%4.2f, %4.2f", backLeftPower, backRightPower);

            // Display Intake Power
            telemetry.addData("Intake Power", intakePower);
            telemetry.addData("Xfer", _xferEnabled
                    ? String.format("ON power=%.1f", _transferServo.getPower())
                    : "OFF (press Y to enable)" + _xferStatus);

            // Display Launcher Info
            telemetry.addData("Shoot RPM setpoint", "%.0f", shootRPM);
            telemetry.addData("Shooter", !_aHeld ? "Idle" : (_shooterAtSpeed ? "Firing" : "Spinning up"));
            telemetry.addData("Target RPM", "%.0f", targetRPM);
            telemetry.addData("Current RPM", "%.0f", currentRPM);
            telemetry.addData("RPM Error", "%.0f", targetRPM - currentRPM);

            telemetry.update();
        }
    }

    public void initialize(){

        _servoHelper = new ContinuousServoHelper(hardwareMap,"servoShooter");
        _servoHelper.setDirection(ContinuousServoHelper.Direction.FORWARD);
        // Defining main gamepads
        _driverOneGamepad = new DisasterGamePad(gamepad1);

        // Gamepad One bindings
        _decreaseLaunchPower = new DebouncedButton(_driverOneGamepad.getDpadDown());
        _increaseLaunchPower = new DebouncedButton(_driverOneGamepad.getDpadUp());
        _stopLauncher = new DebouncedButton(_driverOneGamepad.getRightStickButton());
        // Right trigger = intake
        // Left trigger = reverse intake
        _toggleIntake = new DebouncedButton(_driverOneGamepad.getBButton());
        // A (hold) = spin flywheel to shoot RPM, then run shooter servo until released
        // D-pad up/down = micro adjust shoot RPM
        _shootButton = _driverOneGamepad.getAButton();
        // Y = toggle xfer servo on/off (feature flag)
        _toggleXfer = new DebouncedButton(_driverOneGamepad.getYButton());
        if (XFER_ENABLED_DEFAULT){
            enableXfer();
        }

        //Gamepad Two bindings

       // _decreaseIncrement = new DebouncedButton(_driverOneGamepad.getLeftBumper());
       // _increaseIncrement = new DebouncedButton(_driverOneGamepad.getRightBumper());
    }

    public void updateLauncher(){

        // Micro adjust the shoot RPM with the D-pad
        if (_increaseLaunchPower.getRise()){
            shootRPM += SHOOT_RPM_STEP;
        }
        if (_decreaseLaunchPower.getRise()){
            shootRPM -= SHOOT_RPM_STEP;
        }
        shootRPM = Math.max(0, shootRPM);

        // A held spins the flywheel to the shoot RPM; releasing A stops it
        _aHeld = _shootButton.isPressed();
        if (_aHeld){
            targetRPM = shootRPM;
        } else if (_shooting){
            targetRPM = 0; // A was just released
        }

        if (_stopLauncher.getRise()){
            targetRPM = 0;
        }

        // Convert target RPM into encoder ticks per second
        double targetTicksPerSecond = (targetRPM * ticksPerRevolution) / 60.0;

        // Set motor velocity using encoder feedback
        LaunchMotor.setVelocity(targetTicksPerSecond);

        // Read actual motor velocity
        double currentTicksPerSecond = LaunchMotor.getVelocity();

        // Convert encoder ticks per second into RPM
        currentRPM = (currentTicksPerSecond / ticksPerRevolution) * 60.0;
    }

    public void updateIntake(){
        // Detect Right Or Left Trigger and Manipulate Intake Accordingly
        // (single chain so only one value is written per loop)

        // B toggles the intake on/off. getRise() consumes the press, so call it once per loop.
        if (_toggleIntake.getRise()){
            intakeEnabled = !intakeEnabled;
        }
        intakePower = intakeEnabled ? 1 : 0;

/*
        if (gamepad1.right_trigger_pressed){
            //start intake
            intakePower = 1;
        }


        else if (gamepad1.left_trigger_pressed){
            //reverse intake
            intakePower = -1;
        }
        else {
            //stop intake
            intakePower = 0;
        }
        */


        // Send Power and Direction to Intake System
        intakeMotor.setPower(intakePower);
    }

    public void updateShootingServo(){
        if (_aHeld){
            // Latch once the flywheel reaches speed so RPM dips while feeding don't stutter the servo
            if (!_shooterAtSpeed && currentRPM >= shootRPM - SHOOT_RPM_TOLERANCE){
                _shooterAtSpeed = true;
            }

            if (_shooterAtSpeed){
                _servoHelper.setPower(SHOOT_SERVO_POWER);
            } else {
                _servoHelper.stopServo();
            }
        } else {
            _servoHelper.stopServo();
            _shooterAtSpeed = false;
        }

        _shooting = _aHeld;
    }

    /**
     * Transfer servo (between intake and shooter servo): on when the intake is running or the
     * shooter servo is firing, off otherwise. Intake runs it in the intake's direction (reverse
     * intake reverses it); firing the shooter always feeds forward and takes priority.
     */
    public void updateTransferServo(){
        // Y toggles the xfer feature on/off
        if (_toggleXfer.getRise()){
            if (_xferEnabled){
                disableXfer();
            } else {
                enableXfer();
            }
        }

        if (!_xferEnabled || _transferServo == null){
            return;
        }

        if (_aHeld){
            // shooter active (A held): feed forward for the whole shot
            _transferServo.setPower(TRANSFER_SERVO_POWER);
        } else if (intakePower != 0){
            _transferServo.setPower(Math.signum(intakePower) * TRANSFER_SERVO_POWER);
        } else {
            _transferServo.stopServo();
        }
    }

    /**
     * Looks up the xfer servo (hardware map name "xfer") and turns the feature on.
     * If it isn't in the robot configuration, the feature stays off and no error is thrown.
     */
    private void enableXfer(){
        try {
            if (_transferServo == null){
                _transferServo = new ContinuousServoHelper(hardwareMap, "xfer");
            }
            _xferEnabled = true;
            _xferStatus = "";
        } catch (Exception e){
            _transferServo = null;
            _xferEnabled = false;
            _xferStatus = " - 'xfer' NOT FOUND in config";
        }
    }

    /** Turns the xfer feature off and stops the servo. */
    private void disableXfer(){
        if (_transferServo != null){
            _transferServo.stopServo();
        }
        _xferEnabled = false;
        _xferStatus = "";
    }
}
