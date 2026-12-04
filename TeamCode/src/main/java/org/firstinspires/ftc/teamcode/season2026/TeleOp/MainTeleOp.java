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
    private static final double TRANSFER_SERVO_POWER = -1.0;   // transfer servo power; flip the sign if it feeds the wrong way
    private static final double SHOOT_SERVO_POWER = -1.0;    // shooter servo power while firing
    private double shootRPM = DEFAULT_SHOOT_RPM;
    private boolean _aHeld = false;          // A state this loop
    private boolean _shooting = false;       // A state last loop
    private boolean _shooterAtSpeed = false; // latched once flywheel reaches speed, cleared on release


    // Input System
    private DisasterGamePad _driverOneGamepad;
    private DebouncedButton _increaseLaunchPower;
    private DebouncedButton _decreaseLaunchPower;
    private DebouncedButton _stopLauncher;
    private IOnOffButton _shootButton;

    // Other Classes
    private ContinuousServoHelper _servoHelper;
    private ContinuousServoHelper _transferServo; // sits between the intake and the shooter servo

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
            double lateral = -gamepad1.left_stick_x;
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
            telemetry.addData("Transfer Servo", "%.1f", _transferServo.getPower());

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

        // Transfer servo between the intake and the shooter servo (hardware map name: "xfer")
        _transferServo = new ContinuousServoHelper(hardwareMap, "xfer");
        // Defining main gamepads
        _driverOneGamepad = new DisasterGamePad(gamepad1);

        // Gamepad One bindings
        _decreaseLaunchPower = new DebouncedButton(_driverOneGamepad.getDpadDown());
        _increaseLaunchPower = new DebouncedButton(_driverOneGamepad.getDpadUp());
        _stopLauncher = new DebouncedButton(_driverOneGamepad.getRightStickButton());
        // Right trigger = intake
        // Left trigger = reverse intake
        // A (hold) = spin flywheel to shoot RPM, then run shooter servo until released
        // D-pad up/down = micro adjust shoot RPM
        _shootButton = _driverOneGamepad.getAButton();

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
        if (_aHeld && _shooterAtSpeed){
            _transferServo.setPower(TRANSFER_SERVO_POWER);
        } else if (intakePower != 0){
            _transferServo.setPower(Math.signum(intakePower) * TRANSFER_SERVO_POWER);
        } else {
            _transferServo.stopServo();
        }
    }
}
