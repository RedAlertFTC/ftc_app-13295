package org.firstinspires.ftc.teamcode.season2026.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.corelib.control.DebouncedButton;
import org.firstinspires.ftc.teamcode.corelib.control.DisasterGamePad;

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
    private DcMotor LaunchMotor = null;

    // Important Values
    private double intakePower = 0.0;
    private double PowerIncrement = 0.05;
    private double CurrentPower = 0.0;

    // Input System
    private DisasterGamePad _driverOneGamepad;
    private DebouncedButton _increaseLaunchPower;
    private DebouncedButton _decreaseLaunchPower;
    private DebouncedButton _increaseIncrement;
    private DebouncedButton _decreaseIncrement;

    @Override
    public void runOpMode() {

        // Initialize the hardware variables. Note that the strings used here must correspond
        // to the names assigned during the robot configuration step on the DS or RC devices.
        frontLeftDrive = hardwareMap.get(DcMotor.class, "fl");
        backLeftDrive = hardwareMap.get(DcMotor.class, "bl");
        frontRightDrive = hardwareMap.get(DcMotor.class, "fr");
        backRightDrive = hardwareMap.get(DcMotor.class, "br");

        intakeMotor = hardwareMap.get(DcMotor.class,"intakeMotor");
        LaunchMotor = hardwareMap.get(DcMotor.class, "launch_motor");

        // Setting the direction for the 4 main drive motors
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        // Setting the direction for the intake motor
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);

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

            telemetry.update();
        }
    }

    public void initialize(){
        //Defining main gamepads
        _driverOneGamepad = new DisasterGamePad(gamepad1);

        //Gamepad One bindings
        _decreaseLaunchPower = new DebouncedButton(_driverOneGamepad.getDpadDown());
        _increaseLaunchPower = new DebouncedButton(_driverOneGamepad.getDpadUp());
        //Right trigger = intake
        //Left trigger = reverse intake

        //Gamepad Two bindings

       // _decreaseIncrement = new DebouncedButton(_driverOneGamepad.getLeftBumper());
       // _increaseIncrement = new DebouncedButton(_driverOneGamepad.getRightBumper());
    }

    public void updateLauncher(){
        if (_increaseLaunchPower.getRise()){
            CurrentPower += PowerIncrement;
        }

        if (_decreaseLaunchPower.getRise()){
            CurrentPower -= PowerIncrement;

        }
        LaunchMotor.setPower(CurrentPower);
    }

    public void updateIntake(){
        // Detect Right Or Left Trigger and Manipulate Intake Accordingly
        if (gamepad1.right_trigger_pressed){
            //start intake
            intakePower = 1;
        }
        else if(!gamepad1.right_trigger_pressed){
            //stop intake
            intakePower = 0;
        }

        if (gamepad1.left_trigger_pressed){
            //reverse intake
            intakePower = -1;
        }
        else if(!gamepad1.left_trigger_pressed){
            //stop intake
            intakePower = 0;
        }

        // Send Power and Direction to Intake System
        intakeMotor.setPower(intakePower);
    }
}
