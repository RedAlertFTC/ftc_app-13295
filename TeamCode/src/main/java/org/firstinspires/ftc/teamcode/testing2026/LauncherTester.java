package org.firstinspires.ftc.teamcode.testing2026;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.corelib.control.DebouncedButton;
import org.firstinspires.ftc.teamcode.corelib.control.DisasterGamePad;

@TeleOp(name="LauncherTesting", group="TeleOp")
public class LauncherTester extends LinearOpMode {

    private DcMotor LaunchMotor = null;
    private double PowerIncrement = 0.05;
    private double CurrentPower = 0.0;
    private DisasterGamePad _driverOneGamepad;
    private DebouncedButton _increaseLaunchPower;
    private DebouncedButton _decreaseLaunchPower;
    private DebouncedButton _increaseIncrement;
    private DebouncedButton _decreaseIncrement;


    @Override
    public void runOpMode() {

        LaunchMotor = hardwareMap.get(DcMotor.class, "launch_motor");
        LaunchMotor.setDirection(DcMotor.Direction.REVERSE);

        _driverOneGamepad = new DisasterGamePad(gamepad1);

        _decreaseLaunchPower = new DebouncedButton(_driverOneGamepad.getBButton());
        _increaseLaunchPower = new DebouncedButton(_driverOneGamepad.getAButton());

        _decreaseIncrement = new DebouncedButton(_driverOneGamepad.getLeftBumper());
        _increaseIncrement = new DebouncedButton(_driverOneGamepad.getRightBumper());

        waitForStart();

        while (opModeIsActive()) {

            LaunchMotor.setPower(CurrentPower);

            if (_increaseLaunchPower.getRise()){
                CurrentPower += PowerIncrement;
            }

            if (_decreaseLaunchPower.getRise()){
                CurrentPower -= PowerIncrement;

            }

            if(_increaseIncrement.getRise()){
                PowerIncrement += 0.01;
            }

            if(_decreaseIncrement.getRise()){
                PowerIncrement -= 0.01;
            }



            telemetry.addData("Current Power: ", CurrentPower);
            telemetry.addData("Power Increment: ", PowerIncrement);
            telemetry.update();
        }
    }

}
