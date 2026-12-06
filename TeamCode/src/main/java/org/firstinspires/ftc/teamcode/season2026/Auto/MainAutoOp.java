
package org.firstinspires.ftc.teamcode.season2026.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@Autonomous(name = "MainAutoOp", group = "Autonomous")

public class MainAutoOp extends LinearOpMode {

    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;

    @Override
    public void runOpMode() {

        // Initialize drive motors
        frontLeftDrive = hardwareMap.get(DcMotor.class, "fl");
        backLeftDrive = hardwareMap.get(DcMotor.class, "bl");
        frontRightDrive = hardwareMap.get(DcMotor.class, "fr");
        backRightDrive = hardwareMap.get(DcMotor.class, "br");

        // Set motor directions (matching TeleOp)
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        // Display initialization status
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        // Wait for start button
        waitForStart();

        if (opModeIsActive()) {

            // Move forward at 50% power
            frontLeftDrive.setPower(0.5);
            backLeftDrive.setPower(0.5);
            frontRightDrive.setPower(0.5);
            backRightDrive.setPower(0.5);

            // Drive for 0.25 seconds
            sleep(250);

            // Stop all motors
            frontLeftDrive.setPower(0);
            backLeftDrive.setPower(0);
            frontRightDrive.setPower(0);
            backRightDrive.setPower(0);
        }

    }
}
