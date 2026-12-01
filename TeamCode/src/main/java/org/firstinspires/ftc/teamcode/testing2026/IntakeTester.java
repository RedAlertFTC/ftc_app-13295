package org.firstinspires.ftc.teamcode.testing2026;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name="IntakeTester", group="TeleOp")
public class IntakeTester extends LinearOpMode {

    private DcMotor IntakeMotor = null;
    private boolean IntakeIsOn = false;


    @Override
    public void runOpMode() {

        IntakeMotor = hardwareMap.get(DcMotor.class, "intake_motor");
        IntakeMotor.setDirection(DcMotor.Direction.FORWARD);

        waitForStart();

        while (opModeIsActive()) {

            if(gamepad1.right_trigger_pressed && !IntakeIsOn){
                IntakeMotor.setPower(.5);
                IntakeIsOn = true;
            }

            if(gamepad1.right_bumper && IntakeIsOn){
                IntakeMotor.setPower(0);
                IntakeIsOn = false;
            }
        }
    }

}
