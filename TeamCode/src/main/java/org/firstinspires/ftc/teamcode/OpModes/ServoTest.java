package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "ServoTest")
public class ServoTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Servo servo = hardwareMap.get(Servo.class, "flowerSweeper");
        double position = 0.50;
        boolean leftWasDown = false;
        boolean rightWasDown = false;

        waitForStart();
        if (isStopRequested()) return;

        servo.setPosition(position);

        while (opModeIsActive()) {
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;

            if (left && !leftWasDown) {
                position = Range.clip(position - 0.01, 0.0, 1.0);
                servo.setPosition(position);
            } else if (right && !rightWasDown) {
                position = Range.clip(position + 0.01, 0.0, 1.0);
                servo.setPosition(position);
            }

            leftWasDown = left;
            rightWasDown = right;

            telemetry.addData("Servo target", "%.2f", position);
            telemetry.update();
            idle();
        }
    }
}