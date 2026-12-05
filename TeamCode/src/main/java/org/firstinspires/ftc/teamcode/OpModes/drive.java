package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Simple Drive")
public class drive extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.dcMotor.get("fl");
        DcMotor backLeft = hardwareMap.dcMotor.get("bl");
        DcMotor frontRight = hardwareMap.dcMotor.get("fr");
        DcMotor backRight = hardwareMap.dcMotor.get("br");

        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotor[] motors = {frontLeft, backLeft, frontRight, backRight};
        for (DcMotor motor : motors) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        waitForStart();

        while (opModeIsActive()) {
            double forward = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;
            if (Math.abs(turn) < 0.05) {
                turn = 0;
            }

            double scale = Math.max(1.0, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
            double fl = (forward + strafe + turn) / scale;
            double bl = (forward - strafe + turn) / scale;
            double fr = (forward - strafe - turn) / scale;
            double br = (forward + strafe - turn) / scale;
            frontLeft.setPower(fl);
            backLeft.setPower(bl);
            frontRight.setPower(fr);
            backRight.setPower(br);

            telemetry.addData("Left stick X / Y", "%.2f / %.2f",
                    gamepad1.left_stick_x, gamepad1.left_stick_y);
            telemetry.addData("Right stick X / Y", "%.2f / %.2f",
                    gamepad1.right_stick_x, gamepad1.right_stick_y);
            telemetry.addData("Turn command", "%.2f", turn);
            telemetry.addData("FL / BL / FR / BR", "%.2f / %.2f / %.2f / %.2f", fl, bl, fr, br);
            telemetry.update();
        }

        for (DcMotor motor : motors) {
            motor.setPower(0);
        }
    }
}
