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

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotor[] motors = {frontLeft, backLeft, frontRight, backRight};
        for (DcMotor motor : motors) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        waitForStart();

        try {
            while (opModeIsActive()) {
                double drive = -gamepad1.left_stick_y;
                double turn = gamepad1.right_stick_x;

                double leftPower = drive + turn;
                double rightPower = drive - turn;
                double scale = Math.max(1.0,
                        Math.max(Math.abs(leftPower), Math.abs(rightPower)));

                frontLeft.setPower(leftPower / scale);
                backLeft.setPower(leftPower / scale);
                frontRight.setPower(rightPower / scale);
                backRight.setPower(rightPower / scale);
            }
        } finally {
            for (DcMotor motor : motors) {
                motor.setPower(0);
            }
        }
    }
}