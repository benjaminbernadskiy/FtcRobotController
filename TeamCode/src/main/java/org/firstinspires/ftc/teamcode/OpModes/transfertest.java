package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "tranfer shooter test")
public class transfertest extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotor left = hardwareMap.dcMotor.get("sl");
        DcMotor right = hardwareMap.dcMotor.get("sr");
        DcMotor intakeLeft = hardwareMap.dcMotor.get("il");
        DcMotor intakeRight = hardwareMap.dcMotor.get("ir");

        DcMotor[] motors = {left, right, intakeLeft, intakeRight};
        for (DcMotor motor : motors) {
            motor.setPower(0);
            motor.setDirection(DcMotorSimple.Direction.FORWARD);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        telemetry.addLine("Gamepad 1: hold right trigger to run the shooter and intake");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                double power = gamepad1.right_trigger;

                left.setPower(-power);
                right.setPower(power);
                intakeLeft.setPower(-power);
                intakeRight.setPower(power);

                telemetry.addData("Shooter power (left / right)", "%.2f / %.2f", -power, power);
                telemetry.addData("Intake power (left / right)", "%.2f / %.2f", -power, power);
                telemetry.update();
            }
        } finally {
            for (DcMotor motor : motors) {
                motor.setPower(0);
            }
        }
    }
}