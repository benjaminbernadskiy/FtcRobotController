package org.firstinspires.ftc.teamcode.OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.OpModes.mechanisms.Flywheel;

@Config
@TeleOp(name = "Shooter PID Test", group = "Tuning")
public class ShooterPidTest extends LinearOpMode {
    public static volatile double TARGET_RPM = 2000;

    private static final double RPM_STEP = 100;
    private static final double MAX_RPM = 6000;

    @Override
    public void runOpMode() {
        DcMotor left = hardwareMap.dcMotor.get("sl");
        DcMotor right = hardwareMap.dcMotor.get("sr");
        Flywheel flywheel = new Flywheel(left, right, 28.0);
        flywheel.stop();

        telemetry = new MultipleTelemetry(
                telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addLine("Gamepad 1: D-pad up/down adjusts RPM. B stops.");
        telemetry.update();

        waitForStart();

        boolean previousUp = gamepad1.dpad_up;
        boolean previousDown = gamepad1.dpad_down;

        try {
            while (opModeIsActive()) {
                boolean up = gamepad1.dpad_up;
                boolean down = gamepad1.dpad_down;
                boolean upPressed = up && !previousUp;
                boolean downPressed = down && !previousDown;
                previousUp = up;
                previousDown = down;

                double rpm = clampRpm(TARGET_RPM);

                if (gamepad1.b) {
                    rpm = 0;
                    TARGET_RPM = 0;
                } else if (upPressed != downPressed) {
                    rpm = clampRpm(rpm + (upPressed ? RPM_STEP : -RPM_STEP));
                    TARGET_RPM = rpm;
                }

                flywheel.setTargetRPM(rpm);
                flywheel.update();

                double measuredRpm = flywheel.getRPM();
                telemetry.addLine("D-pad Up/Down: +/-100 RPM | B: stop");
                telemetry.addData("Requested RPM", rpm);
                telemetry.addData("Measured RPM", measuredRpm);
                telemetry.addData("RPM Error", rpm - measuredRpm);
                telemetry.addData("sl Encoder Ticks", left.getCurrentPosition());
                telemetry.addData("sl Power", left.getPower());
                telemetry.addData("sr Power", right.getPower());
                telemetry.update();
            }
        } finally {
            flywheel.stop();
            TARGET_RPM = 0;
        }
    }

    private static double clampRpm(double rpm) {
        return Double.isFinite(rpm) ? Math.max(0, Math.min(MAX_RPM, rpm)) : 0;
    }
}