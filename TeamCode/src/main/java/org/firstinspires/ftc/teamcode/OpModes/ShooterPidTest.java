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

    @Override
    public void runOpMode() {
        DcMotor left = hardwareMap.dcMotor.get("sl");
        DcMotor right = hardwareMap.dcMotor.get("sr");
        Flywheel flywheel = new Flywheel(left, right, 28.0);
        flywheel.stop();

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addLine("Set ShooterPidTest.TARGET_RPM in Dashboard Config. Use 0 to stop.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double configuredRpm = TARGET_RPM;
            double rpm = Double.isFinite(configuredRpm) ? Math.max(0, Math.min(6000, configuredRpm)) : 0;

            flywheel.setTargetRPM(rpm);
            flywheel.update();

            double measuredRpm = flywheel.getRPM();
            telemetry.addData("Dashboard TARGET_RPM", configuredRpm);
            telemetry.addData("Requested RPM", rpm);
            telemetry.addData("Measured RPM", measuredRpm);
            telemetry.addData("RPM Error", rpm - measuredRpm);
            telemetry.addData("sl Encoder Ticks", left.getCurrentPosition());
            telemetry.addData("sl Power", left.getPower());
            telemetry.addData("sr Power", right.getPower());
            telemetry.update();
        }

        flywheel.stop();
        TARGET_RPM = 0;
    }
}
