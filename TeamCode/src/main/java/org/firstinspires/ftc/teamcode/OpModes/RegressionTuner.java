package org.firstinspires.ftc.teamcode.OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.OpModes.mechanisms.Flywheel;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@TeleOp(name = "Regression Tuner", group = "Tuning")
public class RegressionTuner extends LinearOpMode {
    public static volatile double TARGET_RPM = 0;

    private static final double RPM_STEP = 100;
    private static final double MAX_RPM = 6000;

    // Pedro field coordinates in inches for the Red audience-side Hive cell.
    private static final double TARGET_X = 59.25;
    private static final double TARGET_Y = 56.9;
    private static final Pose START_POSE = new Pose(55, 9, Math.toRadians(90));

    private static final double TRAPDOOR_OPEN = 0.40;
    private static final double TRAPDOOR_CLOSED = 0.15;
    private static final double INTAKE_POWER = 1.0;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        GoBildaPinpointDriver pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        localizer.setPose(START_POSE);

        DcMotor frontLeft = hardwareMap.dcMotor.get("fl");
        DcMotor backLeft = hardwareMap.dcMotor.get("bl");
        DcMotor frontRight = hardwareMap.dcMotor.get("fr");
        DcMotor backRight = hardwareMap.dcMotor.get("br");
        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);
        DcMotor[] driveMotors = {frontLeft, backLeft, frontRight, backRight};
        for (DcMotor motor : driveMotors) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        DcMotor intakeLeft = hardwareMap.dcMotor.get("il");
        DcMotor intakeRight = hardwareMap.dcMotor.get("ir");
        intakeLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        Servo trapdoor = hardwareMap.servo.get("trapdoor");
        trapdoor.setPosition(TRAPDOOR_CLOSED);

        Flywheel flywheel = new Flywheel(hardwareMap.dcMotor.get("sl"),
                hardwareMap.dcMotor.get("sr"), 28.0);
        flywheel.stop();

        telemetry.addData("Target", "Red audience-side Hive cell");
        telemetry.addLine("Start on (55, 9) facing away from the audience (90 deg).");
        telemetry.addLine("Left bumper feeds. Right bumper loads with the trapdoor closed.");
        telemetry.addLine("Gamepad 1 D-pad up/down adjusts target by 100 RPM per press.");
        telemetry.addLine("Gamepad 1 B sets target to 0 RPM. FTC Dashboard can also set TARGET_RPM.");
        telemetry.update();
        waitForStart();

        boolean upWasPressed = gamepad1.dpad_up;
        boolean downWasPressed = gamepad1.dpad_down;

        while (opModeIsActive()) {
            localizer.update();
            Pose robot = localizer.pose();
            double x = robot.x();
            double y = robot.y();

            double forward = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;
            if (Math.abs(turn) < 0.05) {
                turn = 0;
            }
            double scale = Math.max(1.0, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
            frontLeft.setPower((forward + strafe + turn) / scale);
            backLeft.setPower((forward - strafe + turn) / scale);
            frontRight.setPower((forward - strafe - turn) / scale);
            backRight.setPower((forward + strafe - turn) / scale);

            boolean feed = gamepad1.left_bumper;
            double intakePower = feed || gamepad1.right_bumper ? INTAKE_POWER : 0;
            trapdoor.setPosition(feed ? TRAPDOOR_OPEN : TRAPDOOR_CLOSED);
            intakeLeft.setPower(intakePower);
            intakeRight.setPower(intakePower);

            boolean upPressed = gamepad1.dpad_up;
            boolean downPressed = gamepad1.dpad_down;
            boolean increase = upPressed && !upWasPressed;
            boolean decrease = downPressed && !downWasPressed;
            upWasPressed = upPressed;
            downWasPressed = downPressed;

            double rpm = TARGET_RPM;
            rpm = Double.isFinite(rpm) ? Math.max(0, Math.min(MAX_RPM, rpm)) : 0;

            if (gamepad1.b) {
                rpm = 0;
                TARGET_RPM = rpm;
            } else if (increase != decrease) {
                rpm = Math.max(0, Math.min(MAX_RPM, rpm + (increase ? RPM_STEP : -RPM_STEP)));
                TARGET_RPM = rpm;
            }
            flywheel.setTargetRPM(rpm);
            flywheel.update();

            telemetry.addData("Target", "Red audience-side Hive cell");
            telemetry.addData("Robot X (in)", x);
            telemetry.addData("Robot Y (in)", y);
            telemetry.addData("Heading (deg)", Math.toDegrees(robot.heading()));
            if (pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                    && Double.isFinite(x) && Double.isFinite(y)) {
                telemetry.addData("Target distance (in)", Math.hypot(TARGET_X - x, TARGET_Y - y));
            } else {
                telemetry.addLine("Target distance unavailable. Check Pinpoint status.");
            }
            telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
            telemetry.addData("Trapdoor", feed ? "Open" : "Closed");
            telemetry.addData("Requested RPM", rpm);
            telemetry.addData("Measured RPM", flywheel.getRPM());
            telemetry.update();
        }

        for (DcMotor motor : driveMotors) {
            motor.setPower(0);
        }
        intakeLeft.setPower(0);
        intakeRight.setPower(0);
        trapdoor.setPosition(TRAPDOOR_CLOSED);
        flywheel.stop();
        TARGET_RPM = 0;
    }
}
