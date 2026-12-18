package org.firstinspires.ftc.teamcode.OpModes;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.OpModes.mechanisms.Flywheel;
import org.firstinspires.ftc.teamcode.OpModes.mechanisms.PedroPoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Shared controls and aiming for the four BIOBUZZ TeleOps. */
public abstract class BiobuzzTeleOp extends LinearOpMode {
    // Pedro coordinates in inches. +X points from red to blue. +Y points away from the audience.
    private static final double RED_HIVE_X = 59.25;
    private static final double BLUE_HIVE_X = 84.75;
    private static final double AUDIENCE_OPENING_Y = 56.9;
    private static final double FAR_OPENING_Y = 87.1;

    protected enum Start {
        RED_AUDIENCE(false, true, 55, 9, 90),
        BLUE_AUDIENCE(true, true, 79.5, 9, 90),
        RED_FAR(false, false, 62, 132.5, -90),
        BLUE_FAR(true, false, 86.5, 132.5, 270);

        final boolean blue;
        final boolean audience;
        final Pose pose;

        Start(boolean blue, boolean audience, double x, double y, double headingDegrees) {
            this.blue = blue;
            this.audience = audience;
            this.pose = new Pose(x, y, Math.toRadians(headingDegrees));
        }
    }

    // Starting positions. Verify direction and linkage clearance on the robot.
    private static final double SWEEPER_UP = 0.0;
    private static final double SWEEPER_DOWN = 0.40;
    private static final double TRAPDOOR_OPEN = 0.40;
    private static final double TRAPDOOR_CLOSED = 0.15;
    private static final double INTAKE_POWER = 1.0;
    private static final int SHOOTER_RPM = 3500;
    private static final double RUMBLE_DISTANCE_IN = 17;
    private static final double RUMBLE_TOLERANCE_IN = 2;
    private static final double RUMBLE_RESET_TOLERANCE_IN = 3;
    private static final double FEED_DELAY_SECONDS = 0.5;

    private static final double ROTATION_KP = 0.004;
    private static final double MAX_AUTO_ROTATION = 0.45;
    private static final double MIN_AUTO_ROTATION = 0.20;
    private static final double AIM_DEADBAND_DEG = 1.7;
    private static final double AIM_TRIM_STICK_DEADBAND = 0.15;
    private static final double AIM_TRIM_DEG_PER_SECOND = 6.0;
    private static final double MAX_AIM_TRIM_DEG = 12.0;
    private static final int RPM_TRIM_STEP = 50;
    private static final int MAX_SHOOTER_RPM = 6000;

    protected abstract Start startingSide();

    @Override
    public final void runOpMode() {
        Start start = startingSide();
        boolean blue = start.blue;
        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        GoBildaPinpointDriver pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        Pose autoEnd = PedroPoseStorage.endPose;
        boolean hasAutoPose = autoEnd != null && PedroPoseStorage.blueAlliance == blue;
        Pose initialFieldPose = hasAutoPose ? autoEnd : start.pose;
        localizer.setPose(initialFieldPose);

        DcMotor fl = hardwareMap.dcMotor.get("fl");
        DcMotor fr = hardwareMap.dcMotor.get("fr");
        DcMotor bl = hardwareMap.dcMotor.get("bl");
        DcMotor br = hardwareMap.dcMotor.get("br");
        DcMotor[] driveMotors = {fl, bl, fr, br};
        fl.setDirection(DcMotorSimple.Direction.FORWARD);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.REVERSE);
        br.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotor motor : driveMotors) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        DcMotor intakeLeft = hardwareMap.dcMotor.get("il");
        DcMotor intakeRight = hardwareMap.dcMotor.get("ir");
        intakeLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        Flywheel flywheel = new Flywheel(hardwareMap.dcMotor.get("sl"),
                hardwareMap.dcMotor.get("sr"), 28.0);
        Servo trapdoor = hardwareMap.servo.get("trapdoor");
        Servo sweeper = hardwareMap.servo.get("flowerSweeper");
        trapdoor.setPosition(TRAPDOOR_CLOSED);
        sweeper.setPosition(SWEEPER_UP);

        // Optional color sensor positioned where only the fourth ball covers it.
        // Uncomment the sensor setup, timer, and loop block to enable.
        // com.qualcomm.robotcore.hardware.NormalizedColorSensor fourthBallSensor =
        //         hardwareMap.get(com.qualcomm.robotcore.hardware.NormalizedColorSensor.class,
        //                 "fourthBallColor");
        // final float fourthBallAlphaThreshold = 0.08f; // Tune for your sensor and lighting.

        telemetry.addData("Alliance", blue ? "Blue" : "Red");
        telemetry.addData("Start side", start.audience ? "Audience" : "Far");
        telemetry.addData("Field pose", hasAutoPose ? "Auto handoff" : "Standalone start");
        telemetry.addData("Starting pose", "%.1f, %.1f in / %.1f deg",
                initialFieldPose.x(), initialFieldPose.y(), Math.toDegrees(initialFieldPose.heading()));
        if (hasAutoPose) {
            telemetry.addData("Saved auto pose", "%.1f, %.1f in / %.1f deg",
                    autoEnd.x(), autoEnd.y(), Math.toDegrees(autoEnd.heading()));
            localizer.update();
            Pose initialPose = localizer.pose();
            telemetry.addData("Live Pinpoint pose", "%.1f, %.1f in / %.1f deg",
                    initialPose.x(), initialPose.y(), Math.toDegrees(initialPose.heading()));
        }
        telemetry.addLine(blue
                ? "Either gamepad: D-pad left = audience, right = far side"
                : "Either gamepad: D-pad left = far side, right = audience");
        telemetry.addLine("Gamepad 2: right stick trims aim, D-pad up/down trims RPM.");
        telemetry.addLine("Gamepad 1: hold left trigger to spit.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            return;
        }
        if (hasAutoPose) {
            PedroPoseStorage.endPose = null;
        }

        Gamepad previous1 = new Gamepad();
        Gamepad previous2 = new Gamepad();
        previous1.copy(gamepad1);
        previous2.copy(gamepad2);
        boolean autoAim = false;
        boolean sweeperDown = false;
        boolean audienceCell = start.audience;
        boolean distanceRumbleSent = false;
        double audienceAimTrim = 0;
        double farAimTrim = 0;
        int rpmTrim = 0;
        boolean wasFeeding = false;
        ElapsedTime feedTimer = new ElapsedTime();
        double targetX = blue ? BLUE_HIVE_X : RED_HIVE_X;

        // com.qualcomm.robotcore.util.ElapsedTime fourthBallTimer =
        //         new com.qualcomm.robotcore.util.ElapsedTime();
        // boolean fourthBallRumbling = false;

        ElapsedTime trimTimer = new ElapsedTime();
        while (opModeIsActive()) {
            if (gamepad1.right_trigger > 0.5 && previous1.right_trigger <= 0.5) {
                autoAim = !autoAim;
            }
            if (gamepad1.cross && !previous1.cross) {
                sweeperDown = !sweeperDown;
                sweeper.setPosition(sweeperDown ? SWEEPER_DOWN : SWEEPER_UP);
            }

            // Gamepad 1 wins if both drivers press a target button on the same loop.
            if (gamepad1.dpad_left && !previous1.dpad_left) {
                audienceCell = blue;
            } else if (gamepad1.dpad_right && !previous1.dpad_right) {
                audienceCell = !blue;
            } else if (gamepad2.dpad_left && !previous2.dpad_left) {
                audienceCell = blue;
            } else if (gamepad2.dpad_right && !previous2.dpad_right) {
                audienceCell = !blue;
            }

            if (gamepad2.dpad_up && !previous2.dpad_up) {
                rpmTrim = Math.min(MAX_SHOOTER_RPM - SHOOTER_RPM, rpmTrim + RPM_TRIM_STEP);
            } else if (gamepad2.dpad_down && !previous2.dpad_down) {
                rpmTrim = Math.max(-SHOOTER_RPM, rpmTrim - RPM_TRIM_STEP);
            }

            double trimDt = Math.min(trimTimer.seconds(), 0.05);
            trimTimer.reset();
            double aimTrim = audienceCell ? audienceAimTrim : farAimTrim;
            double trimStick = gamepad2.right_stick_x;
            if (Math.abs(trimStick) > AIM_TRIM_STICK_DEADBAND) {
                // Left is a positive (counterclockwise) correction in Pedro coordinates.
                aimTrim = clip(aimTrim - trimStick * AIM_TRIM_DEG_PER_SECOND * trimDt,
                        -MAX_AIM_TRIM_DEG, MAX_AIM_TRIM_DEG);
                if (audienceCell) {
                    audienceAimTrim = aimTrim;
                } else {
                    farAimTrim = aimTrim;
                }
            }
            previous1.copy(gamepad1);
            previous2.copy(gamepad2);

            localizer.update();
            Pose robot = localizer.pose();
            double x = robot.x();
            double y = robot.y();
            double heading = Math.toDegrees(robot.heading());
            boolean poseReady = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                    && Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading);

            double forward = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;
            if (Math.abs(turn) < 0.05) {
                turn = 0;
            }

            double targetY = audienceCell ? AUDIENCE_OPENING_Y : FAR_OPENING_Y;
            double dx = targetX - x;
            double dy = targetY - y;
            double distance = Math.hypot(dx, dy);
            if (poseReady) {
                double distanceError = Math.abs(distance - RUMBLE_DISTANCE_IN);
                if (distanceError <= RUMBLE_TOLERANCE_IN && !distanceRumbleSent) {
                    gamepad1.rumble(250);
                    distanceRumbleSent = true;
                } else if (distanceError >= RUMBLE_RESET_TOLERANCE_IN) {
                    distanceRumbleSent = false;
                }
            }
            if (autoAim && poseReady && distance > 1.0) {
                double targetHeading = Math.toDegrees(Math.atan2(dy, dx)) + aimTrim;
                double error = AngleUnit.normalizeDegrees(targetHeading - heading);
                turn = clip(autoTurn(error) + 0.3 * turn, -MAX_AUTO_ROTATION, MAX_AUTO_ROTATION);
                telemetry.addData("Heading error", "%.1f deg", error);
            }
            int requestedRpm = SHOOTER_RPM + rpmTrim;
            flywheel.setTargetRPM(requestedRpm);
            flywheel.update();

            double scale = Math.max(1.0, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
            fl.setPower((forward + strafe + turn) / scale);
            bl.setPower((forward - strafe + turn) / scale);
            fr.setPower((forward - strafe - turn) / scale);
            br.setPower((forward + strafe - turn) / scale);

            boolean spit = gamepad1.left_trigger > 0.5;
            boolean feed = gamepad1.left_bumper && !spit;
            if (feed && !wasFeeding) {
                feedTimer.reset();
            }
            wasFeeding = feed;
            trapdoor.setPosition(feed ? TRAPDOOR_OPEN : TRAPDOOR_CLOSED);

            // While the left bumper is held, let the trapdoor clear before moving the intake.
            boolean runIntake = feed ? feedTimer.seconds() >= FEED_DELAY_SECONDS : gamepad1.right_bumper;
            double intakePower = 0;
            if (spit) {
                intakePower = -INTAKE_POWER;
            } else if (runIntake) {
                intakePower = INTAKE_POWER;
            }
            intakeLeft.setPower(intakePower);
            intakeRight.setPower(intakePower);

            // Rumble after the fourth ball covers the sensor for more than one second.
            // boolean fourthBallPresent =
            //         fourthBallSensor.getNormalizedColors().alpha >= fourthBallAlphaThreshold;
            // if (!fourthBallPresent) {
            //     fourthBallTimer.reset();
            // }
            // if (fourthBallPresent && fourthBallTimer.seconds() > 1.0 && !fourthBallRumbling) {
            //     gamepad1.rumble(Gamepad.RUMBLE_DURATION_CONTINUOUS);
            //     fourthBallRumbling = true;
            // } else if (!fourthBallPresent && fourthBallRumbling) {
            //     gamepad1.stopRumble();
            //     fourthBallRumbling = false;
            // }

            telemetry.addData("Target cell", audienceCell ? "Audience side" : "Far side");
            telemetry.addData("Field pose", poseReady ? "Ready" : "Check Pinpoint");
            telemetry.addData("Pose", "%.1f, %.1f in / %.1f deg", x, y, heading);
            telemetry.addData("Auto-aim", autoAim ? "On" : "Off");
            telemetry.addData("Aim trim (+left / -right)", "%+.1f deg", aimTrim);
            if (poseReady) {
                telemetry.addData("Target distance (in)", distance);
            } else {
                telemetry.addData("Target distance (in)", "Waiting for Pinpoint");
            }
            telemetry.addData("RPM trim", "%+d", rpmTrim);
            telemetry.addData("Requested RPM", requestedRpm);
            telemetry.addData("Measured RPM", flywheel.getRPM());
            telemetry.addData("Flower sweeper", sweeperDown ? "Down" : "Up");
            telemetry.update();
        }

        for (DcMotor motor : driveMotors) {
            motor.setPower(0);
        }
        intakeLeft.setPower(0);
        intakeRight.setPower(0);
        flywheel.stop();
        trapdoor.setPosition(TRAPDOOR_CLOSED);
        sweeper.setPosition(SWEEPER_UP);
        gamepad1.stopRumble();
    }

    private static double autoTurn(double error) {
        if (Math.abs(error) <= AIM_DEADBAND_DEG) {
            return 0.0;
        }
        return Math.copySign(clip(ROTATION_KP * Math.abs(error), MIN_AUTO_ROTATION, MAX_AUTO_ROTATION),
                -error);
    }

    private static double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
