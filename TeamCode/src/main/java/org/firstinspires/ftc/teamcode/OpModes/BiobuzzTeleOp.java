//package org.firstinspires.ftc.teamcode.OpModes;
//
//import com.pedropathing.math.Pose;
//import com.pedropathing.revhub.localizers.PinpointLocalizer;
//import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.hardware.Gamepad;
//import com.qualcomm.robotcore.hardware.Servo;
//
//import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//import org.firstinspires.ftc.teamcode.OpModes.mechanisms.Flywheel;
//import org.firstinspires.ftc.teamcode.pedro.Constants;
//
///** Shared controls and aiming for BIOBUZZ Blue and BIOBUZZ Red. */
//public abstract class BiobuzzTeleOp extends LinearOpMode {
//    // Pedro coordinates in inches. +X points from red to blue. +Y points away from the audience.
//    private static final double RED_HIVE_X = 59.25;
//    private static final double BLUE_HIVE_X = 84.75;
//    private static final double AUDIENCE_OPENING_Y = 56.9;
//    private static final double FAR_OPENING_Y = 87.1;
//
//    // Square resets to the alliance's marked position. Circle resets to field center facing red.
//    private static final Pose BLUE_START = new Pose(132, 36, Math.PI);
//    private static final Pose RED_START = new Pose(12, 36, 0);
//    private static final Pose CENTER_POSE = new Pose(72, 72, Math.PI);
//
//    // Starting positions. Verify direction and linkage clearance on the robot.
//    private static final double SWEEPER_UP = 0.45;
//    private static final double SWEEPER_DOWN = 0.55;
//    private static final double TRAPDOOR_OPEN = 1.0;
//    private static final double TRAPDOOR_CLOSED = 0.75;
//    private static final double INTAKE_POWER = -1.0;
//    private static final double FALLBACK_RPM = 3100;
//
//    private static final double ROTATION_KP = 0.004;
//    private static final double MAX_AUTO_ROTATION = 0.45;
//    private static final double MIN_AUTO_ROTATION = 0.20;
//    private static final double AIM_DEADBAND_DEG = 1.7;
//
//    protected abstract boolean isBlueAlliance();
//
//    @Override
//    public final void runOpMode() {
//        boolean blue = isBlueAlliance();
//        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
//        GoBildaPinpointDriver pinpoint = hardwareMap.get(
//                GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
//        Pose autoEnd = PedroPoseStorage.endPose;
//        boolean fieldPoseSet = autoEnd != null && PedroPoseStorage.blueAlliance == blue;
//        localizer.setPose(fieldPoseSet ? autoEnd : CENTER_POSE);
//
//        DcMotor fl = hardwareMap.dcMotor.get("fl");
//        DcMotor fr = hardwareMap.dcMotor.get("fr");
//        DcMotor bl = hardwareMap.dcMotor.get("bl");
//        DcMotor br = hardwareMap.dcMotor.get("br");
//        DcMotor[] driveMotors = {fl, fr, bl, br};
//        for (DcMotor motor : driveMotors) {
//            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        }
//        fl.setDirection(DcMotorSimple.Direction.REVERSE);
//        bl.setDirection(DcMotorSimple.Direction.REVERSE);
//
//        DcMotor intakeLeft = hardwareMap.dcMotor.get("intakeLeft");
//        DcMotor intakeRight = hardwareMap.dcMotor.get("intakeRight");
//        intakeLeft.setDirection(DcMotorSimple.Direction.REVERSE);
//
//        Flywheel flywheel = new Flywheel(hardwareMap.dcMotor.get("flyWheelLeft"),
//                hardwareMap.dcMotor.get("flyWheelRight"), 28.0);
//        Servo trapdoor = hardwareMap.servo.get("trapdoor");
//        Servo sweeper = hardwareMap.servo.get("flowerSweeper");
//        trapdoor.setPosition(TRAPDOOR_CLOSED);
//        sweeper.setPosition(SWEEPER_UP);
//
//        // Optional color sensor positioned where only the fourth ball covers it.
//        // Uncomment the sensor setup, timer, loop block, and stopRumble at the end to enable.
//        // com.qualcomm.robotcore.hardware.NormalizedColorSensor fourthBallSensor =
//        //         hardwareMap.get(com.qualcomm.robotcore.hardware.NormalizedColorSensor.class,
//        //                 "fourthBallColor");
//        // final float fourthBallAlphaThreshold = 0.08f; // Tune for your sensor and lighting.
//
//        telemetry.addData("Alliance", blue ? "Blue" : "Red");
//        telemetry.addData("Field pose", fieldPoseSet ? "Auto handoff" : "Set at a known mark");
//        if (fieldPoseSet) {
//            telemetry.addData("Saved auto pose", "%.1f, %.1f in / %.1f deg",
//                    autoEnd.x(), autoEnd.y(), Math.toDegrees(autoEnd.heading()));
//            localizer.update();
//            Pose initialPose = localizer.pose();
//            telemetry.addData("Live Pinpoint pose", "%.1f, %.1f in / %.1f deg",
//                    initialPose.x(), initialPose.y(), Math.toDegrees(initialPose.heading()));
//        }
//        telemetry.addLine(blue
//                ? "Either gamepad: D-pad left = audience, right = far side"
//                : "Either gamepad: D-pad left = far side, right = audience");
//        telemetry.update();
//        waitForStart();
//        if (isStopRequested()) {
//            return;
//        }
//        PedroPoseStorage.endPose = null;
//
//        Gamepad previous1 = new Gamepad();
//        Gamepad previous2 = new Gamepad();
//        previous1.copy(gamepad1);
//        previous2.copy(gamepad2);
//        boolean launchMode = false;
//        boolean sweeperDown = false;
//        boolean audienceCell = true;
//        double targetX = blue ? BLUE_HIVE_X : RED_HIVE_X;
//
//        // com.qualcomm.robotcore.util.ElapsedTime fourthBallTimer =
//        //         new com.qualcomm.robotcore.util.ElapsedTime();
//        // boolean fourthBallRumbling = false;
//
//        while (opModeIsActive()) {
//            if (gamepad1.square && !previous1.square) {
//                localizer.setPose(blue ? BLUE_START : RED_START);
//                fieldPoseSet = true;
//            } else if (gamepad1.circle && !previous1.circle) {
//                localizer.setPose(CENTER_POSE);
//                fieldPoseSet = true;
//            }
//
//            if (gamepad1.right_trigger > 0.5 && previous1.right_trigger <= 0.5) {
//                launchMode = !launchMode;
//            }
//            if (gamepad1.cross && !previous1.cross) {
//                sweeperDown = !sweeperDown;
//                sweeper.setPosition(sweeperDown ? SWEEPER_DOWN : SWEEPER_UP);
//            }
//
//            // Gamepad 1 wins if both drivers press a target button on the same loop.
//            if (gamepad1.dpad_left && !previous1.dpad_left) {
//                audienceCell = blue;
//            } else if (gamepad1.dpad_right && !previous1.dpad_right) {
//                audienceCell = !blue;
//            } else if (gamepad2.dpad_left && !previous2.dpad_left) {
//                audienceCell = blue;
//            } else if (gamepad2.dpad_right && !previous2.dpad_right) {
//                audienceCell = !blue;
//            }
//            previous1.copy(gamepad1);
//            previous2.copy(gamepad2);
//
//            localizer.update();
//            Pose robot = localizer.pose();
//            double x = robot.x();
//            double y = robot.y();
//            double heading = Math.toDegrees(robot.heading());
//            boolean poseReady = fieldPoseSet
//                    && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
//                    && Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading);
//
//            double forward = -gamepad1.left_stick_y;
//            double strafe = gamepad1.left_stick_x * 1.1;
//            double turn = gamepad1.right_stick_x;
//
//            double targetY = audienceCell ? AUDIENCE_OPENING_Y : FAR_OPENING_Y;
//            double dx = targetX - x;
//            double dy = targetY - y;
//            double distance = Math.hypot(dx, dy);
//            double rpm = FALLBACK_RPM;
//            if (poseReady && distance > 1.0) {
//                rpm = shotRpm(distance);
//                if (launchMode) {
//                    double error = AngleUnit.normalizeDegrees(Math.toDegrees(Math.atan2(dy, dx)) - heading);
//                    turn = clip(autoTurn(error) + 0.3 * turn, -MAX_AUTO_ROTATION, MAX_AUTO_ROTATION);
//                    telemetry.addData("Heading error", "%.1f deg", error);
//                }
//            }
//            flywheel.setTargetRPM(rpm);
//            flywheel.update();
//
//            double scale = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1);
//            fl.setPower((forward + strafe + turn) / scale);
//            bl.setPower((forward - strafe + turn) / scale);
//            fr.setPower((forward - strafe - turn) / scale);
//            br.setPower((forward + strafe - turn) / scale);
//
//            double intakePower = gamepad1.left_bumper || gamepad1.right_bumper ? INTAKE_POWER : 0;
//            intakeLeft.setPower(intakePower);
//            intakeRight.setPower(intakePower);
//            trapdoor.setPosition(gamepad1.left_bumper ? TRAPDOOR_OPEN : TRAPDOOR_CLOSED);
//
//            // Rumble after the fourth ball covers the sensor for more than one second.
//            // boolean fourthBallPresent =
//            //         fourthBallSensor.getNormalizedColors().alpha >= fourthBallAlphaThreshold;
//            // if (!fourthBallPresent) {
//            //     fourthBallTimer.reset();
//            // }
//            // if (fourthBallPresent && fourthBallTimer.seconds() > 1.0 && !fourthBallRumbling) {
//            //     gamepad1.rumble(Gamepad.RUMBLE_DURATION_CONTINUOUS);
//            //     fourthBallRumbling = true;
//            // } else if (!fourthBallPresent && fourthBallRumbling) {
//            //     gamepad1.stopRumble();
//            //     fourthBallRumbling = false;
//            // }
//
//            telemetry.addData("Target cell", audienceCell ? "Audience side" : "Far side");
//            telemetry.addData("Field pose", poseReady ? "Ready" : "Check Pinpoint / set known pose");
//            telemetry.addData("Pose", "%.1f, %.1f in / %.1f deg", x, y, heading);
//            telemetry.addData("Launch assist", launchMode ? "On" : "Off");
//            if (poseReady) {
//                telemetry.addData("Target distance", "%.1f in", distance);
//            }
//            telemetry.addData("Flywheel", "%.0f / %.0f RPM", flywheel.getRPM(), rpm);
//            telemetry.addData("Flower sweeper", sweeperDown ? "Down" : "Up");
//            telemetry.update();
//        }
//
//        for (DcMotor motor : driveMotors) {
//            motor.setPower(0);
//        }
//        intakeLeft.setPower(0);
//        intakeRight.setPower(0);
//        flywheel.stop();
//        trapdoor.setPosition(TRAPDOOR_CLOSED);
//        sweeper.setPosition(SWEEPER_UP);
//        // gamepad1.stopRumble();
//    }
//
//    private static double shotRpm(double distance) {
//        // Initial tune from DECODE. Measure again with the fixed shooter and BIOBUZZ Hive.
//        double rpm = distance <= 120
//                ? -0.0238095 * distance * distance + 17.54762 * distance + 1918.28571
//                : 4450;
//        return clip(rpm, 2600, 6000);
//    }
//
//    private static double autoTurn(double error) {
//        if (Math.abs(error) <= AIM_DEADBAND_DEG) {
//            return 0.0;
//        }
//        return Math.copySign(clip(ROTATION_KP * Math.abs(error), MIN_AUTO_ROTATION, MAX_AUTO_ROTATION),
//                -error);
//    }
//
//    private static double clip(double value, double min, double max) {
//        return Math.max(min, Math.min(max, value));
//    }
//}
