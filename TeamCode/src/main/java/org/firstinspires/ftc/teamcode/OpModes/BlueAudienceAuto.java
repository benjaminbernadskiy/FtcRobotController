package org.firstinspires.ftc.teamcode.OpModes;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.OpModes.mechanisms.Flywheel;
import org.firstinspires.ftc.teamcode.OpModes.mechanisms.PedroPoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Blue Audience Auto", group = "Autonomous")
public class BlueAudienceAuto extends LinearOpMode {

    private static final double SHOOTER_RPM = 3300;
    private static final double SPIN_UP_SECONDS = 1.5;
    private static final double DOOR_DELAY_SECONDS = 0.5;
    private static final double FEED_SECONDS = 1.5;
    private static final double FLOWER_PICKUP_HOLD_SECONDS = 0.75;
    private static final double TRAPDOOR_CLOSED = 0.15;
    private static final double TRAPDOOR_OPEN = 0.40;
    private static final double SWEEPER_UP = 0.0;
    private static final double SWEEPER_DOWN = 0.40;
    private static final double SWEEPER_RAISE_DELAY_SECONDS = 0.5;

    private Follower follower;
    private GoBildaPinpointDriver pinpoint;
    private Flywheel flywheel;
    private DcMotor intakeLeft;
    private DcMotor intakeRight;
    private Servo trapdoor;
    private Servo flowerSweeper;
    private final ElapsedTime sweeperRaiseTimer = new ElapsedTime();
    private boolean sweeperRaisePending;

    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75);

    private final Pose start = poseFactory.of(62, 132.5, -90);
    private final Pose movetolaunch1 = poseFactory.of(59.4886, 40, 90);
    private final Pose movetolaunch1Control1 = poseFactory.of(40.1954, 102.4551, 0);
    private final Pose movetolaunch1Control2 = poseFactory.of(17.2397, 115.6879, 0);
    private final Pose movetolaunch1Control3 = poseFactory.of(32.1622, 64.0651, 0);
    private final Pose movetolaunch1Control4 = poseFactory.of(16.0856, 25.7514, 0);
    private final Pose movetolaunch1Control5 = poseFactory.of(37.8067, 19.2202, 0);
    private final Pose movetoflower1Start = poseFactory.of(59.4886, 40, 90);
    private final Pose movetoflower1 = poseFactory.of(46.5, 120.0266, 90);
    private final Pose movetoflower1Control1 = poseFactory.of(75.0398, 101.5354, 0);
    private final Pose pollinate1Start = poseFactory.of(46.5, 120.0266, 90);
    private final Pose pollinate1 = poseFactory.of(46.5, 128, 90);
    private final Pose movetolaunch2 = poseFactory.of(57, 105, 270);
    private final Pose movetolaunch2Segment1Start = poseFactory.of(57, 105, 90);
    private final Pose movetolaunch2Segment1End = poseFactory.of(57, 105, 90);
    private final Pose movetolaunch2Segment2Start = poseFactory.of(57, 105, 90);
    private final Pose movetolaunch2Segment2End = poseFactory.of(57, 105, -90);
    private final Pose parkStart = poseFactory.of(57, 105, -90);
    private final Pose park = poseFactory.of(12.7217, 94.6053, 0);

    @Override
    public void runOpMode() {
        PedroPoseStorage.endPose = null;
        PedroPoseStorage.blueAlliance = true;

        follower = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        follower.setPose(start);
        follower.holdEnd.set(true);

        intakeLeft = hardwareMap.dcMotor.get("il");
        intakeRight = hardwareMap.dcMotor.get("ir");
        intakeLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        setIntake(false);
        trapdoor = hardwareMap.servo.get("trapdoor");
        trapdoor.setPosition(TRAPDOOR_CLOSED);
        flowerSweeper = hardwareMap.servo.get("flowerSweeper");
        sweeperRaisePending = false;
        flowerSweeper.setPosition(SWEEPER_UP);
        flywheel = new Flywheel(hardwareMap.dcMotor.get("sl"), hardwareMap.dcMotor.get("sr"), 28.0);
        flywheel.stop();

        telemetry.addData("Starting pose", "(%.1f, %.1f), %.0f deg",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) {
            return;
        }

        updateRobot("Checking Pinpoint");
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            telemetry.addLine("Pinpoint is not ready.");
            telemetry.update();
            return;
        }

        flywheel.setTargetRPM(SHOOTER_RPM);
        ElapsedTime spinUpTimer = new ElapsedTime();
        drivePath(movetolaunch1(), "Move to preload shot", false);
        waitWhileUpdating(SPIN_UP_SECONDS - spinUpTimer.seconds(), "Finishing shooter spin-up");
        shoot("Preload");

        if (opModeIsActive()) {
            flowerSweeper.setPosition(SWEEPER_DOWN);
            drivePath(movetoflower1(), "Move to first flower", false);
            drivePath(pollinate1(), "First pickup", true);
        }
        driveAwayFromFlower(movetolaunch2(), "Move to second shot");
        shoot("Flower pickup");

        flywheel.setTargetRPM(0);
        flywheel.stop();
        drivePath(park(), "Park", false);

        follower.stop();
        follower.drivetrain.stop();
        while (opModeIsActive()) {
            updateRobot("Finished");
        }
    }

    private void driveAwayFromFlower(Path path, String stage) {
        if (!opModeIsActive()) {
            return;
        }
        sweeperRaiseTimer.reset();
        sweeperRaisePending = true;
        drivePath(path, stage, false);
    }

    private void drivePath(Path path, String stage, boolean collect) {
        if (!opModeIsActive()) {
            return;
        }

        setIntake(collect);
        follower.follow(path);
        while (opModeIsActive() && follower.following()) {
            updateRobot(stage);
        }
        if (collect) {
            waitWhileUpdating(FLOWER_PICKUP_HOLD_SECONDS, stage + ": holding at flower");
        }
        setIntake(false);
    }

    private void shoot(String shot) {
        if (!opModeIsActive()) {
            return;
        }

        trapdoor.setPosition(TRAPDOOR_OPEN);
        waitWhileUpdating(DOOR_DELAY_SECONDS, shot + ": opening trapdoor");
        if (opModeIsActive()) {
            setIntake(true);
            waitWhileUpdating(FEED_SECONDS, shot + ": feeding");
        }
        setIntake(false);
        trapdoor.setPosition(TRAPDOOR_CLOSED);
    }

    private void waitWhileUpdating(double seconds, String stage) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            updateRobot(stage);
        }
    }

    private void setIntake(boolean on) {
        intakeLeft.setPower(on ? 1.0 : 0.0);
        intakeRight.setPower(on ? 1.0 : 0.0);
    }

    private void updateRobot(String stage) {
        follower.update();
        flywheel.update();
        if (sweeperRaisePending && sweeperRaiseTimer.seconds() >= SWEEPER_RAISE_DELAY_SECONDS) {
            flowerSweeper.setPosition(SWEEPER_UP);
            sweeperRaisePending = false;
        }

        Pose measured = follower.pose();
        if (pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(measured.x()) && Double.isFinite(measured.y())
                && Double.isFinite(measured.heading())) {
            PedroPoseStorage.endPose = measured;
        }

        telemetry.addData("Stage", stage);
        telemetry.addData("Measured pose", "%.1f, %.1f in / %.1f deg",
                measured.x(), measured.y(), Math.toDegrees(measured.heading()));
        telemetry.addData("Measured RPM", "%.0f", flywheel.getRPM());
        telemetry.update();
    }

    private Path movetolaunch1() {
        return Paths.curve(start, movetolaunch1Control1, movetolaunch1Control2, movetolaunch1Control3,
                        movetolaunch1Control4, movetolaunch1Control5, movetolaunch1)
                .linear(start, movetolaunch1);
    }

    private Path movetoflower1() {
        return Paths.curve(movetoflower1Start, movetoflower1Control1, movetoflower1)
                .linear(movetoflower1Start, movetoflower1);
    }

    private Path pollinate1() {
        return Paths.line(pollinate1Start, pollinate1).linear(pollinate1Start, pollinate1);
    }

    private Path movetolaunch2() {
        return Paths.line(pollinate1, movetolaunch2)
                .heading(Interpolator.piecewise()
                        .until(0.5, Interpolator.linear(movetolaunch2Segment1Start, movetolaunch2Segment1End))
                        .until(1, Interpolator.linear(movetolaunch2Segment2Start, movetolaunch2Segment2End)));
    }

    private Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }
}