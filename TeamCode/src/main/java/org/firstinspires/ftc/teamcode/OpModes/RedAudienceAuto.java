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

@Autonomous(name = "Red Audience Auto", group = "Autonomous")
public class RedAudienceAuto extends LinearOpMode {

    private static final double SHOOTER_RPM = 3800;
    private static final double SPIN_UP_SECONDS = 1.5;
    private static final double DOOR_DELAY_SECONDS = 0.5;
    private static final double FEED_SECONDS = 1.0;
    private static final double TRAPDOOR_CLOSED = 0.15;
    private static final double TRAPDOOR_OPEN = 0.40;

    private Follower follower;
    private GoBildaPinpointDriver pinpoint;
    private Flywheel flywheel;
    private DcMotor intakeLeft;
    private DcMotor intakeRight;
    private Servo trapdoor;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose redAudienceAuto = poseFactory.of(55, 9, 90);
    private final Pose point1 = poseFactory.of(20, 47.5, 180);
    private final Pose point1Segment1Start = poseFactory.of(20, 47.5, 90);
    private final Pose point1Segment1End = poseFactory.of(20, 47.5, 90);
    private final Pose point1Segment2Start = poseFactory.of(20, 47.5, 90);
    private final Pose point1Segment2End = poseFactory.of(20, 47.5, 180);
    private final Pose point1Segment3Start = poseFactory.of(20, 47.5, 180);
    private final Pose point1Segment3End = poseFactory.of(20, 47.5, 180);
    private final Pose point2Start = poseFactory.of(20, 47.5, 180);
    private final Pose point2 = poseFactory.of(14, 47.5, 180);
    private final Pose point3 = poseFactory.of(29.1108, 124.4655, 315);
    private final Pose point3Control1 = poseFactory.of(40.2284, 45.212, 0);
    private final Pose point3Control2 = poseFactory.of(27.3924, 60.7013, 0);
    private final Pose point3Control3 = poseFactory.of(30.0995, 86.3108, 0);
    private final Pose point3Segment1Start = poseFactory.of(29.1108, 124.4655, 180);
    private final Pose point3Segment1End = poseFactory.of(29.1108, 124.4655, 180);
    private final Pose point3Segment2Start = poseFactory.of(29.1108, 124.4655, 180);
    private final Pose point3Segment2End = poseFactory.of(29.1108, 124.4655, -45);
    private final Pose point4Start = poseFactory.of(29.1108, 124.4655, 90);
    private final Pose point4 = poseFactory.of(46.5, 121.6181, 90);
    private final Pose point5Start = poseFactory.of(46.5, 121.6181, 90);
    private final Pose point5 = poseFactory.of(46.5, 127, 90);
    private final Pose point6 = poseFactory.of(11, 97, 0);
    private final Pose point6Segment1Start = poseFactory.of(11, 97, 90);
    private final Pose point6Segment1End = poseFactory.of(11, 97, 90);
    private final Pose point6Segment2Start = poseFactory.of(11, 97, 90);
    private final Pose point6Segment2End = poseFactory.of(11, 97, 0);
    private final Pose point6Segment3Start = poseFactory.of(11, 97, 0);
    private final Pose point6Segment3End = poseFactory.of(11, 97, 0);

    @Override
    public void runOpMode() {
        PedroPoseStorage.endPose = null;
        PedroPoseStorage.blueAlliance = false;

        follower = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        follower.setPose(redAudienceAuto);
        follower.holdEnd.set(true);

        intakeLeft = hardwareMap.dcMotor.get("il");
        intakeRight = hardwareMap.dcMotor.get("ir");
        intakeLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        setIntake(false);
        trapdoor = hardwareMap.servo.get("trapdoor");
        trapdoor.setPosition(TRAPDOOR_CLOSED);
        flywheel = new Flywheel(hardwareMap.dcMotor.get("sl"), hardwareMap.dcMotor.get("sr"), 28.0);
        flywheel.stop();

        telemetry.addLine("Red audience start: (55, 9), facing away from the audience");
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
        follower.hold(redAudienceAuto);
        waitWhileUpdating(SPIN_UP_SECONDS, "Spinning up");
        shoot("Preload");

        drivePath(path1(), "Path 1", false);
        drivePath(path2(), "Path 2: first pickup", true);
        drivePath(path3(), "Path 3", false);
        shoot("First pickup");

        drivePath(path4(), "Path 4", false);
        drivePath(path5(), "Path 5: second pickup", true);
        drivePath(path6(), "Path 6", false);
        shoot("Second pickup");

        flywheel.setTargetRPM(0);
        flywheel.stop();
        follower.stop();
        follower.drivetrain.stop();
        while (opModeIsActive()) {
            updateRobot("Finished");
        }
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

    private Path path1() {
        return Paths.line(redAudienceAuto, point1)
                .heading(Interpolator.piecewise()
                        .until(0.2, Interpolator.linear(point1Segment1Start, point1Segment1End))
                        .until(0.75, Interpolator.linear(point1Segment2Start, point1Segment2End))
                        .until(1, Interpolator.linear(point1Segment3Start, point1Segment3End)));
    }

    private Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    private Path path3() {
        return Paths.curve(point2, point3Control1, point3Control2, point3Control3, point3)
                .heading(Interpolator.piecewise()
                        .until(0.5, Interpolator.linear(point3Segment1Start, point3Segment1End))
                        .until(1, Interpolator.linear(point3Segment2Start, point3Segment2End)));
    }

    private Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    private Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    private Path path6() {
        return Paths.line(point5, point6)
                .heading(Interpolator.piecewise()
                        .until(0.5, Interpolator.linear(point6Segment1Start, point6Segment1End))
                        .until(0.75, Interpolator.linear(point6Segment2Start, point6Segment2End))
                        .until(1, Interpolator.linear(point6Segment3Start, point6Segment3End)));
    }
}
