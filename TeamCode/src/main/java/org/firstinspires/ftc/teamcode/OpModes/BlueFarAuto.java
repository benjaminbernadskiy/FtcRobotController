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

@Autonomous(name = "Blue Far Auto", group = "Autonomous")
public class BlueFarAuto extends LinearOpMode {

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

    private final Pose blueFarStart = poseFactory.of(55, 9, 90);
    private final Pose movetolaunch1 = poseFactory.of(58.4272, 40, 90);
    private final Pose movetoflower1 = poseFactory.of(20, 47.5, 180);
    private final Pose movetoflower1Control1 = poseFactory.of(34.4765, 29.5573, 0);
    private final Pose movetoflower1Segment1Start = poseFactory.of(20, 47.5, 90);
    private final Pose movetoflower1Segment1End = poseFactory.of(20, 47.5, 90);
    private final Pose movetoflower1Segment2Start = poseFactory.of(20, 47.5, 90);
    private final Pose movetoflower1Segment2End = poseFactory.of(20, 47.5, 180);
    private final Pose movetoflower1Segment3Start = poseFactory.of(20, 47.5, 180);
    private final Pose movetoflower1Segment3End = poseFactory.of(20, 47.5, 180);
    private final Pose pollinate1Start = poseFactory.of(20, 47.5, 180);
    private final Pose pollinate1 = poseFactory.of(13.1736, 47.5464, 180);
    private final Pose point4 = poseFactory.of(58.9206, 43.6365, 270);
    private final Pose point4Control1 = poseFactory.of(47.2936, 17.5641, 0);
    private final Pose point4Segment1Start = poseFactory.of(58.9206, 43.6365, 180);
    private final Pose point4Segment1End = poseFactory.of(58.9206, 43.6365, 180);
    private final Pose point4Segment2Start = poseFactory.of(58.9206, 43.6365, 180);
    private final Pose point4Segment2End = poseFactory.of(58.9206, 43.6365, -90);
    private final Pose movetolaunch2Start = poseFactory.of(58.9206, 43.6365, -90);
    private final Pose movetolaunch2 = poseFactory.of(57, 105.5, -90);
    private final Pose movetolaunch2Control1 = poseFactory.of(58.5234, 115.4825, 0);
    private final Pose movetoflower2Start = poseFactory.of(57, 105.5, -90);
    private final Pose movetoflower2 = poseFactory.of(46.4407, 120.6113, 90);
    private final Pose pollinate2Start = poseFactory.of(46.4407, 120.6113, 90);
    private final Pose pollinate2 = poseFactory.of(46.1407, 127.4212, 90);
    private final Pose movetolaunch3Start = poseFactory.of(46.1407, 127.4212, 90);
    private final Pose movetolaunch3 = poseFactory.of(57, 105.5, -90);
    private final Pose park = poseFactory.of(11, 97, 0);
    private final Pose parkSegment1Start = poseFactory.of(11, 97, -90);
    private final Pose parkSegment1End = poseFactory.of(11, 97, -99);
    private final Pose parkSegment2Start = poseFactory.of(11, 97, -90);
    private final Pose parkSegment2End = poseFactory.of(11, 97, 0);
    private final Pose parkSegment3Start = poseFactory.of(11, 97, 0);
    private final Pose parkSegment3End = poseFactory.of(11, 97, 0);

    @Override
    public void runOpMode() {
        PedroPoseStorage.endPose = null;
        PedroPoseStorage.blueAlliance = true;

        follower = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        follower.setPose(blueFarStart);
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

        telemetry.addData("Blue far start", "(%.1f, %.1f), %.0f deg",
                blueFarStart.x(), blueFarStart.y(), Math.toDegrees(blueFarStart.heading()));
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
        driveAwayFromFlower(path4(), "Cross to far side");
        drivePath(movetolaunch2(), "Move to second shot", false);
        shoot("First pickup");

        if (opModeIsActive()) {
            flowerSweeper.setPosition(SWEEPER_DOWN);
            drivePath(movetoflower2(), "Move to second flower", false);
            drivePath(pollinate2(), "Second pickup", true);
        }
        driveAwayFromFlower(movetolaunch3(), "Move to third shot");
        shoot("Second pickup");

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
        return Paths.line(blueFarStart, movetolaunch1).linear(blueFarStart, movetolaunch1);
    }

    private Path movetoflower1() {
        return Paths.curve(movetolaunch1, movetoflower1Control1, movetoflower1)
                .heading(Interpolator.piecewise()
                        .until(0.2, Interpolator.linear(movetoflower1Segment1Start, movetoflower1Segment1End))
                        .until(0.75, Interpolator.linear(movetoflower1Segment2Start, movetoflower1Segment2End))
                        .until(1, Interpolator.linear(movetoflower1Segment3Start, movetoflower1Segment3End)));
    }

    private Path pollinate1() {
        return Paths.line(pollinate1Start, pollinate1).linear(pollinate1Start, pollinate1);
    }

    private Path path4() {
        return Paths.curve(pollinate1, point4Control1, point4)
                .heading(Interpolator.piecewise()
                        .until(0.5, Interpolator.linear(point4Segment1Start, point4Segment1End))
                        .until(1, Interpolator.linear(point4Segment2Start, point4Segment2End)));
    }

    private Path movetolaunch2() {
        return Paths.curve(movetolaunch2Start, movetolaunch2Control1, movetolaunch2).linear(movetolaunch2Start, movetolaunch2);
    }

    private Path movetoflower2() {
        return Paths.line(movetoflower2Start, movetoflower2).linear(movetoflower2Start, movetoflower2);
    }

    private Path pollinate2() {
        return Paths.line(pollinate2Start, pollinate2).linear(pollinate2Start, pollinate2);
    }

    private Path movetolaunch3() {
        return Paths.line(movetolaunch3Start, movetolaunch3).linear(movetolaunch3Start, movetolaunch3);
    }

    private Path park() {
        return Paths.line(movetolaunch3, park)
                .heading(Interpolator.piecewise()
                        .until(0.5, Interpolator.linear(parkSegment1Start, parkSegment1End))
                        .until(0.75, Interpolator.linear(parkSegment2Start, parkSegment2End))
                        .until(1, Interpolator.linear(parkSegment3Start, parkSegment3End)));
    }
}
