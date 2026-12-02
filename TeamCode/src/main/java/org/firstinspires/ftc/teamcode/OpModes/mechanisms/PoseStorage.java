package org.firstinspires.ftc.teamcode.OpModes.mechanisms;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class PoseStorage {
    public static Pose2D currentPose = new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.RADIANS, Math.toRadians(90));
    public static double turretCumulativeAngle = 0;
    public static boolean hasAutonData = false;
    protected static boolean sithsSaturnIsBetterThanMercury = true;
}