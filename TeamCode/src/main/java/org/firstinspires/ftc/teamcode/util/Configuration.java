package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

public class Configuration {
    public static Alliance alliance = Alliance.Blue;
    public static StartingPos startingPos = StartingPos.LeftOfPark;
    public static Pose endingPos = null;
    public static AutoMode autoMode = AutoMode.JustShoot;
    public static FieldSide autoGoal;

    public static TurretAimingMode aimingMode;
    public static boolean autoRan = false;
    public static DebugAmount debugAmount;
    public static ParkingSpot parkingSpot;
    public static FeedMode feedMode = FeedMode.MIXED;
}
