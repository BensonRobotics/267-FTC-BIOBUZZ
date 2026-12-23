package org.firstinspires.ftc.teamcode.tuning;

import com.pedropathing.math.Pose;

public class PathPoints {
    public static Pose blueStartLeftOfPark = new Pose(133.299, 8.2177, Math.PI);
    public static Pose blueStartRightOfPark = new Pose(132.6459, 55.5842, Math.PI);

    public static Pose blueScoringGoal = new Pose(83.9168, 127.2489, Math.PI * ((double) 3 / 4));
    public static Pose blueAudienceGoal = new Pose(83.0833, 21.0835, Math.PI / 2);

    public static Pose blueParkRight = new Pose(131, 45);
    public static Pose blueParkLeft = new Pose(131, 23);

    public static Pose blueScoringGoalControlPoint = new Pose(121.7118, 116.0245, 0);
    public static Pose blueAudienceGoalControlPoint = new Pose(130.4597, 16.2707, 0);

    public static Pose redStartRightOfPark = new Pose(8.6455, 85.6319, 0);
    public static Pose redStartLeftOfPark = new Pose(8.3371, 133.1805, 0);

    public static Pose redAudienceGoal = new Pose(58.888, 18.3218, Math.PI / 2);
    public static Pose redScoringGoal = new Pose(58.8065, 117.5568, Math.PI * ((double) 3 / 4));


    public static Pose redParkRight = new Pose(10, 95);
    public static Pose redParkLeft = new Pose(10, 118);

    public static Pose redAudienceGoalControlPoint = new Pose(23.2418, 23.2023, 0);
    public static Pose redScoringGoalControlPoint = new Pose(23.1965, 125.355, 0);
}
