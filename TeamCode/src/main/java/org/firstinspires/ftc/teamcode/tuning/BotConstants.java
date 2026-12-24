package org.firstinspires.ftc.teamcode.tuning;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.util.Ball;


/**
 * The configuration (tuning values) for the turret system.
 */
public class BotConstants {
    //============= Drive motor name variables =============
    public static String frontLeftDrive = "fl_motor";
    public static String frontRightDrive = "fr_motor";
    public static String rearLeftDrive = "rl_motor";
    public static String rearRightDrive = "rr_motor";

    //============= Misc motor name variables =============
    public static String intake = "intake_motor";
    public static String feed = "feed_motor";

    //============= Turret motor name variables =============
    public static String pollenFlywheel = "pollen_turret_flywheel";
    public static String pollenHood = "pollen_turret_hood";
    public static String pollenDrive = "pollen_turret_servo";
    public static String pollenDriveFB = "pollen_turret_position";

    public static String nectarFlywheel = "nectar_turret_flywheel";
    public static String nectarHood = "nectar_turret_hood";
    public static String nectarDrive = "nectar_turret_servo";
    public static String nectarDriveFB = "nectar_turret_position";

    //============= Misc =============
    public static double feedSpeed = -1;

    //============= Target variables =============
    /**
     * The field pose of the red scoring-side hive
     */
    public static Pose redScoringHivePose = new Pose(57.5, 82.5);
    /**
     * The field pose of the red audience-side hive
     */
    public static Pose redAudienceHivePose = new Pose(57.5, 57.5);
    /**
     * The field pose of the blue scoring-side hive
     */
    public static Pose blueScoringHivePose = new Pose(84, 84);
    /**
     * The field pose of the blue audience-side hive
     */
    public static Pose blueAudienceHivePose = new Pose(84, 59);

    //============= Camera config variables =============
    /**
     * The exposure of the arducam turret camera. Adjust at comp.
     */
    public static int cameraExposureMs = 6;
    /**
     * The gain of the arducam turret camera. Adjust at comp.
     */
    public static int cameraGain = 50;


    //============= Camera nudge mode variables =============
    /**
     * The amount of time (in ms) before the last camera data frame is considered "expired"
     */
    public static double camDataExpiryTime = 500;
    /**
     * The amount the error (bearing) from the camera affects the odometry calculated target
     */
    public static double cameraErrorInfluence = 0.3;

    //============= Turret Calc variables =============
    public static double wheelDiameter = 0.072;
    public static double maxAttackAngle = Math.PI / 4;
    public static double minAttackAngle = -(Math.PI / 4);
    public static double pConstant = 0.15;
    public static double snapBack = 9.8;
    public static double flywheelPPR = 28;
    public static double turretHeightFromGround = 0.43;

    //============= Generic turret variables =============
    public static double launchDrivePositionTolerance = 6;
    public static Ball turretType = Ball.Both;
    /**
     * The maximum rotation of the axon servos
     */
    public static double axonRotLimit = 350;

    //============= Launcher fallback variables =============
    /**
     * Maximum distance the robot will be from the cluster. Measured in inches. Used for interpolating between the hoodMax, hoodMin, minSpeed, and maxSpeed variables in launcher fallback.
     */
    public static double maxDistance = 100;


    //============= Nectar turret variables =============
    /**
     * Maximum nectar turret hood angle. Value ranges from 0-1
     */
    public static double nectarHoodMax;
    /**
     * Minimum nectar turret hood angle. Value ranges from 0-1
     */
    public static double nectarHoodMin;
    /**
     * The angle of the hood (in degrees) at the maximum hood spot
     */
    public static double nectarHoodMaxAngleDeg;
    /**
     * The angle of the hood (in degrees) at the minimum hood spot
     */
    public static double nectarHoodMinAngleDeg;
    /**
     * Maximum rotation for the nectar turret servo (To avoid tangling cables). Value ranges from 0-1
     */
    public static double nectarMaxTurretRot;
    /**
     * Minimum rotation for the nectar turret servo (To avoid tangling cables). Value ranges from 0-1
     */
    public static double nectarMinTurretRot;
    /**
     * The nectar turret's offset from the center of the robot (used for aiming)
     */
    public static Pose nectarTurretOffsetFromBot;
    /**
     * The voltage feedback of the nectar Axon servo when its commanded position is 0
     */
    public static double nectarTurretAxonZeroPositionVoltage;
    /**
     * The voltage feedback of the nectar Axon servo when its commanded position is 1
     */
    public static double nectarTurretAxonOnePositionVoltage;

    //============= Pollen turret variables =============

    /**
     * Maximum pollen turret hood angle (furthest point from the cluster). Value ranges from 0-1
     */
    public static double pollenHoodMax = 0;
    /**
     * Minimum pollen turret hood angle (closest point to the cluster). Value ranges from 0-1
     */
    public static double pollenHoodMin = 0.3;
    /**
     * The angle of the hood (in degrees) at the maximum hood spot
     */
    public static double pollenHoodMaxAngleDeg = 85;
    /**
     * The angle of the hood (in degrees) at the minimum hood spot
     */
    public static double pollenHoodMinAngleDeg = 25;
    /**
     * Maximum rotation for the pollen turret servo (To avoid tangling cables). Value ranges from 0-1
     */
    public static double pollenMaxTurretRot = 0.75;
    /**
     * Minimum rotation for the pollen turret servo (To avoid tangling cables). Value ranges from 0-1
     */
    public static double pollenMinTurretRot = 0;
    /**
     * The pollen turret's offset from the center of the robot (used for aiming)
     */
    public static Pose pollenTurretOffsetFromBot = new Pose(0,0,0);
    /**
     * The voltage feedback of the pollen Axon servo when its commanded position is 0
     */
    public static double pollenTurretAxonZeroPositionVoltage = 0.220;
    /**
     * The voltage feedback of the pollen Axon servo when its commanded position is 1
     */
    public static double pollenTurretAxonOnePositionVoltage = 3.02;

}
