package org.firstinspires.ftc.teamcode.Tuning;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.lang.reflect.Modifier;


/**
 * The configuration (tuning values) for the turret system.
 */
public class BotConstants {
    /**
     * Maximum distance the robot will be from the cluster. Measured in inches. Used for interpolating between the hoodMax, hoodMin, minSpeed, and maxSpeed variables.
     */
    public static double maxDistance = 100;
    /**
     * The maximum rotation of the axon servos
     */
    public static double axonRotLimit = 350;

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
