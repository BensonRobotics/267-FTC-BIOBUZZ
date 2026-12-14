package org.firstinspires.ftc.teamcode.turret;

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
public class TurretSystemConfig {
    /**
     * Maximum distance the robot will be from the cluster. Measured in inches. Used for interpolating between the hoodMax, hoodMin, minSpeed, and maxSpeed variables.
     */
    public static double maxDistance;

    /**
     * The maximum rotation of the axon servos
     */
    public static double axonRotLimit = 350;
    public static Pose redScoringHivePose = new Pose(57.5, 82.5);
    public static Pose redAudienceHivePose = new Pose(57.5, 57.5);
    public static Pose blueScoringHivePose = new Pose(84, 84);
    public static Pose blueAudienceHivePose = new Pose(84, 59);

    //============= Nectar turret variables =============
    /**
     * Maximum nectar turret hood angle (furthest point from the cluster). Value ranges from 0-1
     */
    public static double nectarHoodMax;
    /**
     * Minimum nectar turret hood angle (closest point to the cluster). Value ranges from 0-1
     */
    public static double nectarHoodMin;

    /**
     * Minimum nectar launcher velocity (closest point to the cluster). Measured in Ticks Per Second
     */
    public static double nectarLauncherMinSpeed;
    /**
     * Maximum nectar launcher velocity (furthest point from the cluster). Measured in Ticks Per Second
     */
    public static double nectarLauncherMaxSpeed;

    //Between 0 and 1
    /**
     * Maximum rotation for the nectar turret servo (To avoid tangling cables). Value ranges from 0-1
     */
    public static double nectarMaxTurretRot;
    /**
     * Minimum rotation for the nectar turret servo (To avoid tangling cables). Value ranges from 0-1
     */
    public static double nectarMinTurretRot;

    /**
     * The gear ratio for the nectar turret (1:x)
     */
    public static double nectarTurretGearRatio = 1;

    /**
     * The nectar turret's offset from the center of the robot (used for aiming)
     */
    public static Pose nectarTurretOffsetFromBot;


    //============= Pollen turret variables =============
    /**
     * Maximum pollen turret hood angle (furthest point from the cluster). Value ranges from 0-1
     */
    public static double pollenHoodMax;
    /**
     * Minimum pollen turret hood angle (closest point to the cluster). Value ranges from 0-1
     */
    public static double pollenHoodMin;

    /**
     * Minimum pollen launcher velocity (closest point to the cluster). Measured in Ticks Per Second
     */
    public static double pollenLauncherMinSpeed;
    /**
     * Maximum pollen launcher velocity (furthest point from the cluster). Measured in Ticks Per Second
     */
    public static double pollenLauncherMaxSpeed;

    //Between 0 and 1
    /**
     * Maximum rotation for the pollen turret servo (To avoid tangling cables). Value ranges from 0-1
     */
    public static double pollenMaxTurretRot;
    /**
     * Minimum rotation for the pollen turret servo (To avoid tangling cables). Value ranges from 0-1
     */
    public static double pollenMinTurretRot;

    /**
     * The gear ratio for the pollen turret (1:x)
     */
    public static double pollenTurretGearRatio = 1;

    /**
     * The pollen turret's offset from the center of the robot (used for aiming)
     */
    public static Pose pollenTurretOffsetFromBot;

    // Configure Gson to include static fields (only exclude transient fields)
    private static final Gson gson = new GsonBuilder()
            .excludeFieldsWithModifiers(Modifier.TRANSIENT)
            .setPrettyPrinting()
            .create();

    /**
     * Save the turret system config. Useful for storing tuning values.
     */
    public static void SaveConfig() {
        String json = gson.toJson(null, TurretSystemConfig.class);

        File file = AppUtil.getInstance().getSettingsFile("robot_constants.json");
        ReadWriteFile.writeFile(file, json);
    }

    /**
     * Load the turret system config. This should be done at the start of the program.
     */
    public static void LoadConfig() {
        File file = AppUtil.getInstance().getSettingsFile("robot_constants.json");
        if (!file.exists()) return;

        String json = ReadWriteFile.readFile(file);
        gson.fromJson(json, TurretSystemConfig.class);
    }
}
