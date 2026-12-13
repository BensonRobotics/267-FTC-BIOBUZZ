package org.firstinspires.ftc.teamcode.turret;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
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
