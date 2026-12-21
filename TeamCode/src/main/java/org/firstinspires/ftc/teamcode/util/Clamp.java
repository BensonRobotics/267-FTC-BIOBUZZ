package org.firstinspires.ftc.teamcode.util;

public class Clamp {
    public static double clamp(double min, double max, double in) {
        return Math.max(min, Math.min(max, in));
    }
}
