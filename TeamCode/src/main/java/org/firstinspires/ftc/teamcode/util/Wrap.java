package org.firstinspires.ftc.teamcode.util;

public class Wrap {
    public static double wrap(double value, double max) {
        return ((value % max) + max) % max;
    }
}
