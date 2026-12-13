package org.firstinspires.ftc.teamcode.util;

public class Lerp {
    public double lerp(double min, double max, double in) {
        return min + in * (max - in);
    }
}
