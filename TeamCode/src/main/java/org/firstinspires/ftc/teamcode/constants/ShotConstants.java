package org.firstinspires.ftc.teamcode.constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class ShotConstants {
    public static double SPEED_LOW = 0.95;
    public static double SPEED_HIGH = 1.05;
    public static double STABLE_S = 0.10;
    public static double GATE_OPEN_S = 0.45;
    public static double GATE_CLOSED_S = 0.25;
    public static boolean PREFEED = true;
    public static boolean ALWAYS_SHOOT = true;
    public static double VOLLEY_RAMP_RPM_PER_S = 0;
    public static double VOLLEY_RAMP_MAX_RPM = 300;

    public static boolean AUTO_RPM = false;
    public static double DIST_1 = 24, RPM_1 = 2600;
    public static double DIST_2 = 48, RPM_2 = 2890;
    public static double DIST_3 = 72, RPM_3 = 3200;
    public static double DIST_4 = 96, RPM_4 = 3500;

    public static double rpmForDistance(double d) {
        double[] dist = {DIST_1, DIST_2, DIST_3, DIST_4};
        double[] rpm = {RPM_1, RPM_2, RPM_3, RPM_4};
        if (d <= dist[0]) return rpm[0];
        for (int i = 1; i < dist.length; i++) {
            if (d <= dist[i]) {
                double t = (d - dist[i - 1]) / (dist[i] - dist[i - 1]);
                return rpm[i - 1] + t * (rpm[i] - rpm[i - 1]);
            }
        }
        return rpm[rpm.length - 1];
    }
}
