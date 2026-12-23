package org.firstinspires.ftc.teamcode.constants;
import com.acmerobotics.dashboard.config.Config;
@Config
public class TurretConstants {
    //solid values
    public static double TEST_TARGET = 0;
    public static final double TICKS_PER_MOTOR_REV = 537.7;
    public static final double GEAR_RATIO = 4; // turret:driving
    public static final double MANUAL_SPEED_DEG_PER_S = 60; //stick drive speed
    public static final double TRIM_STEP_DEG = 1; //degree(s) of aiming fix
    public static final boolean USE_VOLTAGE_COMP = true;

    //TODO: physically measure (values now are rough)
    public static double TICKS_PER_TURRET_REV = TICKS_PER_MOTOR_REV * GEAR_RATIO;
    public static double ZERO_OFFSET_DEG = 0; //encoder reading when facing forward
    public static double MIN_ANGLE = -120;
    public static double MAX_ANGLE = 120;

    // HIVE aim points (field inches). "Up" = measured; "tipped" = flipped across y = 72.
    public static boolean RED_ALLIANCE = true;
    public static boolean HIVE_TIPPED = false;
    public static double RED_HIVE_X = 57.78, RED_HIVE_Y = 84.26;
    public static double BLUE_HIVE_X = 84.11, BLUE_HIVE_Y = 53.41;

    // TeleOp start pose = where Path1 Auto ends. CHECK the blue numbers before using auto aim on blue.
    public static double RED_START_X = 9.62, RED_START_Y = 117.95;
    public static double BLUE_START_X = 134.38, BLUE_START_Y = 117.95;
    public static double START_HEADING_DEG = 90;
    public static double RED_BOARD_SIDE_X = 8.83, RED_BOARD_SIDE_Y = 61.94, RED_BOARD_SIDE_HEADING_DEG = 0;
    public static double BLUE_BOARD_SIDE_X = 133.82, BLUE_BOARD_SIDE_Y = 79.04, BLUE_BOARD_SIDE_HEADING_DEG = 180;
    public static double AIM_DIRECTION = 1; // set to -1 if auto aim turns the turret the wrong way

    public static double startX() {
        return RED_ALLIANCE ? RED_START_X : BLUE_START_X;
    }

    public static double startY() {
        return RED_ALLIANCE ? RED_START_Y : BLUE_START_Y;
    }

    public static double goalX() {
        return RED_ALLIANCE ? RED_HIVE_X : BLUE_HIVE_X;
    }

    public static double goalY() {
        double y = RED_ALLIANCE ? RED_HIVE_Y : BLUE_HIVE_Y;
        return HIVE_TIPPED ? 144 - y : y;
    }


    //TODO: tune with ftc dash
    public static double kP = 0.01;
    public static double kI = 0;
    public static double kD; // 0-0.002 (0)
    public static double kS = 0.07;
    public static double kV; // 0.001-0.008 (1 ÷ (turret top speed in degrees/sec at full power)
    public static double MAX_POWER = 0.5;
    public static double TOLERANCE_DEG = 2;
    public static double MAX_SPEED_DEG_PER_S = 15; //basically max speed tolerance

}
