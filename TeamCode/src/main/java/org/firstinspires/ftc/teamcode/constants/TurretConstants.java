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
    public static double MIN_ANGLE = -90;
    public static double MAX_ANGLE = 90;

    public static double GOAL_Y; // need to figure out
    public static double GOAL_X; // need to figure out


    //TODO: tune with ftc dash
    public static double kP = 0.01;
    public static double kI = 0;
    public static double kD; // 0-0.002 (0)
    public static double kS = 0.07;
    public static double kV; // 0.001-0.008 (1 ÷ (turret top speed in degrees/sec at full power)
    public static double MAX_POWER = 0.3;
    public static double TOLERANCE_DEG = 2;
    public static double MAX_SPEED_DEG_PER_S = 15; //basically max speed tolerance

}
