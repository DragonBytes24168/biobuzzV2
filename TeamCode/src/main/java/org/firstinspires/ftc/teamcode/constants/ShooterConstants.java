package org.firstinspires.ftc.teamcode.constants;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/** Two identical motors, one roller shaft, equal pulley ratios. Re-init after changing hardware fields. */
@Config
public class ShooterConstants {
    // Captured at Main TeleOp init; false preserves the existing 0.65-power launcher.
    public static boolean usePidfInMainTeleOp = true;
    public static boolean useRecoveryBoost = false;
    public static double boostEnterRPM = 430, boostExitRPM = 107, boostPower = 0.9;
    public static double openLoopFullSpeedRPM = 4600;
    // Existing robot names; confirm these still match the rebuilt robot.
    public static String motorName = "launchTop", secondMotorName = "launchBottom";
    public static boolean hardwareConfirmed = true;
    // Placeholder: clockwise in a sketch does not establish the installed motor direction.
    public static DcMotorSimple.Direction motorDirection = DcMotorSimple.Direction.FORWARD;
    public static DcMotorSimple.Direction secondMotorDirection = DcMotorSimple.Direction.REVERSE;
    public static double ratedMotorRPM = 6000; // Nameplate information, NOT a command or tuned limit.
    public static double ticksPerMotorRevolution = 28; // Confirm exact encoder specification.
    // Equal-size pulleys give nominal 1:1 for both TPU95A belt drives.
    public static double rollerRevolutionsPerMotorRevolution = 1;
    public static double maxMotorRPM = 6000, maxRollerRPM = 6000; // Tested operating limits.
    // User-specified VEX wheel: nominal unloaded diameter, 3 inches = 76.2 mm.
    // Geometry affects surface-speed telemetry, not the motor encoder conversion.
    public static double rollerDiameterMm = 76.2;
    public static int rollerDurometerShoreA = 30; // Material record, not a PIDF coefficient.
    public static double targetRollerRPM = 2700;
    // Each motor retains its own captured SDK baseline. Override applies identical gains
    // to the two identical motors. Both always receive the same shaft-speed target.
    public static boolean overridePIDF = true;
    public static double p = 30, i = 0, d = 0, f = 15.3;
    // Starting values requiring robot testing.
    public static double toleranceFraction = 0.05, stabilizationMs = 200;
    // Optional legacy feeder adapter; not attached by Main TeleOp in this repository.
    public static String feederName = "feeder";
    public static double feederPower = -0.90;
    public static boolean feedingEnabled = false;
    public static double feedPulseMs = 0, feedTimeoutMs = 0;
    public static double recoveryTimeoutMs = 60000, spinupTimeoutMs = 60000;
}
