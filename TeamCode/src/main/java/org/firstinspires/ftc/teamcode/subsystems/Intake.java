package org.firstinspires.ftc.teamcode.subsystems;

import android.graphics.Color;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;

public class Intake {

    private static final double INTAKE_POWER = 1.0;
    private static final double OUTTAKE_POWER = 0.90;
    private final float[] hsv = new float[3];

    private final DcMotorEx motor;
    private NormalizedColorSensor colorSensor;
    private double lastHue = 0, lastSat = 0, lastValue = 0, lastDist = 0;
    private boolean lastFull = false;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(
                DcMotorEx.class,
                "intake"
        );

        try {
            colorSensor = hardwareMap.get(NormalizedColorSensor.class, "color");
            colorSensor.setGain((float) RobotConstants.GAIN);
        } catch (RuntimeException e) {
            colorSensor = null;
        }

        motor.setDirection(
                DcMotorSimple.Direction.REVERSE
        );

        motor.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        motor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        motor.setPower(0);

    }

    public boolean hasColorSensor() {
        return colorSensor != null;
    }

    public boolean isYellow() {
        if (colorSensor == null) return false;
        NormalizedRGBA c = colorSensor.getNormalizedColors();
        Color.colorToHSV(c.toColor(), hsv);
        double hue = hsv[0];
        double sat = hsv[1];
        double dist = ((DistanceSensor) colorSensor).getDistance(DistanceUnit.CM);

        lastHue = hue;
        lastSat = sat;
        lastValue = hsv[2];
        lastDist = dist;
        lastFull = dist < RobotConstants.BALL_DIST
                && sat > RobotConstants.SAT
                && hue > RobotConstants.HUE_MIN
                && hue < RobotConstants.HUE_MAX;
        return lastFull;
    }

    public boolean isFull() {
        return lastFull;
    }

    public void addColorTelemetry(Telemetry telemetry) {
        if (colorSensor == null) {
            telemetry.addLine("Color sensor: NOT FOUND (check config name \"color\")");
            return;
        }
        telemetry.addData("Ball detected (robot full)", lastFull);
        telemetry.addData("Hue", "%.1f  (need %.0f - %.0f)", lastHue, RobotConstants.HUE_MIN, RobotConstants.HUE_MAX);
        telemetry.addData("Saturation", "%.3f  (need > %.2f)", lastSat, RobotConstants.SAT);
        telemetry.addData("Value", "%.3f", lastValue);
        telemetry.addData("Distance cm", "%.2f  (need < %.1f)", lastDist, RobotConstants.BALL_DIST);
    }

    public void setOn(boolean on, boolean shooting) {
        boolean robotFull = isYellow();
        if (shooting || (on && !robotFull)) {
            motor.setPower(INTAKE_POWER);
        } else {
            motor.setPower(0);
        }
    }

    public void setOn(boolean on) {
        setOn(on, false);
    }

    public void reverse() {
        motor.setPower(-OUTTAKE_POWER);
    }

    public void stop() {
        motor.setPower(0);
    }
}
