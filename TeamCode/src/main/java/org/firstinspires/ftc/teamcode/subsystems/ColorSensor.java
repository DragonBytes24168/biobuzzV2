package org.firstinspires.ftc.teamcode.subsystems;

import android.graphics.Color;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class ColorSensor {
    // TODO: measure and fill in
    private static final double HUE_MIN = 85;
    private static final double HUE_MAX = 105;
    private static final double SAT_MIN = 0.6;
    private static final double DIST_CM = 2.8;
    private static final double FULL_SECONDS = 0.5;

    private final NormalizedColorSensor sensor;
    private final float[] hsv = new float[3];
    private final ElapsedTime yellowTimer = new ElapsedTime();
    private final ElapsedTime gapTimer = new ElapsedTime();

    public ColorSensor(HardwareMap hardwareMap) {
        sensor = hardwareMap.get(NormalizedColorSensor.class, "colorSensor");
        sensor.setGain(2);
    }

    public boolean yellowDetected() {
        Color.colorToHSV(sensor.getNormalizedColors().toColor(), hsv);
        double cm = ((DistanceSensor) sensor).getDistance(DistanceUnit.CM);
        return hsv[0] >= HUE_MIN && hsv[0] <= HUE_MAX
                && hsv[1] >= SAT_MIN
                && cm <= DIST_CM;
    }

    //full = yellow stays for FULL_SECONDS (gaps under 0.2 s are ignored)
    public boolean isFull() {
        if (yellowDetected()) gapTimer.reset();
        if (gapTimer.seconds() > 0.2) yellowTimer.reset();
        return yellowTimer.seconds() > FULL_SECONDS;
    }
}