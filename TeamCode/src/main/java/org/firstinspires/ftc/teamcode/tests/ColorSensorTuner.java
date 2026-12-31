package org.firstinspires.ftc.teamcode.tests;

import android.graphics.Color;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Config
@TeleOp(name = "ColorSensorTuner")
public class ColorSensorTuner extends OpMode {
    public static float gain = 2;
    NormalizedColorSensor color;
    float[] hsv = new float[3];

    public void init() {
        telemetry = FtcDashboard.getInstance().getTelemetry();
        color = hardwareMap.get(NormalizedColorSensor.class, "colorSensor");
    }

    public void loop() {
        color.setGain(gain);
        Color.colorToHSV(color.getNormalizedColors().toColor(), hsv);
        double cm = ((DistanceSensor) color).getDistance(DistanceUnit.CM);

        telemetry.addData("hue", hsv[0]);
        telemetry.addData("saturation", hsv[1]);
        telemetry.addData("distance cm", cm);
        telemetry.update();
    }
}