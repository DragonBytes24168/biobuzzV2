package org.firstinspires.ftc.teamcode.testingopmode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Servo Finder", group = "Test")
public class ServoFinder extends OpMode {
    String[] names = {"gate", "leftServo", "rightServo"};
    Servo[] servos = new Servo[3];
    int current = 0;
    double pos = 0.5;

    @Override public void init() {
        for (int i = 0; i < 3; i++) servos[i] = hardwareMap.get(Servo.class, names[i]);
    }

    @Override public void loop() {
        if (gamepad1.xWasPressed()) { current = (current + 1) % 3; pos = 0.5; }
        if (gamepad1.dpadUpWasPressed()) pos += 0.05;
        if (gamepad1.dpadDownWasPressed()) pos -= 0.05;
        if (gamepad1.rightBumperWasPressed()) pos += 0.01;
        if (gamepad1.leftBumperWasPressed()) pos -= 0.01;
        pos = Math.max(0, Math.min(1, pos));
        servos[current].setPosition(pos);

        telemetry.addData("Servo (X to switch)", names[current]);
        telemetry.addData("Position", "%.2f", pos);
        telemetry.update();
    }
}