package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class FlowerRamp {
    public Servo rightServo, leftServo;

    public FlowerRamp(HardwareMap hardwareMap) {
        rightServo = hardwareMap.get(Servo.class, "rightRamp");
        leftServo = hardwareMap.get(Servo.class, "leftRamp");
    }
    public void setPosition(double position) {
        position = Math.max(0, Math.min(1, position));
        leftServo.setPosition(position);
        rightServo.setPosition(1 - position);
    }
}