package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Ramp {
    public Servo rightServo;
    public Servo leftServo;
    public Ramp(HardwareMap hardwareMap){
        rightServo = hardwareMap.get(Servo.class, "rightServo");
        leftServo = hardwareMap.get(Servo.class, "leftServo");
    }
    public void setRamp(boolean down){
        if(down){ leftServo.setPosition(1.0); rightServo.setPosition(1.0);}
        else{ rightServo.setPosition(0); leftServo.setPosition(0);}
    }
}
