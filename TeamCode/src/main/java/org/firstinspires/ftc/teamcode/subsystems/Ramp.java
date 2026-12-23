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
    public void setPosition(double position){
        position = Math.max(0, Math.min(1, position));
        leftServo.setPosition(position);
        rightServo.setPosition(1 - position);
    }
    public void setRamp(boolean down){
        if(down){ leftServo.setPosition(1.0); rightServo.setPosition(0);}
        else{ leftServo.setPosition(0); rightServo.setPosition(1.0);}
    }
}
