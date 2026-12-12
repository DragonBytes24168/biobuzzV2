package org.firstinspires.ftc.teamcode.testingopmode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.ShooterVelocityController;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;

@TeleOp(name = "strafe", group = "Test")
public class strafe extends OpMode {
    private DcMotorEx leftFMotor;
    private DcMotorEx rightFMotor;
    private DcMotorEx leftBMotor;
    private DcMotorEx rightBMotor;

    @Override public void init() {
        leftFMotor = hardwareMap.get(DcMotorEx.class, "lf");
        rightFMotor = hardwareMap.get(DcMotorEx.class, "rf");
        leftBMotor = hardwareMap.get(DcMotorEx.class, "lr");
        rightBMotor = hardwareMap.get(DcMotorEx.class, "rr");

        leftFMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBMotor.setDirection(DcMotorSimple.Direction.REVERSE);


    }

    @Override
    public void loop() {
        leftFMotor.setPower(0.6);
        rightFMotor.setPower(-0.6);
        leftBMotor.setPower(-0.6);
        rightBMotor.setPower(0.6);
    }
}
