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

@TeleOp(name = "TwoWheelDrag", group = "Test")
public class TwoWheelDrag extends OpMode {
    private DcMotorEx leftMotor;
    private DcMotorEx rightMotor;

    @Override public void init() {
        leftMotor = hardwareMap.get(DcMotorEx.class, "lf");
        rightMotor = hardwareMap.get(DcMotorEx.class, "rf");

        leftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

    }

    @Override
    public void loop() {
        leftMotor.setPower(0.6);
        rightMotor.setPower(0.6);
    }
}
