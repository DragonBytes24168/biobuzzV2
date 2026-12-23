package org.firstinspires.ftc.teamcode.opmode.auto;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@Config
@Autonomous(name = "Angle Auto (no odometry)")
public class AngleAuto extends LinearOpMode {

    public static double MOVE1_ANGLE_DEG = -45;
    public static double MOVE1_POWER = 0.4;
    public static double MOVE1_TIME_S = 1.0;

    public static double MOVE2_ANGLE_DEG = 0;
    public static double MOVE2_POWER = 0.0;
    public static double MOVE2_TIME_S = 0.0;

    public static double HOLD_HEADING_DEG = 0;
    public static double HEADING_KP = 0.02;
    public static double STRAFE_FIX = 1.1;

    private DcMotor lf, rf, lr, rr;
    private IMU imu;
    private Turret turret;

    @Override
    public void runOpMode() {
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        imu.resetYaw();

        lf = hardwareMap.get(DcMotor.class, "lf");
        rf = hardwareMap.get(DcMotor.class, "rf");
        lr = hardwareMap.get(DcMotor.class, "lr");
        rr = hardwareMap.get(DcMotor.class, "rr");
        lf.setDirection(DcMotorSimple.Direction.REVERSE);
        lr.setDirection(DcMotorSimple.Direction.REVERSE);
        rf.setDirection(DcMotorSimple.Direction.FORWARD);
        rr.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotor m : new DcMotor[]{lf, rf, lr, rr}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setPower(0);
        }

        turret = new Turret(hardwareMap, true);
        turret.setTargetAngle(0);

        telemetry.addLine("Robot facing straight ahead, turret straight. Press PLAY.");
        telemetry.addData("Move 1", "%.0f deg, power %.2f, %.2f s", MOVE1_ANGLE_DEG, MOVE1_POWER, MOVE1_TIME_S);
        telemetry.addData("Move 2", "%.0f deg, power %.2f, %.2f s", MOVE2_ANGLE_DEG, MOVE2_POWER, MOVE2_TIME_S);
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        move(MOVE1_ANGLE_DEG, MOVE1_POWER, MOVE1_TIME_S);
        move(MOVE2_ANGLE_DEG, MOVE2_POWER, MOVE2_TIME_S);
        drive(0, 0, 0);

        while (opModeIsActive()) {
            turret.update();
            idle();
        }
        turret.stop();
    }

    private void move(double angleDeg, double power, double timeS) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < timeS) {
            double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            double direction = Math.toRadians(angleDeg - heading);
            double forward = Math.cos(direction) * power;
            double strafe = -Math.sin(direction) * power * STRAFE_FIX;
            double error = AngleUnit.normalizeDegrees(HOLD_HEADING_DEG - heading);
            double turn = -error * HEADING_KP;
            drive(forward, strafe, turn);
            turret.update();
            telemetry.addData("Heading", "%.1f deg", heading);
            telemetry.addData("Time", "%.2f / %.2f s", timer.seconds(), timeS);
            telemetry.update();
        }
        drive(0, 0, 0);
    }

    private void drive(double forward, double strafe, double turn) {
        double denom = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1);
        lf.setPower((forward + strafe + turn) / denom);
        lr.setPower((forward - strafe + turn) / denom);
        rf.setPower((forward - strafe - turn) / denom);
        rr.setPower((forward + strafe - turn) / denom);
    }
}
