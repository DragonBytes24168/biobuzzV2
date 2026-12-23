package org.firstinspires.ftc.teamcode.opmode.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;

import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.constants.ShotConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.constants.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Ramp;
import org.firstinspires.ftc.teamcode.subsystems.ShooterVelocityController;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@TeleOp(name = "Main TeleOp")
public class MainTeleOp extends OpMode {

    private static final double DEADZONE = 0.08;
    private static final double NORMAL_MOVE_SPEED = 1.00;
    private static final double NORMAL_TURN_SPEED = 0.80;
    private static final double SLOW_MOVE_SPEED = 0.30;
    private static final double SLOW_TURN_SPEED = 0.30;
    private static final double TURRET_FAST_DEG_PER_S = 120;
    private static final double TURRET_SLOW_DEG_PER_S = 20;
    private static final double TURRET_STICK_SIGN = -1;
    private static final double[] SHOT_RPM_OFFSET = {100, 0, 0, 0};
    private static final double VOLLEY_RESET_S = 1.0;
    private static final double RAMP_STEP = 0.025;
    private static final double RPM_STEP = 50;

    private DcMotor lf, rf, lr, rr;
    private Intake intake;
    private Feeder feed;
    private ShooterVelocityController launcher;
    private Gate gate;
    private Ramp ramp;
    private Turret turret;
    private boolean turretKeptZero;

    private boolean intakeOn = true;
    private boolean launcherOn = true;
    private double rampPos = 0.0;
    private boolean turretEnabled = true;
    private boolean gateWasOpen = false;
    private boolean autoAim = false;
    private double aimTrim = 0;
    private double rpmAdjust = 0;
    private ThreeWheelLocalizer localizer;
    private int shotCount = 0;
    private double lastLaunchHeldAt = 0;
    private boolean volleyActive = false;
    private double volleyStartedAt = 0;
    private double gateOpenedAt = 0;
    private double gateClosedAt = 0;
    private boolean wasInWindow = false;
    private double inWindowSince = 0;
    private IMU imu;
    private boolean previousOptions = false;

    private double lastTime;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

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

        intake = new Intake(hardwareMap);
        feed = new Feeder(hardwareMap);
        launcher = new ShooterVelocityController(hardwareMap);
        gate = new Gate(hardwareMap);
        ramp = new Ramp(hardwareMap);
        turretKeptZero = Turret.zeroed;
        turret = new Turret(hardwareMap, !turretKeptZero);

        localizer = new ThreeWheelLocalizer(hardwareMap, Constants.localizerConfig);
    }

    @Override
    public void init_loop() {
        if (gamepad1.b || gamepad2.b) TurretConstants.RED_ALLIANCE = true;
        if (gamepad1.x) TurretConstants.RED_ALLIANCE = false;
        telemetry.addLine(turretKeptZero ? "Turret: using zero from auto" : "Turret zeroed now: must point straight ahead at INIT.");
        telemetry.addData("ALLIANCE", TurretConstants.RED_ALLIANCE ? "RED" : "BLUE");
        if (gamepad1.y || gamepad2.y) autoAim = true;
        if (gamepad1.a || gamepad2.a) autoAim = false;
        telemetry.addLine("Press B = RED, X = BLUE (either controller)");
        telemetry.addData("TURRET MODE", autoAim ? "AUTO AIM" : "MANUAL");
        telemetry.addLine("Press Y = AUTO AIM, A = MANUAL (either controller)");
        telemetry.update();
    }

    @Override
    public void start() {
        gate.setGate(true);
        ramp.setPosition(rampPos);
        turret.setTargetAngle(0);
        TurretConstants.HIVE_TIPPED = false;
        localizer.setPose(new Pose(TurretConstants.startX(), TurretConstants.startY(),
                Math.toRadians(TurretConstants.START_HEADING_DEG)));
        intake.setOn(intakeOn, false);
        launcher.setLauncher(launcherOn);
        gamepad1.aWasPressed(); gamepad1.bWasPressed(); gamepad1.xWasPressed(); gamepad1.yWasPressed();
        gamepad2.aWasPressed(); gamepad2.bWasPressed(); gamepad2.yWasPressed();
        aimTrim = 0;
        lastTime = getRuntime();
    }

    @Override
    public void loop() {
        double now = getRuntime();
        double dt = now - lastTime;
        lastTime = now;

        double forward = applyDeadzone(-gamepad1.right_stick_y);
        double strafe = applyDeadzone(gamepad1.right_stick_x);
        double turn = applyDeadzone(gamepad1.left_stick_x);

        boolean slowMode = gamepad1.left_trigger > 0.30;
        double moveSpeed = slowMode ? SLOW_MOVE_SPEED : NORMAL_MOVE_SPEED;
        double turnSpeed = slowMode ? SLOW_TURN_SPEED : NORMAL_TURN_SPEED;

        if (gamepad1.options && !previousOptions) imu.resetYaw();
        previousOptions = gamepad1.options;
        double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double fieldStrafe = strafe * Math.cos(-heading) - forward * Math.sin(-heading);
        double fieldForward = strafe * Math.sin(-heading) + forward * Math.cos(-heading);
        boolean shootingBrake = gamepad2.right_trigger > 0.30;
        if (shootingBrake) drive(0, 0, 0);
        else drive(fieldForward * moveSpeed, fieldStrafe * moveSpeed * 1.1, turn * turnSpeed);

        if (gamepad1.dpadDownWasPressed()) intakeOn = !intakeOn;
        if (gamepad1.dpadUpWasPressed()) {
            if (!launcher.getFault().isEmpty()) {
                launcher.stop();
                launcher = new ShooterVelocityController(hardwareMap);
                launcherOn = true;
            } else {
                launcherOn = !launcherOn;
            }
        }

        boolean allOff = gamepad1.dpad_right;
        if (allOff) {
            intakeOn = false;
            launcherOn = false;
        }

        boolean outtakeRequested = gamepad1.left_bumper && !allOff;
        boolean launchHeld = gamepad2.right_trigger > 0.30 && !allOff && !outtakeRequested;

        localizer.update();
        if (gamepad2.xWasPressed()) {
            if (TurretConstants.RED_ALLIANCE) {
                localizer.setPose(new Pose(TurretConstants.RED_BOARD_SIDE_X, TurretConstants.RED_BOARD_SIDE_Y,
                        Math.toRadians(TurretConstants.RED_BOARD_SIDE_HEADING_DEG)));
            } else {
                localizer.setPose(new Pose(TurretConstants.BLUE_BOARD_SIDE_X, TurretConstants.BLUE_BOARD_SIDE_Y,
                        Math.toRadians(TurretConstants.BLUE_BOARD_SIDE_HEADING_DEG)));
            }
            gamepad2.rumble(300);
        }
        if (gamepad2.leftBumperWasPressed()) TurretConstants.HIVE_TIPPED = !TurretConstants.HIVE_TIPPED;
        if (gamepad2.bWasPressed()) autoAim = !autoAim;

        double fastStick = TURRET_STICK_SIGN * gamepad2.left_stick_x;
        double slowStick = TURRET_STICK_SIGN * gamepad2.right_stick_x;
        boolean zeroTurret = gamepad2.yWasPressed();
        double trimChange = 0;
        if (Math.abs(fastStick) > 0.1) trimChange += fastStick * TURRET_FAST_DEG_PER_S * dt;
        if (Math.abs(slowStick) > 0.1) trimChange += slowStick * TURRET_SLOW_DEG_PER_S * dt;

        if (autoAim) {
            aimTrim += trimChange;
            if (zeroTurret) aimTrim = 0;
            turret.aimAt(localizer.pose());
            turret.setTargetAngle(turret.getTargetAngle() + aimTrim);
        } else {
            turret.setTargetAngle(turret.getTargetAngle() + trimChange);
            if (zeroTurret) turret.setTargetAngle(0);
        }

        if (turretEnabled) turret.update();
        else turret.stop();

        if (launchHeld) lastLaunchHeldAt = now;
        if (now - lastLaunchHeldAt > VOLLEY_RESET_S) {
            shotCount = 0;
            volleyActive = false;
        }
        if (launchHeld && !volleyActive) {
            volleyActive = true;
            volleyStartedAt = now;
        }
        double volleyRamp = volleyActive
                ? Math.min(ShotConstants.VOLLEY_RAMP_MAX_RPM, ShotConstants.VOLLEY_RAMP_RPM_PER_S * (now - volleyStartedAt))
                : 0;
        double boostRpm = SHOT_RPM_OFFSET[Math.min(shotCount, SHOT_RPM_OFFSET.length - 1)] + volleyRamp;
        Pose pose = localizer.pose();
        double goalDistance = Math.hypot(TurretConstants.goalX() - pose.x(), TurretConstants.goalY() - pose.y());
        boolean autoShot = autoAim && ShotConstants.AUTO_RPM;
        double baseRpm = autoShot ? ShotConstants.rpmForDistance(goalDistance) : ShooterConstants.targetRollerRPM;
        if (gamepad2.dpadRightWasPressed()) rpmAdjust += RPM_STEP;
        if (gamepad2.dpadLeftWasPressed())  rpmAdjust -= RPM_STEP;
        launcher.setRollerRPM(baseRpm + rpmAdjust + boostRpm);

        launcher.setLauncher(launcherOn);
        boolean pidfChanged = false;
        if (gamepad1.yWasPressed()) { ShooterConstants.f += 0.1; pidfChanged = true; }
        if (gamepad1.aWasPressed()) { ShooterConstants.f = Math.max(0, ShooterConstants.f - 0.1); pidfChanged = true; }
        if (gamepad1.bWasPressed()) { ShooterConstants.p += 0.5; pidfChanged = true; }
        if (gamepad1.xWasPressed()) { ShooterConstants.p = Math.max(0, ShooterConstants.p - 0.5); pidfChanged = true; }
        if (pidfChanged) launcher.applyPIDF();
        launcher.update();

        double avgRpm = (launcher.getActualRollerRPM()
                + launcher.getSecondMotorRPM() * ShooterConstants.rollerRevolutionsPerMotorRevolution) / 2.0;
        double shotTarget = launcher.getTargetRollerRPM();
        boolean inWindow = launcher.isLauncherOn() && launcher.getFault().isEmpty()
                && avgRpm >= shotTarget * ShotConstants.SPEED_LOW
                && avgRpm <= shotTarget * ShotConstants.SPEED_HIGH;
        if (inWindow && !wasInWindow) inWindowSince = now;
        wasInWindow = inWindow;
        boolean atSpeed = inWindow && now - inWindowSince >= ShotConstants.STABLE_S;
        boolean aimReady = !autoAim || !turretEnabled || turret.atTarget();

        boolean gateOpen = launchHeld;
        if (gateOpen && !gateWasOpen) gateOpenedAt = now;
        if (!gateOpen && gateWasOpen) {
            gateClosedAt = now;
            shotCount++;
        }
        gateWasOpen = gateOpen;
        gate.setGate(!gateOpen);

        if (outtakeRequested) {
            intakeOn = false;
            feed.reverse();
            intake.reverse();
        } else {
            intake.setOn(intakeOn, gateOpen);
            feed.roll(gateOpen || (launchHeld && ShotConstants.PREFEED));
        }

        if (gamepad2.dpadUpWasPressed())   rampPos -= RAMP_STEP;
        if (gamepad2.dpadDownWasPressed()) rampPos += RAMP_STEP;
        if (gamepad2.aWasPressed())        rampPos = (rampPos < 0.5) ? 1.0 : 0.0;
        rampPos = Math.max(0, Math.min(1, rampPos));
        ramp.setPosition(rampPos);


        double targetRpm = launcher.getTargetRollerRPM();
        double rpm = launcher.getActualRollerRPM();
        double rpmPercent = targetRpm > 0 ? rpm / targetRpm * 100 : 0;
        double battery = launcher.getBatteryVoltage();
        String shooter;
        if (!launcher.getFault().isEmpty()) shooter = "FAULT - press dpad up to restart";
        else if (!launcher.isLauncherOn()) shooter = "OFF (dpad up)";
        else if (atSpeed && !aimReady) shooter = "AT SPEED - turret aiming";
        else if (atSpeed) shooter = "AT SPEED - SHOOT";
        else if (rpmPercent > ShotConstants.SPEED_HIGH * 100) shooter = String.format("too fast %.0f%% - slowing", rpmPercent);
        else shooter = String.format("spinning up %.0f%%", rpmPercent);

        String intakeStatus;
        if (outtakeRequested) intakeStatus = "OUTTAKE";
        else if (!intakeOn && !gateOpen) intakeStatus = "off (dpad down)";
        else if (intake.isFull() && !gateOpen) intakeStatus = "STOPPED - ROBOT FULL";
        else intakeStatus = "ON";

        boolean turretAtLimit = turret.getTargetAngle() >= TurretConstants.MAX_ANGLE
                || turret.getTargetAngle() <= TurretConstants.MIN_ANGLE;

        telemetry.addLine("===== DRIVER =====");
        telemetry.addData("SHOOTER", shooter);
        telemetry.addData("Launcher P / F", "%.1f / %.2f (gp1 B/X = P +/-, Y/A = F +/-)", ShooterConstants.p, ShooterConstants.f);
        telemetry.addData("Launcher RPM", "%.0f / %.0f (%.0f%%)", rpm, targetRpm, rpmPercent);
        telemetry.addData("Gate", gateOpen ? "OPEN" : "closed");
        telemetry.addData("Next shot # / RPM offset", "%d / %+.0f", shotCount + 1, boostRpm);
        telemetry.addData("Intake", intakeStatus);
        telemetry.addData("Ball at sensor", intake.isFull() ? "YES" : "no");
        telemetry.addData("Battery", "%.1f V%s", battery, battery < 12.0 ? "  LOW - swap soon" : "");
        telemetry.addData("Slow mode", slowMode ? "ON" : "off");
        if (shootingBrake) telemetry.addLine("DRIVE LOCKED - operator is shooting");
        telemetry.addData("Heading", "%.0f deg (options = reset)", Math.toDegrees(heading));
        telemetry.addLine("===== OPERATOR =====");
        telemetry.addData("Alliance / HIVE", "%s / %s (LB to flip)", TurretConstants.RED_ALLIANCE ? "RED" : "BLUE",
                TurretConstants.HIVE_TIPPED ? "TIPPED" : "UP");
        telemetry.addData("Launch speed adjust", "%+.0f rpm (dpad right up, dpad left down)", rpmAdjust);
        telemetry.addData("Shot mode", autoAim ? (autoShot ? "AUTO aim + AUTO rpm (B)" : "AUTO aim, manual rpm (B)") : "MANUAL (B for auto)");
        if (autoAim) telemetry.addData("Aim trim", "%+.1f deg (sticks adjust, Y = 0)", aimTrim);
        telemetry.addData("Distance to HIVE", "%.0f in -> %.0f rpm", goalDistance, ShotConstants.rpmForDistance(goalDistance));
        telemetry.addLine("Gamepad2 X = reset position (robot at board side spot)");
        telemetry.addData("Robot pose", "x %.1f  y %.1f  h %.0f", localizer.pose().x(), localizer.pose().y(),
                Math.toDegrees(localizer.pose().heading()));
        telemetry.addData("Turret", turretEnabled ? (turret.atTarget() ? "ON - on target" : "ON - moving") : "OFF");
        telemetry.addData("Turret angle", "%.1f -> %.1f deg%s", turret.getAngle(), turret.getTargetAngle(), turretAtLimit ? "  AT LIMIT" : "");
        telemetry.addData("Ramp position", "%.2f  (0 = up, 1 = down; dpad up/down)", rampPos);
        telemetry.addLine("===== DEBUG =====");
        telemetry.addData("Loop time", "%.0f ms", dt * 1000);
        telemetry.addData("Launcher state", launcher.getState());
        if (!launcher.getFault().isEmpty()) telemetry.addData("Fault reason", launcher.getFault());
        if (!Double.isNaN(launcher.getRecoveryMs()))
            telemetry.addData("Last recovery after shot", "%.0f ms", launcher.getRecoveryMs());
        intake.addColorTelemetry(telemetry);
        telemetry.update();
    }

    private void drive(double forward, double strafe, double turn) {
        double denom = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1);
        lf.setPower((forward + strafe + turn) / denom);
        lr.setPower((forward - strafe + turn) / denom);
        rf.setPower((forward - strafe - turn) / denom);
        rr.setPower((forward + strafe - turn) / denom);
    }

    private double applyDeadzone(double value) {
        if (Math.abs(value) <= DEADZONE) return 0.0;
        return Math.copySign((Math.abs(value) - DEADZONE) / (1.0 - DEADZONE), value);
    }

    @Override
    public void stop() {
        try {
            if (lf != null) drive(0, 0, 0);
        } finally {
            try {
                if (intake != null) intake.stop();
                if (feed != null) feed.stop();
                if (turret != null) turret.stop();
            } finally {
                if (launcher != null) launcher.stop();
            }
        }
    }
}
