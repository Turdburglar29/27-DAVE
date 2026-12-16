package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Blue1Player")
public class Blue1Player extends OpMode {
    public static DcMotor intake;
    public static DcMotor intake2;
    private Follower follower;
    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private Servo ballholder;
    private Servo rightsideofflower;
    private Servo leftflowerjohnegbert;
    private VoltageSensor voltageSensor;

    // Shooter PID (Tuned gains for fast speed recovery & multi-ball speed holding across 4 consecutive shots)
    private boolean shooterReady = false;
    private final double kF = 0.35 / 800.0;
    private final double kP = 0.0090;  // High P-gain to inject power immediately on ball contact
    private final double kI = 0.0012;  // High I-gain to hold target RPM across 4 consecutive balls
    private final double kD = 0.00025; // High D-gain to sense deceleration edge instantly
    private double integralError = 0;
    private static final double MAX_INTEGRAL_ERROR = 1200.0;
    private double lastError = 0;
    private double lastTargetVelocity = 0;
    private long lastTime = System.nanoTime();

    // Ball holder opening & closing delays
    private long ballHolderOpenStartTime = 0;
    private boolean ballHolderWasOpen = false;
    private static final long BALL_HOLDER_OPEN_DELAY_MS = 250; // 250ms delay for servo to reach 0.975 before intake powers

    // Left Bumper Intake Delays:
    private long leftBumperPressTime = 0;
    private long leftBumperReleaseTime = 0;
    private boolean leftBumperWasPressed = false;
    private boolean leftBumperTimerActive = false;
    private static final long LEFT_BUMPER_ON_DELAY_MS = 200;  // 200ms delay after pressing left_bumper before intake powers ON
    private static final long LEFT_BUMPER_OFF_DELAY_MS = 250; // 250ms delay after releasing left_bumper while motor loses inertia

    private void setIntakePower(double power) {
        if (intake != null) intake.setPower(power);
        if (intake2 != null) intake2.setPower(power);
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        try {
            voltageSensor = hardwareMap.voltageSensor.iterator().next();
        } catch (Exception e) {
            // Optional voltage sensor fallback
        }

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        try {
            intake2 = hardwareMap.get(DcMotor.class, "intake2");
            intake2.setDirection(DcMotorSimple.Direction.REVERSE);
        } catch (Exception e) {
            // Optional intake2 if not configured
        }

        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter1.setDirection(DcMotorSimple.Direction.FORWARD);

        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter2.setDirection(DcMotorSimple.Direction.FORWARD);

        ballholder = hardwareMap.get(Servo.class, "ballholder");
        try {
            rightsideofflower = hardwareMap.get(Servo.class, "rightsideofflower");
            rightsideofflower.setDirection(Servo.Direction.REVERSE);
            leftflowerjohnegbert = hardwareMap.get(Servo.class, "leftflowerjohnegbert");
            leftflowerjohnegbert.setDirection(Servo.Direction.REVERSE);
        } catch (Exception e) {
            // Optional flower servos
        }

        telemetry.update();
    }

    @Override
    public void start() {
        if (rightsideofflower != null) rightsideofflower.setPosition(0);
        if (leftflowerjohnegbert != null) leftflowerjohnegbert.setPosition(1);
        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();
    }

    // PID Flywheel power calculation with battery compensation & dual encoder averaging
    private double computeFlywheelPower(double targetVel, double measuredVel) {
        long now = System.nanoTime();
        double dt = (now - lastTime) / 1e9;
        double error = targetVel - measuredVel;

        integralError = Math.max(-MAX_INTEGRAL_ERROR,
                Math.min(MAX_INTEGRAL_ERROR, integralError + error * dt));

        double derivative = (error - lastError) / Math.max(dt, 0.001);

        double voltageScale = 1.0;
        if (voltageSensor != null) {
            double voltage = voltageSensor.getVoltage();
            if (voltage > 8.0) {
                voltageScale = 12.0 / voltage;
            }
        }

        double feedForwardPower = (kF * targetVel) * voltageScale;
        double pidPower = (kP * error) + (kI * integralError) + (kD * derivative);

        double totalPower = feedForwardPower + pidPower;

        lastError = error;
        lastTime = now;
        return Math.max(-1.0, Math.min(1.0, totalPower));
    }

    @Override
    public void loop() {
        DrivePowers powers = ManualDrive.fieldCentric(
                gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );
        ManualDrive.driveOrHold(follower, powers);

        // Outtake
        if (gamepad1.right_bumper) {
            setIntakePower(-1);
        }

        // Flower intake bar
        if (gamepad1.dpad_down) {
            if (rightsideofflower != null) rightsideofflower.setPosition(0.9);
            if (leftflowerjohnegbert != null) leftflowerjohnegbert.setPosition(0.1);
        } else {
            if (rightsideofflower != null) rightsideofflower.setPosition(0);
            if (leftflowerjohnegbert != null) leftflowerjohnegbert.setPosition(1);
        }

        // Track left bumper press/release state for intake delays
        boolean isLeftBumperPressed = gamepad1.left_bumper;
        if (isLeftBumperPressed) {
            if (!leftBumperWasPressed) {
                leftBumperPressTime = System.currentTimeMillis();
                leftBumperWasPressed = true;
            }
            leftBumperReleaseTime = System.currentTimeMillis();
            leftBumperTimerActive = true;
        }

        boolean isLeftBumperActive = isLeftBumperPressed || (leftBumperTimerActive && (System.currentTimeMillis() - leftBumperReleaseTime < LEFT_BUMPER_OFF_DELAY_MS));

        // Shooting request (moves ballholder to 0.975 OPEN position so balls feed into flywheel)
        boolean isShootRequested = gamepad1.triangle || gamepad1.cross || gamepad1.circle || gamepad1.square;

        if (isShootRequested) {
            ballholder.setPosition(0.975); // 0.975 OPEN position for shooting
            if (!ballHolderWasOpen) {
                ballHolderOpenStartTime = System.currentTimeMillis();
                ballHolderWasOpen = true;
            }
        } else {
            ballholder.setPosition(0.765); // 0.765 CLOSED position for intaking/holding
            ballHolderWasOpen = false;
        }

        // Velocity Set
        double targetVelocity = 0;
        if (gamepad1.square) {
            targetVelocity = 590; // Preset speed 1
        } else if (gamepad1.cross) {
            targetVelocity = 575; // Preset speed 2
        } else if (gamepad1.circle) {
            targetVelocity = 570; // Preset speed 3
        }

        // PID Set Shooter Speed
        if (targetVelocity > 0) {
            if (targetVelocity != lastTargetVelocity) {
                lastError = 0;
                integralError = 0;
                lastTime = System.nanoTime();
                lastTargetVelocity = targetVelocity;
                shooterReady = false;
            }
            // Dual Encoder Averaging: Reduces velocity signal noise by ~30%
            double measuredVelocity = (shooter1.getVelocity() + shooter2.getVelocity()) / 2.0;
            double shooterPower = computeFlywheelPower(targetVelocity, measuredVelocity);
            shooter1.setPower(shooterPower);
            shooter2.setPower(shooterPower);

            // Speed recovery latch: Requires velocity >= (targetVelocity - 10) RPM before feeding next ball
            shooterReady = measuredVelocity >= (targetVelocity - 10);

            // Power intake when flywheel is ready AND servo has had 250ms to open to 0.975
            if (shooterReady && (System.currentTimeMillis() - ballHolderOpenStartTime >= BALL_HOLDER_OPEN_DELAY_MS)) {
                setIntakePower(1.0);
            } else {
                setIntakePower(0.0);
            }
        } else {
            lastError = 0;
            integralError = 0;
            lastTargetVelocity = 0;
            lastTime = System.nanoTime();
            shooterReady = false;
            shooter1.setPower(0);
            shooter2.setPower(0);
            if (!gamepad1.right_bumper && !isLeftBumperActive) {
                setIntakePower(0);
            }
        }

        // Give manual left_bumper intake and right_bumper outtake commands priority over shooter-ready feeding.
        if (isLeftBumperActive) {
            if (isLeftBumperPressed && (System.currentTimeMillis() - leftBumperPressTime >= LEFT_BUMPER_ON_DELAY_MS)) {
                setIntakePower(1.0);
            } else {
                setIntakePower(0.0);
            }
        } else if (gamepad1.right_bumper) {
            setIntakePower(-1.0);
        } else if (targetVelocity == 0 || !shooterReady) {
            setIntakePower(0.0);
        }

        // Relocalize button
        if (gamepad1.optionsWasPressed()) {
            Pose cornerPose = new Pose(10.5, 10.5, Math.toRadians(270));
            follower.setPose(cornerPose);
        }

        follower.update();

        double avgVel = (shooter1.getVelocity() + shooter2.getVelocity()) / 2.0;
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Avg Shooter Velocity", avgVel);
        telemetry.addData("Shooter 1 Velocity", shooter1.getVelocity());
        telemetry.addData("Shooter 2 Velocity", shooter2.getVelocity());
        telemetry.addData("Target Velocity", targetVelocity);
        if (ballholder != null) {
            telemetry.addData("Ball Holder Position", ballholder.getPosition());
        }
        if (voltageSensor != null) {
            telemetry.addData("Battery Voltage", voltageSensor.getVoltage());
        }
        telemetry.update();
    }
}
