package org.firstinspires.ftc.teamcode.Auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public abstract class BaseAuto extends OpMode {

    protected Follower follower;
    protected DcMotor intake;
    protected DcMotor intake2;
    protected DcMotorEx shooter1;
    protected DcMotorEx shooter2;
    protected Servo ballholder;
    protected Servo rightsideofflower;
    protected Servo leftflowerjohnegbert;
    protected VoltageSensor voltageSensor;

    // Ballholder servo positions (0.765 = OPEN for shooting, 0.975 = CLOSED for intake/holding)
    public static double BALLHOLDER_SHOOT = 0.765;  // OPEN feed gate
    public static double BALLHOLDER_INTAKE = 0.975; // CLOSED hold gate

    // Shooter PID state (High response gains to eliminate ball friction slowdown across 4 consecutive shots)
    protected double targetVelocity = 0;
    private final double kF = 0.35 / 800.0;
    private final double kP = 0.0090; // High P-gain: Instantly boosts power on ball contact
    private final double kI = 0.0012; // High I-gain: Maintains torque across 4 consecutive balls
    private final double kD = 0.00025; // High D-gain: Senses deceleration edge instantly
    private double integralError = 0;
    private static final double MAX_INTEGRAL_ERROR = 1200.0;
    private double lastError = 0;
    private double lastTargetVelocity = 0;
    private long lastTime = System.nanoTime();

    // Timer helper
    private long stateTimer = 0;

    /**
     * Call this in your subclass init() to setup hardware and starting pose.
     */
    protected void initAuto(Pose startPose) {
        Scheduler.reset();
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
            // Optional if intake2 isn't configured in all hardware maps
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
            setFlowerIntakeUp();
        } catch (Exception e) {
            // Optional flower servos if not configured
        }

        setBallHolderShoot(); // Start OPEN (0.765)

        follower.setPose(startPose);
        follower.update();
    }

    /**
     * Call this at the start of loop() in subclasses to update follower, scheduler, & flywheel PID.
     */
    protected void updateAuto() {
        follower.update();
        Scheduler.execute();

        // Update flywheel power via PID using dual encoder averaging for smooth, noise-filtered velocity feedback
        if (targetVelocity > 0) {
            if (targetVelocity != lastTargetVelocity) {
                lastError = 0;
                integralError = 0;
                lastTime = System.nanoTime();
                lastTargetVelocity = targetVelocity;
            }
            double measuredVelocity = (shooter1.getVelocity() + shooter2.getVelocity()) / 2.0;
            double shooterPower = computeFlywheelPower(targetVelocity, measuredVelocity);
            shooter1.setPower(shooterPower);
            shooter2.setPower(shooterPower);
        } else {
            lastError = 0;
            integralError = 0;
            lastTargetVelocity = 0;
            lastTime = System.nanoTime();
            shooter1.setPower(0);
            shooter2.setPower(0);
        }
    }

    // --- Helper Controls ---
    protected void setShooterTargetVelocity(double velocity) {
        this.targetVelocity = velocity;
    }

    protected boolean isShooterReady(double minVelocity) {
        double avgVelocity = (shooter1.getVelocity() + shooter2.getVelocity()) / 2.0;
        return avgVelocity >= minVelocity;
    }

    protected boolean isShooterReady() {
        return isShooterReady(700);
    }

    protected void setBallHolderShoot() {
        ballholder.setPosition(BALLHOLDER_SHOOT);
    }

    protected void setBallHolderIntake() {
        ballholder.setPosition(BALLHOLDER_INTAKE);
    }

    protected void setBallHolderPosition(double pos) {
        ballholder.setPosition(pos);
    }

    protected void setFlowerIntakeUp() {
        if (rightsideofflower != null) rightsideofflower.setPosition(0);
        if (leftflowerjohnegbert != null) leftflowerjohnegbert.setPosition(1);
    }

    protected void setFlowerIntakeDown() {
        if (rightsideofflower != null) rightsideofflower.setPosition(0.9);
        if (leftflowerjohnegbert != null) leftflowerjohnegbert.setPosition(0.1);
    }

    protected void setIntakePower(double power) {
        if (intake != null) intake.setPower(power);
        if (intake2 != null) intake2.setPower(power);
    }

    protected void startTimer() {
        stateTimer = System.currentTimeMillis();
    }

    protected boolean hasTimeElapsed(long durationMs) {
        return System.currentTimeMillis() - stateTimer >= durationMs;
    }

    protected boolean isRobotBusy() {
        return follower.isBusy();
    }

    // Flywheel PID Calculation with battery compensation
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
    public void stop() {
        shooter1.setPower(0);
        shooter2.setPower(0);
        if (intake != null) intake.setPower(0);
        if (intake2 != null) intake2.setPower(0);
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}
