package org.firstinspires.ftc.teamcode.Auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public abstract class BaseAuto extends OpMode {

    protected Follower follower;
    protected DcMotor intake;
    protected DcMotorEx shooter1;
    protected DcMotorEx shooter2;
    protected Servo ballholder;
    protected Servo rightsideofflower;
    protected Servo leftflowerjohnegbert;

    // Ballholder servo positions (0.6 = UP for shooting, 0.1 = DOWN for intake/hold)
    public static final double BALLHOLDER_SHOOT = 0.6; // UP
    public static final double BALLHOLDER_INTAKE = 0.1; // DOWN

    // Shooter PID state (matching BluePID)
    protected double targetVelocity = 0;
    private final double kF = 0.34 / 800.0;
    private final double kP = 0.0000;
    private final double kI = 0.0;
    private final double kD = 0.00000;
    private double integralError = 0;
    private static final double MAX_INTEGRAL_ERROR = 1000.0;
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

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter1.setDirection(DcMotorSimple.Direction.FORWARD);

        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter2.setDirection(DcMotorSimple.Direction.FORWARD);

        ballholder = hardwareMap.get(Servo.class, "ballholder");
        try {
            rightsideofflower = hardwareMap.get(Servo.class, "rightsideofflower");
            leftflowerjohnegbert = hardwareMap.get(Servo.class, "leftflowerjohnegbert");
            setFlowerIntakeNormal();
        } catch (Exception e) {
            // Optional flower servos if not configured
        }

        setBallHolderShoot(); // Start UP (0.6)

        follower.setPose(startPose);
        follower.update();
    }

    /**
     * Call this at the start of loop() in subclasses to update follower, scheduler, & flywheel PID.
     */
    protected void updateAuto() {
        follower.update();
        Scheduler.execute();

        // Update flywheel power via PID for both shooter motors
        if (targetVelocity > 0) {
            if (targetVelocity != lastTargetVelocity) {
                lastError = 0;
                integralError = 0;
                lastTime = System.nanoTime();
                lastTargetVelocity = targetVelocity;
            }
            double measuredVelocity = shooter1.getVelocity();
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

    protected boolean isShooterReady(double minVelocity, double maxVelocity) {
        double currentVel = shooter1.getVelocity();
        return currentVel >= minVelocity && currentVel <= maxVelocity;
    }

    protected boolean isShooterReady() {
        return isShooterReady(720, 760);
    }

    protected void setBallHolderShoot() {
        ballholder.setPosition(BALLHOLDER_SHOOT); // 0.6 (UP)
    }

    protected void setBallHolderIntake() {
        ballholder.setPosition(BALLHOLDER_INTAKE); // 0.1 (DOWN)
    }

    protected void setFlowerIntakeNormal() {
        if (rightsideofflower != null) rightsideofflower.setPosition(0);
        if (leftflowerjohnegbert != null) leftflowerjohnegbert.setPosition(1);
    }

    protected void setFlowerIntakeActive() {
        if (rightsideofflower != null) rightsideofflower.setPosition(0.9);
        if (leftflowerjohnegbert != null) leftflowerjohnegbert.setPosition(0.1);
    }

    protected void setIntakePower(double power) {
        intake.setPower(power);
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

    // Flywheel PID Calculation (matching BluePID)
    private double computeFlywheelPower(double targetVel, double measuredVel) {
        long now = System.nanoTime();
        double dt = (now - lastTime) / 1e9;
        double error = targetVel - measuredVel;
        integralError = Math.max(-MAX_INTEGRAL_ERROR,
                Math.min(MAX_INTEGRAL_ERROR, integralError + error * dt));
        double derivative = (error - lastError) / Math.max(dt, 0.001);
        double power = (kF * targetVel) + (kP * error)
                + (kI * integralError) + (kD * derivative);
        lastError = error;
        lastTime = now;
        return Math.max(-1.0, Math.min(1.0, power));
    }

    @Override
    public void stop() {
        shooter1.setPower(0);
        shooter2.setPower(0);
        intake.setPower(0);
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}
