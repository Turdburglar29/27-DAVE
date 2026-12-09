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
import org.firstinspires.ftc.teamcode.TurretController;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "BluePID")
public class BluePID extends OpMode {
    public static DcMotor intake;
    public static DcMotor intake2;
    private Follower follower;
    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private Servo ballholder;
    private Servo rightsideofflower;
    private Servo leftflowerjohnegbert;
    private VoltageSensor voltageSensor;

//shooter PID (tuned gains for fast recovery & battery compensation)
    private boolean shooterReady = false;
    private double kF = 0.34 / 800.0; // (first number percent power) / (velocity set)
    private double kP = 0.0018;  // Active P-gain for fast speed recovery when balls feed
    private double kI = 0.0001;  // Active I-gain for battery & steady-state compensation
    private double kD = 0.00005; // Active D-gain to prevent overshoot
    private double integralError = 0;
    private static final double MAX_INTEGRAL_ERROR = 500.0;
    private double lastError = 0;
    private double lastTargetVelocity = 0;
    private long lastTime = System.nanoTime();

//auto turn PID
    private double headingKp = 1.5;

//ball holder delay
    private long ballHolderReleaseTime = 0;
    private boolean ballHolderTimerActive = false;
    private static final long BALL_HOLDER_DELAY_MS = 400;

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
        rightsideofflower = hardwareMap.get(Servo.class, "rightsideofflower");
        leftflowerjohnegbert = hardwareMap.get(Servo.class, "leftflowerjohnegbert");
        telemetry.update();
    }
    @Override
    public void start() {
        rightsideofflower.setPosition(0);
        leftflowerjohnegbert.setPosition(1);
        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();
    }

//PID Flywheel power Math with battery compensation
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
        double turn = -gamepad2.right_stick_x;
//auto aim right
        if (gamepad1.dpad_right) {
            double targetHeading = Math.toRadians(270);
            double error = targetHeading - follower.pose().heading();
            while (error > Math.PI) {
                error -= 2.0 * Math.PI;
            }
            while (error < -Math.PI) {
                error += 2.0 * Math.PI;
            }
            turn = error * headingKp;
        }
//auto aim left add correct x/y for blue side targets
        if (gamepad1.dpad_left) {
            double targetHeading = Math.toRadians(90);
            double error = targetHeading - follower.pose().heading();
            while (error > Math.PI) {
                error -= 2.0 * Math.PI;
            }
            while (error < -Math.PI) {
                error += 2.0 * Math.PI;
            }
            turn = error * headingKp;
        }
//joystick Driving
        DrivePowers powers = ManualDrive.fieldCentric(
                gamepad2.left_stick_y,
                gamepad2.left_stick_x,
                turn,
                follower.pose().heading()
        );
//auto hold position if not moving
        ManualDrive.driveOrHold(follower, powers);
//Outtake
        if (gamepad1.right_bumper) {
            setIntakePower(-1);
        }
//flower intake bar
        if (gamepad1.dpad_down) {
            rightsideofflower.setPosition(0.9); //high
            leftflowerjohnegbert.setPosition(0.1); //low
        }else {
            rightsideofflower.setPosition(0); //high
            leftflowerjohnegbert.setPosition(1); //low
        }
//Ball holder moves to feed position while triangle or left bumper is held.
        if (gamepad1.triangle || gamepad1.left_bumper) {
            ballholder.setPosition(.1);
            ballHolderReleaseTime = System.currentTimeMillis();
            ballHolderTimerActive = true;
        } else if (ballHolderTimerActive &&
                System.currentTimeMillis() - ballHolderReleaseTime < BALL_HOLDER_DELAY_MS) {
            ballholder.setPosition(.1);
        } else {
            ballholder.setPosition(.6);
            ballHolderTimerActive = false;
        }
//Velocity Set
        double targetVelocity = 0; //resets velocity input
        if (gamepad1.square) {
            targetVelocity = 610; // Farthest position reduced by 20 RPM (from 620 to 600)
        }
        else if (gamepad1.cross) {
            targetVelocity = 590;
        }
        else if (gamepad1.circle) {
            targetVelocity = 580;
        }
//PID Set Shooter Speed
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
//Shooter check (±15 RPM tight tolerance)
            shooterReady = measuredVelocity >= targetVelocity - 20 && measuredVelocity <= targetVelocity + 20;
            if (shooterReady) {
                setIntakePower(1);
            } else {
                setIntakePower(0);
            }
        } else {
            lastError = 0;
            integralError = 0;
            lastTargetVelocity = 0;
            lastTime = System.nanoTime();
            shooter1.setPower(0);
            shooter2.setPower(0);
            if (!gamepad1.right_bumper && !gamepad1.left_bumper) {
                setIntakePower(0);
            }
        }
        // Give manual intake and outtake commands priority over shooter-ready feeding.
        if (gamepad1.left_bumper) {
            setIntakePower(1);
        } else if (gamepad1.right_bumper) {
            setIntakePower(-1);
        } else if (targetVelocity == 0 || !shooterReady) {
            setIntakePower(0);
        }
//Manual X & Y reset
        if (gamepad1.optionsWasPressed()) {
            Pose cornerPose = new Pose(10.5, 10.5, Math.toRadians(270));
            follower.setPose(cornerPose);
        }
        follower.update();
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Velocity", shooter1.getVelocity());
        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addData("Shooter Power", shooter1.getPower());
        if (voltageSensor != null) {
            telemetry.addData("Battery Voltage", voltageSensor.getVoltage());
        }
        telemetry.update();
    }
}
