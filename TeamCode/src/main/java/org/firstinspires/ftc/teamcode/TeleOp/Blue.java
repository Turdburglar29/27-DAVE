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

@TeleOp(name = "Blue-1player")
public class Blue extends OpMode {
    public static DcMotor intake;
    public static DcMotor intake2;
    private Follower follower;
    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private Servo ballholder;
    private Servo rightsideofflower;
    private Servo leftflowerjohnegbert;
    private VoltageSensor voltageSensor;

    //shooter PID (tuned gains for fast recovery & multi-ball speed holding)
    private boolean shooterReady = false;
    private double kF = 0.34 / 800.0; // (first number percent power) / (velocity set)
    private double kP = 0.0040;  // Aggressive P-gain to inject power immediately on ball contact
    private double kI = 0.0003;  // Active I-gain to hold target RPM across consecutive balls
    private double kD = 0.00008; // Active D-gain to smooth speed recovery overshoot
    private double integralError = 0;
    private static final double MAX_INTEGRAL_ERROR = 800.0;
    private double lastError = 0;
    private double lastTargetVelocity = 0;
    private long lastTime = System.nanoTime();

    //auto turn PID
    private double headingKp = 1.5;

    //ball holder opening delay
    private long ballHolderOpenStartTime = 0;
    private boolean ballHolderWasOpen = false;
    private static final long BALL_HOLDER_OPEN_DELAY_MS = 250; // 250ms delay for servo to reach 0.765 before intake powers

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
        rightsideofflower.setDirection(Servo.Direction.REVERSE);
        leftflowerjohnegbert = hardwareMap.get(Servo.class, "leftflowerjohnegbert");
        leftflowerjohnegbert.setDirection(Servo.Direction.REVERSE);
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
        double turn = -gamepad1.right_stick_x;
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
                gamepad1.left_stick_y,
                gamepad1.left_stick_x,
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
            rightsideofflower.setPosition(0.85); //down
            leftflowerjohnegbert.setPosition(0.15); //down
        }else {
            rightsideofflower.setPosition(0); //up
            leftflowerjohnegbert.setPosition(1); //up
        }

//Ball holder moves to feed position (0.765 OPEN) while triangle or left bumper is held, otherwise (0.975 CLOSED).
        boolean isShootRequested = gamepad1.triangle || gamepad1.left_bumper;
        if (isShootRequested) {
            ballholder.setPosition(0.765); // 0.765 OPEN for shoot position
            if (!ballHolderWasOpen) {
                ballHolderOpenStartTime = System.currentTimeMillis();
                ballHolderWasOpen = true;
            }
        } else {
            ballholder.setPosition(0.975); // 0.975 CLOSED for intake position
            ballHolderWasOpen = false;
        }

//Velocity Set
        double targetVelocity = 0; //resets velocity input
        if (gamepad1.square) {
            targetVelocity = 590; // Farthest position
        }
        else if (gamepad1.cross) {
            targetVelocity = 575;
        }
        else if (gamepad1.circle) {
            targetVelocity = 570;
        }

//PID Set Shooter Speed
        if (targetVelocity > 0) {
            if (targetVelocity != lastTargetVelocity) {
                lastError = 0;
                integralError = 0;
                lastTime = System.nanoTime();
                lastTargetVelocity = targetVelocity;
                shooterReady = false;
            }
            double measuredVelocity = shooter1.getVelocity();
            double shooterPower = computeFlywheelPower(targetVelocity, measuredVelocity);
            shooter1.setPower(shooterPower);
            shooter2.setPower(shooterPower);

            // Smooth Hysteresis Latch: Starts feeding at (targetVelocity - 15), stays feeding as long as speed >= (targetVelocity - 45).
            // Removes upper bound constraint & micro-stuttering so intake runs continuously at full speed.
            if (!shooterReady) {
                shooterReady = measuredVelocity >= (targetVelocity - 15);
            } else {
                shooterReady = measuredVelocity >= (targetVelocity - 45);
            }

            // Power intake when flywheel is ready AND servo has had 250ms to open to 0.765
            if (shooterReady && (System.currentTimeMillis() - ballHolderOpenStartTime >= BALL_HOLDER_OPEN_DELAY_MS)) {
                setIntakePower(1);
            } else {
                setIntakePower(0);
            }
        } else {
            lastError = 0;
            integralError = 0;
            lastTargetVelocity = 0;
            lastTime = System.nanoTime();
            shooterReady = false;
            shooter1.setPower(0);
            shooter2.setPower(0);
            if (!gamepad1.right_bumper && !gamepad1.left_bumper) {
                setIntakePower(0);
            }
        }

        // Give manual intake and outtake commands priority over shooter-ready feeding.
        if (gamepad1.left_bumper) {
            if (System.currentTimeMillis() - ballHolderOpenStartTime >= BALL_HOLDER_OPEN_DELAY_MS) {
                setIntakePower(1);
            } else {
                setIntakePower(0);
            }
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
        if (ballholder != null) {
            telemetry.addData("Ball Holder Position", ballholder.getPosition());
        }
        telemetry.update();
    }
}
