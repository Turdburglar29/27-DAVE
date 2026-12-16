package org.firstinspires.ftc.teamcode.Auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous
public class garden3shoot extends BaseAuto {

    public enum State {
        DRIVE_PATH1,
        SHOT1_WAIT_SPEED,
        SHOT1_FEEDING,
        DRIVE_PATH2,
        INTAKE_PATH2,
        DRIVE_PATH3,
        SHOT2_WAIT_SPEED,
        SHOT2_FEEDING,
        DRIVE_FLOWER_PATH_4_5_6,
        INTAKE_FLOWER_DWELL,
        DRIVE_PATH7,
        SHOT3_WAIT_SPEED,
        SHOT3_FEEDING,
        DRIVE_PATH8_TO_11,
        PARK,
        DONE
    }

    private State state = State.DRIVE_PATH1;
    private final PoseFactory p = PoseFactory.degrees();

    // Flywheel Speeds
    public static double FIRST_SHOT_VELOCITY = 575;
    public static double FIRST_SHOT_MIN_READY = 575;

    public static double SECOND_SHOT_VELOCITY = 575;
    public static double SECOND_SHOT_MIN_READY = 575;

    public static double THIRD_SHOT_VELOCITY = 575;
    public static double THIRD_SHOT_MIN_READY = 575;

    // Ballholder Servo Positions (0.765 = OPEN/Shoot, 0.975 = CLOSED/Intake)
    public static double BALLHOLDER_SHOOT_POS = 0.765; // OPEN feed gate
    public static double BALLHOLDER_INTAKE_POS = 0.975; // CLOSED hold gate

    // Servo Opening Delay & Dwell Times (in milliseconds)
    public static long BALLHOLDER_OPEN_DELAY_MS = 250;
    public static long INTAKE_DWELL_MS = 1500; // Collection time at end of garden pass & flower pass

    // Field Poses
    private final Pose start = p.of(62.507, 6.3101, 270);
    private final Pose point1 = p.of(57.156, 21.4677, 270);
    private final Pose path2Start = p.of(57.156, 21.4677, 270);
    private final Pose path2 = p.of(6.3196, 7.7538, 270);
    private final Pose path2Control1 = p.of(0, 17.6097, 0);
    private final Pose point3Start = p.of(6.3196, 7.7538, 270);
    private final Pose point3 = p.of(57.2432, 21.3255, 270);
    private final Pose point4Start = p.of(57.2432, 21.3255, 270);
    private final Pose point4 = p.of(13.0299, 47.8507, 180);
    private final Pose point4Control1 = p.of(25.6834, 51.4068, 0);
    private final Pose point5 = p.of(23.3014, 47.8827, 180);
    private final Pose point6 = p.of(12.7737, 47.8162, 180);
    private final Pose point7Start = p.of(12.7737, 47.8162, 180);
    private final Pose point7 = p.of(58.1764, 121.0938, 90);
    private final Pose point7Control1 = p.of(23.1556, 92.2611, 0);
    private final Pose point8Start = p.of(58.1764, 121.0938, 90);
    private final Pose point8 = p.of(46.7766, 124.3527, 90);
    private final Pose point8Control1 = p.of(44.0469, 92.7212, 0);
    private final Pose point9Start = p.of(46.7766, 124.3527, 90);
    private final Pose point9 = p.of(46.6757, 118.8343, 90);
    private final Pose point10Start = p.of(46.6757, 118.8343, 90);
    private final Pose point10 = p.of(46.7606, 124.4726, 90);
    private final Pose point11Start = p.of(46.7606, 124.4726, 90);
    private final Pose point11 = p.of(8.2806, 93.1242, 0);

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.curve(path2Start, path2Control1, path2).linear(path2Start, path2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).constant(point6);
    }

    public Path path7() {
        return Paths.curve(point7Start, point7Control1, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.curve(point8Start, point8Control1, point8).linear(point8Start, point8);
    }

    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }

    public Path path10() {
        return Paths.line(point10Start, point10).linear(point10Start, point10);
    }

    public Path path11() {
        return Paths.line(point11Start, point11).linear(point11Start, point11);
    }

    @Override
    public void init() {
        BALLHOLDER_SHOOT = BALLHOLDER_SHOOT_POS;
        BALLHOLDER_INTAKE = BALLHOLDER_INTAKE_POS;
        initAuto(start);
    }

    @Override
    public void start() {
        setShooterTargetVelocity(FIRST_SHOT_VELOCITY);
        schedule(follow(follower, path1()));
        state = State.DRIVE_PATH1;
    }

    @Override
    public void loop() {
        updateAuto(); // Updates Pedro Pathing & Shooter PID for shooter1 and shooter2

        switch (state) {
            case DRIVE_PATH1:
                if (!isRobotBusy()) {
                    startTimer();
                    state = State.SHOT1_WAIT_SPEED;
                }
                break;

            case SHOT1_WAIT_SPEED:
                // Move gate to OPEN (0.765) immediately
                setBallHolderShoot();
                setIntakePower(0.0); // Keep intake OFF while servo opens

                // Trigger feeding when flywheel reaches target speed AND 250ms servo delay has elapsed
                if ((isShooterReady(FIRST_SHOT_MIN_READY) && hasTimeElapsed(BALLHOLDER_OPEN_DELAY_MS)) || hasTimeElapsed(1500)) {
                    setIntakePower(1.0); // Turn intake ON after servo is fully open
                    startTimer();
                    state = State.SHOT1_FEEDING;
                }
                break;

            case SHOT1_FEEDING:
                setBallHolderShoot(); // Keep gate OPEN (0.765)
                setIntakePower(1.0);  // Feed shot 1

                if (hasTimeElapsed(800)) { // 800ms shot 1 feeding complete
                    setShooterTargetVelocity(0); // Stop flywheel
                    setBallHolderIntake(); // Close gate (0.975)
                    setFlowerIntakeUp();   // Flower bar STAYS UP for garden
                    setIntakePower(0.0);
                    schedule(follow(follower, path2())); // Drive path 2 to garden
                    state = State.DRIVE_PATH2;
                }
                break;

            case DRIVE_PATH2:
                setBallHolderIntake(); // Keep gate CLOSED (0.975) while driving
                setFlowerIntakeUp();   // Flower bar STAYS UP for garden intake!
                setShooterTargetVelocity(0);

                // START INTAKING WHEN PATH 2 IS 50% COMPLETE!
                if (follower.completion() >= 0.50) {
                    setIntakePower(1.0); // Start intake at 50% completion
                } else {
                    setIntakePower(0.0);
                }

                // When path 2 completes, start intaking dwell at end of path 2 (Garden)
                if (!isRobotBusy()) {
                    startTimer();
                    state = State.INTAKE_PATH2;
                }
                break;

            case INTAKE_PATH2:
                // GARDEN INTAKE: Flower bar STAYS UP, main intake motor ON (1.0)
                setFlowerIntakeUp();   // Flower intake bar STAYS UP in the garden!
                setIntakePower(1.0);   // Main intake motor ON
                setBallHolderIntake(); // Gate CLOSED (0.975)

                if (hasTimeElapsed(INTAKE_DWELL_MS)) { // 1.5s intake dwell at end of path 2
                    setFlowerIntakeUp();
                    setIntakePower(0.0);
                    setShooterTargetVelocity(SECOND_SHOT_VELOCITY); // Start flywheel early for shot 2
                    schedule(follow(follower, path3())); // Drive path 3 return
                    state = State.DRIVE_PATH3;
                }
                break;

            case DRIVE_PATH3:
                setBallHolderIntake(); // Gate CLOSED (0.975) while driving back
                setFlowerIntakeUp();
                setIntakePower(0.0);
                setShooterTargetVelocity(SECOND_SHOT_VELOCITY); // Keep flywheel spinning UP

                // When path 3 completes, shoot 2nd shot at end of path 3!
                if (!isRobotBusy()) {
                    setBallHolderShoot(); // Open gate to OPEN (0.765)
                    startTimer();
                    state = State.SHOT2_WAIT_SPEED;
                }
                break;

            case SHOT2_WAIT_SPEED:
                setBallHolderShoot(); // Keep gate OPEN (0.765)
                setIntakePower(0.0);

                if ((isShooterReady(SECOND_SHOT_MIN_READY) && hasTimeElapsed(BALLHOLDER_OPEN_DELAY_MS)) || hasTimeElapsed(1500)) {
                    setIntakePower(1.0); // Power intake after servo is open
                    startTimer();
                    state = State.SHOT2_FEEDING;
                }
                break;

            case SHOT2_FEEDING:
                setBallHolderShoot(); // Keep gate OPEN (0.765)
                setIntakePower(1.0);  // Feed shot 2

                if (hasTimeElapsed(800)) { // 800ms shot 2 feeding complete
                    setShooterTargetVelocity(0);
                    setBallHolderIntake(); // Close gate (0.975)
                    setFlowerIntakeUp();
                    setIntakePower(0.0);
                    // Schedule path 4, 5, and 6 sequentially for flower intaking back and forth
                    schedule(sequential(follow(follower, path4()), follow(follower, path5()), follow(follower, path6())));
                    state = State.DRIVE_FLOWER_PATH_4_5_6;
                }
                break;

            case DRIVE_FLOWER_PATH_4_5_6:
                setBallHolderIntake(); // Keep gate CLOSED (0.975) while driving
                setShooterTargetVelocity(0);

                // LOWER FLOWER INTAKE BAR & START INTAKE WHEN PATH 4 IS 50% COMPLETE!
                if (follower.currentPath() == path4()) {
                    if (follower.completion() >= 0.50) {
                        setFlowerIntakeDown(); // Lower flower bar
                        setIntakePower(1.0);   // Intake ON
                    } else {
                        setFlowerIntakeUp();   // Flower bar UP during first 50% of path 4
                        setIntakePower(0.0);
                    }
                } else {
                    // During back-and-forth flower paths 5 and 6: Keep flower bar DOWN and intake ON!
                    setFlowerIntakeDown(); // Lower flower bar
                    setIntakePower(1.0);   // Intake ON
                }

                // When path 4, 5, and 6 complete, continue dwell at flower
                if (!isRobotBusy()) {
                    startTimer();
                    state = State.INTAKE_FLOWER_DWELL;
                }
                break;

            case INTAKE_FLOWER_DWELL:
                // FLOWER INTAKE DWELL: Keep flower bar lowered & intake ON (1.0)
                setFlowerIntakeDown(); // Lower flower bar
                setIntakePower(1.0);   // Intake ON
                setBallHolderIntake(); // Gate CLOSED (0.975)

                if (hasTimeElapsed(INTAKE_DWELL_MS)) { // 1.5s intake dwell at flower
                    setFlowerIntakeUp(); // Raise flower bar UP BEFORE starting path 7!
                    setIntakePower(0.0);
                    setShooterTargetVelocity(THIRD_SHOT_VELOCITY); // Start flywheel early for shot 3
                    schedule(follow(follower, path7())); // Drive path 7 return to 3rd shot
                    state = State.DRIVE_PATH7;
                }
                break;

            case DRIVE_PATH7:
                setBallHolderIntake(); // Gate CLOSED (0.975) while driving back
                setFlowerIntakeUp();   // Explicitly keep flower bar UP on path 7!
                setIntakePower(0.0);
                setShooterTargetVelocity(THIRD_SHOT_VELOCITY); // Keep flywheel spinning UP

                // When path 7 completes, shoot 3rd shot at end of path 7!
                if (!isRobotBusy()) {
                    setBallHolderShoot(); // Open gate to OPEN (0.765)
                    startTimer();
                    state = State.SHOT3_WAIT_SPEED;
                }
                break;

            case SHOT3_WAIT_SPEED:
                setBallHolderShoot(); // Keep gate OPEN (0.765)
                setIntakePower(0.0);

                if ((isShooterReady(THIRD_SHOT_MIN_READY) && hasTimeElapsed(BALLHOLDER_OPEN_DELAY_MS)) || hasTimeElapsed(1500)) {
                    setIntakePower(1.0); // Power intake after servo is open
                    startTimer();
                    state = State.SHOT3_FEEDING;
                }
                break;

            case SHOT3_FEEDING:
                setBallHolderShoot();
                setIntakePower(1.0);

                if (hasTimeElapsed(800)) { // 800ms shot 3 feeding complete
                    setShooterTargetVelocity(0);
                    setBallHolderIntake(); // Close gate (0.975)
                    setFlowerIntakeUp();   // Raise flower bar UP
                    setIntakePower(0.0);
                    schedule(sequential(
                        follow(follower, path8()),
                        follow(follower, path9()),
                        follow(follower, path10()),
                        follow(follower, path11())
                    ));
                    state = State.DRIVE_PATH8_TO_11;
                }
                break;

            case DRIVE_PATH8_TO_11:
                setBallHolderIntake(); // Keep gate CLOSED (0.975)
                setShooterTargetVelocity(0);

                // Path 8: Before 50% = UP & OFF; After 50% = DOWN & 1.0 ON
                if (follower.currentPath() == path8()) {
                    if (follower.completion() >= 0.50) {
                        setFlowerIntakeDown(); // Lower flower bar
                        setIntakePower(1.0);   // Intake ON full power
                    } else {
                        setFlowerIntakeUp();   // Flower bar UP
                        setIntakePower(0.0);
                    }
                }
                // Path 9 and Path 10: STAYS DOWN & Intake STAYS ON (1.0)
                else if (follower.currentPath() == path9() || follower.currentPath() == path10()) {
                    setFlowerIntakeDown(); // Keep flower bar DOWN
                    setIntakePower(1.0);   // Keep intake ON full power
                }
                // Path 11: Until 50% = STAYS DOWN & ON; After 50% = UP & OFF
                else if (follower.currentPath() == path11()) {
                    if (follower.completion() < 0.50) {
                        setFlowerIntakeDown(); // Keep flower bar DOWN
                        setIntakePower(1.0);   // Keep intake ON full power
                    } else {
                        setFlowerIntakeUp();   // Raise flower bar UP
                        setIntakePower(0.0);   // Turn intake OFF
                    }
                } else {
                    setFlowerIntakeUp();
                    setIntakePower(0.0);
                }

                if (!isRobotBusy()) {
                    setFlowerIntakeUp();
                    setIntakePower(0.0);
                    state = State.PARK;
                }
                break;

            case PARK:
                setFlowerIntakeUp();
                setIntakePower(0.0);
                setBallHolderIntake();
                state = State.DONE;
                break;

            case DONE:
                break;
        }

        telemetry.addData("State", state);
        telemetry.addData("Shooter 1 Velocity", shooter1.getVelocity());
        telemetry.addData("Shooter 2 Velocity", shooter2.getVelocity());
        telemetry.addData("Target Velocity", targetVelocity);
        if (ballholder != null) {
            telemetry.addData("Ball Holder Position", ballholder.getPosition());
        }
        telemetry.addData("Pose X", follower.pose().x());
        telemetry.addData("Pose Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Busy", isRobotBusy());
        telemetry.update();
    }
}
