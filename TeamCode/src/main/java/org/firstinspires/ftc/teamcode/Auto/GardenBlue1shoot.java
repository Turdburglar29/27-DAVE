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
public class GardenBlue1shoot extends BaseAuto {

    public enum State {
        START_PATH1,
        FIRST_SHOT_WAIT_SPEED,
        FIRST_SHOT_FEEDING,
        GARDEN_PATHING,
        SECOND_SHOT_WAIT_SPEED,
        SECOND_SHOT_FEEDING,
        PARK,
        DONE
    }

    private State state = State.START_PATH1;
    private final PoseFactory p = PoseFactory.degrees();

    // Flywheel Speeds (Separate speeds for first and second shot)
    public static double FIRST_SHOT_VELOCITY = 580;     // Lowered from 600 to prevent overshooting height
    public static double FIRST_SHOT_MIN_READY = 560;

    public static double SECOND_SHOT_VELOCITY = 600;    // Speed for second shot after garden return
    public static double SECOND_SHOT_MIN_READY = 580;

    // Ballholder Servo Positions (0.765 = OPEN/Shoot, 0.975 = CLOSED/Intake)
    public static double BALLHOLDER_SHOOT_POS = 0.765; // OPEN feed gate
    public static double BALLHOLDER_INTAKE_POS = 0.975; // CLOSED hold gate

    // Servo Opening Delay before powering intake motor (in milliseconds)
    public static long BALLHOLDER_OPEN_DELAY_MS = 250;

    // Field Poses
    private final Pose start = p.of(79.2689, 132.8973, 90);
    private final Pose path1 = p.of(85, 131, 90);
    private final Pose point2 = p.of(136, 132, 70);
    private final Pose point2Control1 = p.of(111.85, 125.55, 70);
    private final Pose point3 = p.of(85, 131, 90);
    private final Pose point3Control1 = p.of(118.2524, 125.5067, 0);
    private final Pose point4 = p.of(126.1732, 94.3546, 0);
    private final Pose point4Control1 = p.of(105.3013, 93.1791, 0);
    private final Pose point5 = p.of(130.3641, 45.7782, 93.8461);
    private final Pose point5Control1 = p.of(94.2876, 96.6773, 0);
    private final Pose point5Control2 = p.of(129.1218, 64.2578, 0);

    public Path path1() { return Paths.line(start, path1).constant(path1); }
    public Path path2() { return Paths.curve(path1, point2Control1, point2).linear(path1, point2); }
    public Path path3() { return Paths.curve(point2, point3Control1, point3).linear(point2, point3); }
    public Path path4() { return Paths.curve(point3, point4Control1, point4).linear(point3, point4); }
    public Path path5() { return Paths.curve(point4, point5Control1, point5Control2, point5).reverseTangent(); }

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
        state = State.START_PATH1;
    }

    @Override
    public void loop() {
        updateAuto(); // Updates Pedro Pathing & Shooter PID for shooter1 and shooter2

        switch (state) {
            case START_PATH1:
                if (!isRobotBusy()) {
                    startTimer();
                    state = State.FIRST_SHOT_WAIT_SPEED;
                }
                break;

            case FIRST_SHOT_WAIT_SPEED:
                // Move ballholder to shoot position (0.765 OPEN) immediately
                setBallHolderShoot();
                setIntakePower(0.0); // Keep intake OFF while servo moves to position

                // Trigger feeding once flywheel is ready and servo has had 250ms to open
                if ((isShooterReady(FIRST_SHOT_MIN_READY) && hasTimeElapsed(BALLHOLDER_OPEN_DELAY_MS)) || hasTimeElapsed(1500)) {
                    setIntakePower(1.0); // Power intake motor after servo is fully open
                    startTimer();
                    state = State.FIRST_SHOT_FEEDING;
                }
                break;

            case FIRST_SHOT_FEEDING:
                setBallHolderShoot(); // Keep ballholder OPEN (0.765) continuously during shot 1
                setIntakePower(1.0);  // Keep intake ON (1.0) continuously during shot 1

                if (hasTimeElapsed(800)) { // 800ms first shot feeding complete
                    setShooterTargetVelocity(0); // Stop flywheel
                    setBallHolderIntake(); // 0.975 (CLOSED)
                    setFlowerIntakeNormal();
                    setIntakePower(1.0);
                    schedule(sequential(follow(follower, path2()), follow(follower, path3())));
                    state = State.GARDEN_PATHING;
                }
                break;

            case GARDEN_PATHING:
                setFlowerIntakeNormal(); // Keep flower servos in normal position

                // When returning on path3, stop intake and start flywheel spin-up early
                if (follower.currentPath() == path3() || follower.completion() > 0.8) {
                    setIntakePower(0.0); // Intake OFF on return path
                    setShooterTargetVelocity(SECOND_SHOT_VELOCITY); // Start flywheel early on path3 return!
                } else {
                    setIntakePower(1.0); // Intake ON during path2 garden collection
                    setShooterTargetVelocity(0); // Flywheel OFF in garden
                }

                setBallHolderIntake(); // Keep gate CLOSED (0.975) while driving

                // When path2 and path3 complete, robot is back at shooting location
                if (!isRobotBusy()) {
                    setIntakePower(0.0); // Ensure intake is OFF
                    setShooterTargetVelocity(SECOND_SHOT_VELOCITY); // Ensure flywheel is targeting second shot speed
                    setBallHolderShoot(); // Open gate to OPEN (0.765) immediately upon arrival!
                    startTimer();
                    state = State.SECOND_SHOT_WAIT_SPEED;
                }
                break;

            case SECOND_SHOT_WAIT_SPEED:
                setBallHolderShoot(); // Keep gate OPEN (0.765) ready!
                setIntakePower(0.0);   // Keep intake OFF while servo settles!

                // Trigger feeding when flywheel reaches target speed AND servo has had 250ms to settle OPEN
                if ((isShooterReady(SECOND_SHOT_MIN_READY) && hasTimeElapsed(BALLHOLDER_OPEN_DELAY_MS)) || hasTimeElapsed(1500)) {
                    setIntakePower(1.0); // Turn intake ON to feed balls into flywheel after servo is open
                    startTimer();
                    state = State.SECOND_SHOT_FEEDING;
                }
                break;

            case SECOND_SHOT_FEEDING:
                setBallHolderShoot(); // Keep ballholder OPEN (0.765) continuously throughout shot 2
                setIntakePower(1.0);  // Keep intake ON (1.0) continuously throughout shot 2

                if (hasTimeElapsed(800)) { // 800ms second shot feeding complete
                    setShooterTargetVelocity(0);
                    setIntakePower(0);
                    setBallHolderIntake(); // 0.975 (CLOSED)
                    setFlowerIntakeNormal();
                    schedule(sequential(follow(follower, path4()), follow(follower, path5())));
                    state = State.PARK;
                }
                break;

            case PARK:
                if (!isRobotBusy()) {
                    state = State.DONE;
                }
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
