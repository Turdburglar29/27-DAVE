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

    // Poses & Paths
    private final Pose start = p.of(79.2689, 132.8973, 90);
    private final Pose path1 = p.of(79.2689, 129.4529, 90);
    private final Pose point2Start = p.of(79.2689, 129.4529, 90);
    private final Pose point2 = p.of(136, 132, 70);
    private final Pose point2Control1 = p.of(111.85, 125.55, 70);
    private final Pose point3Start = p.of(138.3267, 133.2436, 90);
    private final Pose point3 = p.of(79.2378, 129.7942, 90);
    private final Pose point3Control1 = p.of(118.2524, 125.5067, 0);
    private final Pose point4Start = p.of(79.2378, 129.7942, 90);
    private final Pose point4 = p.of(126.1732, 94.3546, 0);
    private final Pose point4Control1 = p.of(105.3013, 93.1791, 0);
    private final Pose point5 = p.of(130.3641, 45.7782, 93.8461);
    private final Pose point5Control1 = p.of(94.2876, 96.6773, 0);
    private final Pose point5Control2 = p.of(129.1218, 64.2578, 0);

    public Path path1() { return Paths.line(start, path1).constant(path1); }
    public Path path2() { return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2); }
    public Path path3() { return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3); }
    public Path path4() { return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4); }
    public Path path5() { return Paths.curve(point4, point5Control1, point5Control2, point5).reverseTangent(); }

    @Override
    public void init() {
        initAuto(start);
    }

    @Override
    public void start() {
        setShooterTargetVelocity(600);
        schedule(follow(follower, path1()));
        state = State.START_PATH1;
    }

    @Override
    public void loop() {
        updateAuto(); // Updates Pedro Pathing & Shooter PID for shooter1 and shooter2

        switch (state) {
            case START_PATH1:
                if (!isRobotBusy()) {
                    state = State.FIRST_SHOT_WAIT_SPEED;
                }
                break;

            case FIRST_SHOT_WAIT_SPEED:
                if (isShooterReady(580, 620)) {
                    setBallHolderShoot(); // 0.6 (UP - Shoot Position)
                    setIntakePower(1.0);
                    startTimer();
                    state = State.FIRST_SHOT_FEEDING;
                }
                break;

            case FIRST_SHOT_FEEDING:
                if (hasTimeElapsed(600)) { // 600ms first shot
                    setBallHolderIntake(); // 0.1 (DOWN - Intake Position)
                    setIntakePower(1.0);
                    // Schedule path2 to garden and path3 back to shoot sequentially together
                    schedule(sequential(follow(follower, path2()), follow(follower, path3())));
                    state = State.GARDEN_PATHING;
                }
                break;

            case GARDEN_PATHING:
                setIntakePower(1.0);
                // When path2 and path3 complete, robot is back at shooting location
                if (!isRobotBusy()) {
                    setBallHolderShoot(); // 0.6 (UP - Shoot Position)
                    state = State.SECOND_SHOT_WAIT_SPEED;
                }
                break;

            case SECOND_SHOT_WAIT_SPEED:
                if (isShooterReady(720, 760)) {
                    setBallHolderShoot(); // 0.6 (UP - Shoot Position)
                    setIntakePower(1.0);
                    startTimer();
                    state = State.SECOND_SHOT_FEEDING;
                }
                break;

            case SECOND_SHOT_FEEDING:
                if (hasTimeElapsed(800)) { // 800ms second shot feeding
                    setShooterTargetVelocity(0);
                    setIntakePower(0);
                    setBallHolderIntake(); // 0.1 (DOWN)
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
        telemetry.addData("Pose X", follower.pose().x());
        telemetry.addData("Pose Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Busy", isRobotBusy());
        telemetry.update();
    }
}
