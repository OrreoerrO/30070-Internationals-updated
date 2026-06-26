package org.firstinspires.ftc.teamcode.opModes;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.PathChain;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.opModes.subClasses.Intake;
import org.firstinspires.ftc.teamcode.opModes.subClasses.Outtake;
import org.firstinspires.ftc.teamcode.opModes.subClasses.RobotHardware;
import org.firstinspires.ftc.teamcode.opModes.subClasses.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.List;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Configurable
@Autonomous(name = "00 Updated First Stack Blue Auto", group = "Blue")
public class UpdatedFirstStackAuto extends OpMode {

    private Follower follower;
    private Intake intake;
    private Outtake outtake;
    private Turret turret;
    private RobotHardware robotHardware;

    private List<LynxModule> allHubs;

    public static double GOAL_X = 6.0;
    public static double GOAL_Y = 138.0;


    public static double SHOOT_SETTLE_SECONDS = 0.20;
    public static double SHOOT_FEED_SECONDS = 0.30;
    public static double GATE_COLLECT_SECONDS = 0.60;

    public static double RETURN_INTAKE_SECONDS = 0.25;

    public static double STACK_EXIT_PATH_POWER = 0.90;

    public static double SHOOT_READY_TIMEOUT = 0.75;

    public static double SHOOT_INTAKE_LEFT_POWER = 0.9;
    public static double SHOOT_INTAKE_RIGHT_POWER = 0.9;

    public static double COLLECT_INTAKE_LEFT_POWER = 1.0;
    public static double COLLECT_INTAKE_RIGHT_POWER = 1.0;

    public static double SHOOT_PATH_POWER = 1.0;
    public static double STACK_PATH_POWER = 0.80;
    public static double GATE_PATH_POWER = 0.35;
    public static double END_PATH_POWER = 1.0;

    public static double GATE_FOLLOW_TIMEOUT_SECONDS = 1.2;

    public static double TPS_READY_THRESHOLD = 0.95;

    public static boolean USE_POSE_DELTA_VELOCITY = true;
    public static double VELOCITY_SMOOTHING_ALPHA = 0.35;

    public static PathConstraints SHOOT_APPROACH_CONSTRAINTS = new PathConstraints(
            0.82,
            0.5,
            0.5,
            0.03,
            38,
            1,
            10,
            1
    );

    public static PathConstraints STACK_CONSTRAINTS = new PathConstraints(
            0.75,
            0.5,
            0.5,
            0.03,
            35,
            1,
            10,
            1
    );

    public static PathConstraints GATE_CONSTRAINTS = new PathConstraints(
            0.55,
            0.5,
            0.5,
            0.03,
            28,
            1,
            10,
            1
    );

    public static PathConstraints OVERFLOW_CONSTRAINTS = new PathConstraints(
            0.65,
            0.5,
            0.5,
            0.03,
            32,
            1,
            10,
            1
    );

    private double shooterReadyWaitStartTime = 0.0;
    private boolean shooterReadyTimeoutFired = false;
    private boolean outtakeEnabled = true;

    private Pose previousVelocityPose = null;
    private double previousVelocityTime = 0.0;

    private double rawVelocityX = 0.0;
    private double rawVelocityY = 0.0;

    private double estimatedVelocityX = 0.0;
    private double estimatedVelocityY = 0.0;

    private double velocityDt = 0.0;
    private double currentDistanceCM = 0.0;

    private final Pose startPose = new Pose(21, 123, Math.toRadians(145));
    private final Pose shootPose = new Pose(60, 86, Math.toRadians(180));

    private final Pose stack1Pose = new Pose(18, 84, Math.toRadians(180));

    private final Pose stack2Pose = new Pose(40, 62, Math.toRadians(180));
    private final Pose eatStack2Pose = new Pose(23, 67, Math.toRadians(170));

    private final Pose overflowPose = new Pose(15, 63, Math.toRadians(160));
    private final Pose overflowReversePose = new Pose(15, 50, Math.toRadians(110));
    private final Pose endPose = new Pose(55, 110, Math.toRadians(145));
    private final Pose toOverflowPose = new Pose(45, 63, Math.toRadians(180));

    private PathChain pathToShoot;
    private PathChain pathToStack2;
    private PathChain pathToCollectStack2;
    private PathChain pathToExitStack2;
    private PathChain pathFromStack2ToShoot;
    private PathChain pathToOffsetOverflow;
    private PathChain pathToGate;
    private PathChain pathToShoot3;
    private PathChain pathToGate2;
    private PathChain pathToStack1;
    private PathChain pathToShootStack1;
    private PathChain pathToEnd;
    private PathChain overflowReversePath;
    private PathChain overFlowFromReversePath;

    @Override
    public void init() {
        Scheduler.reset();

        configureBulkCaching();
        clearBulkCache();

        PoseStorage.setBlue();
        PoseStorage.setPose(startPose);

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);

        buildPaths();

        outtake = new Outtake();
        intake = new Intake();
        turret = new Turret();
        robotHardware = new RobotHardware(hardwareMap);

        outtake.init(hardwareMap);
        intake.init(hardwareMap);
        turret.init(hardwareMap);

        updateGoalTarget();

        robotHardware.reset_all();
        intake.intakeStop();
        outtake.stopOuttake();
        turret.setForward();

        resetVelocityEstimator(startPose);

        currentDistanceCM = distanceToGoalCM(startPose);

        telemetry.addLine("Gate Blue Initialised");
        telemetry.addData("Alliance Stored", PoseStorage.lastAlliance);
        telemetry.addData("Bulk Caching", "MANUAL");
        telemetry.addData("Path Completion", "Pedro follow completion");
        telemetry.addData("Stack 2 Return", "Shoot -> Stack2 -> Eat -> Exit -> Shoot");
        telemetry.addData("Gate Wait", "Path OR Time OR Ball Ready");
        telemetry.addData("Gate Follow Timeout", "%.2f seconds", GATE_FOLLOW_TIMEOUT_SECONDS);
        telemetry.addData("Return Intake", "%.2f seconds", RETURN_INTAKE_SECONDS);
        telemetry.addData("Stack Exit Power", "%.2f", STACK_EXIT_PATH_POWER);
        telemetry.addData("Shoot Ready Timeout", "%.2f seconds", SHOOT_READY_TIMEOUT);
        telemetry.addData("Shoot Feed Time", "%.2f seconds", SHOOT_FEED_SECONDS);
        telemetry.update();
    }

    @Override
    public void init_loop() {
        clearBulkCache();

        PoseStorage.setBlue();
        updateGoalTarget();

        Pose currentPose = follower.getPose();
        PoseStorage.setPose(currentPose);

        currentDistanceCM = distanceToGoalCM(currentPose);

        intake.update();

        telemetry.addLine("Gate Blue Init Loop");
        telemetry.addData("Alliance Stored", PoseStorage.lastAlliance);
        telemetry.addData("Distance CM", "%.1f", currentDistanceCM);
        telemetry.addData("Target TPS", "%.0f", Outtake.target);
        telemetry.addData("Current TPS", "%.0f", Outtake.currentTPS);
        telemetry.addData("Ball Ready", intake.isBallReady());
        telemetry.update();
    }

    @Override
    public void start() {
        Scheduler.reset();

        clearBulkCache();

        PoseStorage.setBlue();
        PoseStorage.setPose(startPose);

        robotHardware.reset_all();
        turret.setForward();

        resetVelocityEstimator(startPose);
        updateGoalTarget();

        currentDistanceCM = distanceToGoalCM(startPose);

        outtakeEnabled = true;
        shooterReadyTimeoutFired = false;

        stopIntakeAndBlock();
        updateShooterRegressionAndPIDF(startPose);

        schedule(
                infinite(this::robotPeriodic),

                sequential(
                        setFollowerPower(SHOOT_PATH_POWER),
                        followCollect(pathToShoot),

                        shootCycle(),

                        setFollowerPower(STACK_PATH_POWER),
                        followCollect(pathToStack1),

                        setFollowerPower(STACK_EXIT_PATH_POWER),
                        followReturnWithTimedIntake(pathToShootStack1),

                        shootCycle(),

                        setFollowerPower(STACK_PATH_POWER),
                        followCollect(pathToStack2),

                        setFollowerPower(STACK_PATH_POWER),
                        followCollect(pathToCollectStack2),

                        setFollowerPower(STACK_EXIT_PATH_POWER),
                        followCollect(pathToExitStack2),

                        setFollowerPower(STACK_EXIT_PATH_POWER),
                        followReturnWithTimedIntake(pathFromStack2ToShoot),

                        shootCycle(),

                        setFollowerPower(SHOOT_PATH_POWER),
                        followPath(pathToOffsetOverflow),

                        setFollowerPower(GATE_PATH_POWER),
                        followCollectUntilReadyWithTimeout(pathToGate, GATE_FOLLOW_TIMEOUT_SECONDS),

                        followCollect(overflowReversePath),

                        gateCollectWait(),

                        followCollectUntilReadyWithTimeout(overFlowFromReversePath, GATE_FOLLOW_TIMEOUT_SECONDS),

                        setFollowerPower(SHOOT_PATH_POWER),
                        followReturnWithTimedIntake(pathToShoot3),

                        shootCycle(),

                        setFollowerPower(SHOOT_PATH_POWER),
                        followPath(pathToOffsetOverflow),

                        setFollowerPower(GATE_PATH_POWER),
                        followCollectUntilReadyWithTimeout(pathToGate2, GATE_FOLLOW_TIMEOUT_SECONDS),

                        gateCollectWait(),

                        followCollect(overflowReversePath),

                        gateCollectWait(),

                        followCollectUntilReadyWithTimeout(overFlowFromReversePath, GATE_FOLLOW_TIMEOUT_SECONDS),

                        setFollowerPower(END_PATH_POWER),
                        followReturnWithTimedIntake(pathToEnd),

                        shootCycle(),

                        instant(this::finishAuto)
                )
        );
    }

    @Override
    public void loop() {
        clearBulkCache();

        Scheduler.execute();

        Pose currentPose = follower.getPose();

    }

    @Override
    public void stop() {
        clearBulkCache();

        PoseStorage.setBlue();
        PoseStorage.setPose(follower.getPose());

        outtakeEnabled = false;

        outtake.stopOuttake();
        outtake.updatePIDF();

        stopIntakeAndBlock();
        robotHardware.reset_all();

        turret.setForward();

        Scheduler.reset();
    }

    private void configureBulkCaching() {
        allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    private void clearBulkCache() {
        if (allHubs == null) {
            return;
        }

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }

    private void buildPaths() {
        pathToShoot = follower.pathBuilder()
                .addPath(new BezierCurve(
                        startPose,
                        new Pose(42, 106),
                        shootPose
                ))
                .setLinearHeadingInterpolation(
                        startPose.getHeading(),
                        shootPose.getHeading()
                )
                .setConstraints(SHOOT_APPROACH_CONSTRAINTS)
                .build();

        pathToStack1 = follower.pathBuilder()
                .addPath(
                        new BezierCurve(
                                shootPose,
                                new Pose(38, 88),
                                stack1Pose
                        )
                )
                .setHeadingInterpolation(halfTangentHalfConstant(stack1Pose.getHeading()))
                .setConstraints(STACK_CONSTRAINTS)
                .build();

        pathToShootStack1 = follower.pathBuilder()
                .addPath(new BezierLine(stack1Pose, shootPose))
                .setLinearHeadingInterpolation(
                        stack1Pose.getHeading(),
                        shootPose.getHeading()
                )
                .setConstraints(SHOOT_APPROACH_CONSTRAINTS)
                .build();

        pathToStack2 = follower.pathBuilder()
                .addPath(new BezierCurve(
                        shootPose,
                        new Pose(49, 70),
                        stack2Pose
                ))
                .setHeadingInterpolation(halfTangentHalfConstant(stack2Pose.getHeading()))
                .setConstraints(STACK_CONSTRAINTS)
                .build();

        pathToCollectStack2 = follower.pathBuilder()
                .addPath(new BezierLine(stack2Pose, eatStack2Pose))
                .setLinearHeadingInterpolation(
                        stack2Pose.getHeading(),
                        eatStack2Pose.getHeading()
                )
                .setConstraints(STACK_CONSTRAINTS)
                .build();

        pathToExitStack2 = follower.pathBuilder()
                .addPath(new BezierLine(eatStack2Pose, stack2Pose))
                .setLinearHeadingInterpolation(
                        eatStack2Pose.getHeading(),
                        stack2Pose.getHeading()
                )
                .setConstraints(STACK_CONSTRAINTS)
                .build();

        pathFromStack2ToShoot = follower.pathBuilder()
                .addPath(new BezierCurve(
                        stack2Pose,
                        new Pose(47, 72),
                        shootPose
                ))
                .setLinearHeadingInterpolation(
                        stack2Pose.getHeading(),
                        shootPose.getHeading()
                )
                .setConstraints(SHOOT_APPROACH_CONSTRAINTS)
                .build();

        pathToOffsetOverflow = follower.pathBuilder()
                .addPath(new BezierCurve(
                        shootPose,
                        new Pose(54, 67),
                        toOverflowPose
                ))
                .setLinearHeadingInterpolation(
                        shootPose.getHeading(),
                        toOverflowPose.getHeading()
                )
                .setConstraints(OVERFLOW_CONSTRAINTS)
                .build();

        pathToGate = follower.pathBuilder()
                .addPath(
                        new BezierCurve(
                                toOverflowPose,
                                new Pose(28, 63),
                                overflowPose
                        )
                )

                .setLinearHeadingInterpolation(
                        toOverflowPose.getHeading(),
                        overflowPose.getHeading()
                )
                .setConstraints(GATE_CONSTRAINTS)
                .build();

        pathToGate2 = follower.pathBuilder()
                .addPath(
                        new BezierCurve(
                                toOverflowPose,
                                new Pose(28, 63),
                                overflowPose
                        )
                )
                .setLinearHeadingInterpolation(
                        toOverflowPose.getHeading(),
                        overflowPose.getHeading()
                )
                .setConstraints(GATE_CONSTRAINTS)
                .build();

        pathToShoot3 = follower.pathBuilder()
                .addPath(new BezierCurve(
                        overflowPose,
                        new Pose(38, 78),
                        shootPose
                ))
                .setLinearHeadingInterpolation(
                        overflowPose.getHeading(),
                        shootPose.getHeading()
                )
                .setConstraints(SHOOT_APPROACH_CONSTRAINTS)
                .build();

        overflowReversePath = follower.pathBuilder()
                .addPath(new BezierLine(overflowPose, overflowReversePose))
                .setLinearHeadingInterpolation(
                        overflowPose.getHeading(),
                        overflowReversePose.getHeading()
                )
                .setConstraints(GATE_CONSTRAINTS)
                .build();

        overFlowFromReversePath = follower.pathBuilder()
                .addPath(new BezierLine(overflowReversePose, overflowPose))
                .setLinearHeadingInterpolation(
                        overflowReversePose.getHeading(),
                        overflowPose.getHeading()
                )
                .setConstraints(GATE_CONSTRAINTS)
                .build();

        pathToEnd = follower.pathBuilder()
                .addPath(new BezierCurve(
                        overflowPose,
                        new Pose(36, 86),
                        endPose
                ))
                .setLinearHeadingInterpolation(
                        overflowPose.getHeading(),
                        endPose.getHeading()
                )
                .setConstraints(SHOOT_APPROACH_CONSTRAINTS)
                .build();
    }

    private HeadingInterpolator halfTangentHalfConstant(double finalHeadingRadians) {
        return HeadingInterpolator.piecewise(
                new HeadingInterpolator.PiecewiseNode(
                        0.0,
                        0.5,
                        HeadingInterpolator.tangent
                ),
                new HeadingInterpolator.PiecewiseNode(
                        0.5,
                        1.0,
                        HeadingInterpolator.constant(finalHeadingRadians)
                )
        );
    }

    private Command waitSeconds(double seconds) {
        return waitMs(seconds * 1000.0);
    }

    private Command followPath(PathChain path) {
        return follow(follower, path);
    }

    private Command followPathWithTimeout(PathChain path, double timeoutSeconds) {
        return race(
                follow(follower, path),
                waitSeconds(timeoutSeconds)
        );
    }

    private Command followPathUntilReadyWithTimeout(PathChain path, double timeoutSeconds) {
        return race(
                followPathWithTimeout(path, timeoutSeconds),
                waitUntil(this::isBallReady)
        );
    }

    private Command followCollect(PathChain path) {
        return parallel(
                follow(follower, path),
                instant(() -> {
                    robotHardware.block();
                    intake.intake(
                            COLLECT_INTAKE_LEFT_POWER,
                            COLLECT_INTAKE_RIGHT_POWER
                    );
                })
        );
    }

    private Command followCollectUntilReadyWithTimeout(PathChain path, double timeoutSeconds) {
        return parallel(
                followPathUntilReadyWithTimeout(path, timeoutSeconds),
                instant(() -> {
                    robotHardware.block();
                    intake.intake(
                            COLLECT_INTAKE_LEFT_POWER,
                            COLLECT_INTAKE_RIGHT_POWER
                    );
                })
        );
    }

    private Command followReturnWithTimedIntake(PathChain path) {
        return parallel(
                follow(follower, path),

                sequential(
                        instant(() -> {
                            robotHardware.block();
                            intake.intake(
                                    COLLECT_INTAKE_LEFT_POWER,
                                    COLLECT_INTAKE_RIGHT_POWER
                            );
                        }),

                        waitSeconds(RETURN_INTAKE_SECONDS),

                        instant(() -> {
                            intake.intakeStop();
                            robotHardware.block();
                        })
                )
        );
    }

    private Command setFollowerPower(double power) {
        return instant(() -> follower.setMaxPower(power));
    }

    private Command shootCycle() {
        return sequential(
                instant(() -> {
                    startShooterReadyWait();

                    outtakeEnabled = true;

                    updateShooterRegressionAndPIDF(PoseStorage.currentPose);

                    stopIntakeAndBlock();
                }),

                race(
                        waitUntil(this::shooterReadyOrTimedOut),
                        infinite(this::holdShooterAndBlock)
                ),

                race(
                        waitSeconds(SHOOT_SETTLE_SECONDS),
                        infinite(this::holdShooterAndBlock)
                ),

                race(
                        waitSeconds(SHOOT_FEED_SECONDS),
                        infinite(this::runShootFeed)
                ),

                instant(this::stopIntakeAndBlock)
        );
    }

    private Command gateCollectWait() {
        return sequential(
                instant(() -> {
                    updateShooterRegressionAndPIDF(PoseStorage.currentPose);

                    robotHardware.block();
                    intake.intake(
                            COLLECT_INTAKE_LEFT_POWER,
                            COLLECT_INTAKE_RIGHT_POWER
                    );
                }),

                race(
                        waitSeconds(GATE_COLLECT_SECONDS),
                        waitUntil(this::isBallReady)
                ),

                instant(() -> {
                    updateShooterRegressionAndPIDF(PoseStorage.currentPose);

                    intake.intakeStop();
                    robotHardware.block();
                })
        );
    }

    private void robotPeriodic() {
        follower.update();

        Pose currentPose = follower.getPose();
        PoseStorage.setPose(currentPose);

        updateEstimatedVelocity(currentPose);

        updateGoalTarget();

        currentDistanceCM = distanceToGoalCM(currentPose);

        intake.update();

        turret.aimTurret(
                currentPose,
                estimatedVelocityX,
                estimatedVelocityY
        );

        if (outtakeEnabled) {
            updateShooterRegressionAndPIDF(currentPose);
        } else {
            outtake.stopOuttake();
            outtake.updatePIDF();
        }
    }

    private void finishAuto() {
        PoseStorage.setBlue();
        PoseStorage.setPose(follower.getPose());


        outtakeEnabled = false;

        outtake.stopOuttake();
        outtake.updatePIDF();

        stopIntakeAndBlock();
        robotHardware.reset_all();

        turret.setForward();
        follower.setMaxPower(SHOOT_PATH_POWER);
    }

    private void updateShooterRegressionAndPIDF(Pose robotPose) {
        currentDistanceCM = distanceToGoalCM(robotPose);

        outtake.linearRegression(currentDistanceCM);
        robotHardware.linearHoodRegression(currentDistanceCM);

        outtake.updatePIDF();
    }

    private void startShooterReadyWait() {
        shooterReadyWaitStartTime = getRuntime();
        shooterReadyTimeoutFired = false;
    }

    private boolean hasShooterReadyTimedOut() {
        return (getRuntime() - shooterReadyWaitStartTime) > SHOOT_READY_TIMEOUT;
    }

    private boolean isShooterAtSpeed() {
        return outtake.isAtSpeed(TPS_READY_THRESHOLD);
    }

    private boolean shooterReadyOrTimedOut() {
        updateShooterRegressionAndPIDF(PoseStorage.currentPose);

        if (isShooterAtSpeed()) {
            return true;
        }

        if (hasShooterReadyTimedOut()) {
            shooterReadyTimeoutFired = true;
            return true;
        }

        return false;
    }

    private boolean isBallReady() {
        return intake.isBallReady();
    }

    private void stopIntakeAndBlock() {
        intake.intakeStop();
        robotHardware.block();
    }

    private void holdShooterAndBlock() {
        updateShooterRegressionAndPIDF(PoseStorage.currentPose);

        intake.intakeStop();
        robotHardware.block();
    }

    private void runShootFeed() {
        updateShooterRegressionAndPIDF(PoseStorage.currentPose);

        robotHardware.release();
        intake.intake(
                SHOOT_INTAKE_LEFT_POWER,
                SHOOT_INTAKE_RIGHT_POWER
        );
    }

    private void resetVelocityEstimator(Pose pose) {
        previousVelocityPose = pose;
        previousVelocityTime = getRuntime();

        rawVelocityX = 0.0;
        rawVelocityY = 0.0;

        estimatedVelocityX = 0.0;
        estimatedVelocityY = 0.0;

        velocityDt = 0.0;
    }

    private void updateEstimatedVelocity(Pose currentPose) {
        if (!USE_POSE_DELTA_VELOCITY || currentPose == null) {
            rawVelocityX = 0.0;
            rawVelocityY = 0.0;

            estimatedVelocityX = 0.0;
            estimatedVelocityY = 0.0;

            velocityDt = 0.0;

            return;
        }

        double currentTime = getRuntime();

        if (previousVelocityPose == null) {
            resetVelocityEstimator(currentPose);
            return;
        }

        velocityDt = currentTime - previousVelocityTime;

        if (velocityDt <= 0.001) {
            return;
        }

        rawVelocityX = (currentPose.getX() - previousVelocityPose.getX()) / velocityDt;
        rawVelocityY = (currentPose.getY() - previousVelocityPose.getY()) / velocityDt;

        double alpha = clamp01(VELOCITY_SMOOTHING_ALPHA);

        estimatedVelocityX =
                (alpha * rawVelocityX) +
                        ((1.0 - alpha) * estimatedVelocityX);

        estimatedVelocityY =
                (alpha * rawVelocityY) +
                        ((1.0 - alpha) * estimatedVelocityY);

        previousVelocityPose = currentPose;
        previousVelocityTime = currentTime;
    }

    private Pose getGoalPose() {
        return new Pose(
                GOAL_X,
                GOAL_Y,
                0
        );
    }

    private void updateGoalTarget() {
        turret.setTargetPose(getGoalPose());
    }

    private double distanceToGoalCM(Pose robotPose) {
        if (robotPose == null) {
            return currentDistanceCM;
        }

        Pose goalPose = getGoalPose();

        double dx = goalPose.getX() - robotPose.getX();
        double dy = goalPose.getY() - robotPose.getY();

        return Math.hypot(dx, dy) * 2.54;
    }

    private double clamp01(double value) {
        return Math.max(0.0, Math.min(1.0, value));
    }
}