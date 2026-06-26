package org.firstinspires.ftc.teamcode.opModes;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.PathChain;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.opModes.subClasses.Intake;
import org.firstinspires.ftc.teamcode.opModes.subClasses.Outtake;
import org.firstinspires.ftc.teamcode.opModes.subClasses.RobotHardware;
import org.firstinspires.ftc.teamcode.opModes.subClasses.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.List;
import java.util.Locale;

@Configurable
@TeleOp(name = "00 - Competition TeleOp", group = "Competition")
public class CompetitionTeleOp extends OpMode {

    private Follower follower;
    private Intake intake;
    private Outtake outtake;
    private Turret turret;
    private RobotHardware robotHardware;


    private List<LynxModule> allHubs;

    public static double BLUE_GOAL_X = 6.0;
    public static double BLUE_GOAL_Y = 138.0;

    public static double RED_GOAL_X = 138.0;
    public static double RED_GOAL_Y = 138.0;

    public static double BLUE_RESET_X = 24.0;
    public static double BLUE_RESET_Y = 138.0;
    public static double BLUE_RESET_HEADING_DEG = 145.0;

    public static double RED_RESET_X = 120.0;
    public static double RED_RESET_Y = 138.0;
    public static double RED_RESET_HEADING_DEG = 35.0;

    public static double TELEOP_GOAL_X = 6.0;
    public static double TELEOP_GOAL_Y = 138.0;

    public static double TELEOP_RESET_X = 24.0;
    public static double TELEOP_RESET_Y = 138.0;
    public static double TELEOP_RESET_HEADING_DEG = 145.0;

    /*
     * Alliance-specific shooting positions.
     *
     * Blue matches the auto shooting pose:
     *   Blue: X 60, Y 86, H 180 deg
     *
     * Red is mirrored across a 144 inch field:
     *   Red X = 144 - 60 = 84
     *   Red heading = 0 deg
     */
    public static double BLUE_AUTO_SHOOT_X = 60.0;
    public static double BLUE_AUTO_SHOOT_Y = 86.0;
    public static double BLUE_AUTO_SHOOT_HEADING_DEG = 180.0;

    public static double RED_AUTO_SHOOT_X = 84.0;
    public static double RED_AUTO_SHOOT_Y = 86.0;
    public static double RED_AUTO_SHOOT_HEADING_DEG = 0.0;

    public static double AUTO_SHOOT_MOVE_POWER = 1.0;

    /*
     * Fast auto-move constraints.
     *
     * If overshooting:
     * - reduce first value from 0.95 to 0.90
     * - or reduce fifth value from 55 to 45
     *
     * If accurate but too slow:
     * - increase first value toward 0.98
     */
    public static PathConstraints AUTO_SHOOT_MOVE_CONSTRAINTS = new PathConstraints(
            0.95,
            0.75,
            0.75,
            0.03,
            55,
            1,
            10,
            1
    );

    /*
     * Heading behaviour for auto-drive-to-shoot.
     *
     * 0.85 means:
     * - 85% of the path follows tangent heading to reduce strafing
     * - final 15% settles into the shooting heading
     *
     * If it still strafes too much, increase this to 0.90.
     * If it does not settle heading soon enough, reduce this to 0.75.
     */
    public static double AUTO_SHOOT_TANGENT_UNTIL_T = 0.85;

    public static double FAR_TRIANGLE_LEFT_X_IN = 56.0;
    public static double FAR_TRIANGLE_LEFT_Y_IN = 8.5;

    public static double FAR_TRIANGLE_TOP_X_IN = 72.0;
    public static double FAR_TRIANGLE_TOP_Y_IN = 22.0;

    public static double FAR_TRIANGLE_RIGHT_X_IN = 86.0;
    public static double FAR_TRIANGLE_RIGHT_Y_IN = 8.5;

    public static double FAR_ZONE_ENTER_DISTANCE_IN = 8.0;
    public static double FAR_ZONE_EXIT_DISTANCE_IN = 12.0;

    public static double FAR_ZONE_TARGET_TPS = 2750.0;
    public static double FAR_ZONE_HOOD_DISTANCE_CM = 200.0;
    public static double FAR_ZONE_FEEDER_POWER = 0.3;
    public static double ROBOT_RADIUS_IN = 9.0;


    private boolean farZoneActive = false;
    private double farZoneDistanceIn = 0.0;


    private String allianceLabel = "UNKNOWN";

    private boolean previousG1DpadUp = false;
    private boolean previousG1DpadRight = false;
    private boolean previousLeftBumper = false;

    private boolean previousG2DpadLeft = false;
    private boolean previousG2DpadRight = false;
    private boolean previousG2Square = false;

    private boolean previousSquare = false;
    private boolean previousTriangle = false;
    private boolean previousG2Triangle = false;

    private boolean previousCircle = false;
    private boolean previousCross = false;

    public static boolean START_IN_AUTO_AIM = true;

    private boolean autoAimMode = true;

    private boolean autoShootMoveActive = false;
    private PathChain activeAutoShootPath = null;

    private boolean autoFireSequenceActive = false;
    private double autoFireStartTime = -1.0;

    public static double AUTO_FIRE_DURATION_SEC = 0.75;
    public static double AUTO_FIRE_READY_THRESHOLD = 0.95;


    public static double TELEOP_TURRET_AIM_OFFSET = -0.00;
    public static double TELEOP_TURRET_AIM_OFFSET_STEP = 0.005;
    public static double TELEOP_TURRET_AIM_OFFSET_MIN = -0.20;
    public static double TELEOP_TURRET_AIM_OFFSET_MAX = 0.20;

    public static double DRIVE_SPEED = 1.0;
    public static double INTAKE_TURN_MULTIPLIER = 0.45;
    public static double FEED_DRIVE_MULTIPLIER = 0.50;

    public static boolean USE_STATIC_TARGET_TPS = false;
    public static double STATIC_TARGET_TPS = 1500.0;

    private boolean shooterEnabled = false;

    public static double SHOOT_TRIGGER_THRESHOLD = 0.2;

    public static double SHOOT_INTAKE_LEFT_POWER = 0.5;
    public static double SHOOT_INTAKE_RIGHT_POWER = 0.5;

    public static double COLLECT_INTAKE_LEFT_POWER = 1.0;
    public static double COLLECT_INTAKE_RIGHT_POWER = 1.0;

    public static boolean USE_POSE_DELTA_VELOCITY = true;

    private Pose previousVelocityPose = null;
    private double previousVelocityTime = 0.0;

    private double estimatedFieldVelocityX = 0.0;
    private double estimatedFieldVelocityY = 0.0;
    private double estimatedFieldSpeed = 0.0;

    @Override
    public void init() {
        configureBulkCaching();
        clearBulkCache();

        applyAllianceFromPoseStorage();

        follower = Constants.createFollower(hardwareMap);

        if (PoseStorage.currentPose != null) {
            follower.setStartingPose(PoseStorage.currentPose);
        } else {
            follower.setStartingPose(getTeleOpResetPose());
        }

        outtake = new Outtake();
        intake = new Intake();
        turret = new Turret();
        robotHardware = new RobotHardware(hardwareMap);

        outtake.init(hardwareMap);
        intake.init(hardwareMap);
        turret.init(hardwareMap);


        shooterEnabled = false;
        autoAimMode = START_IN_AUTO_AIM;
        autoShootMoveActive = false;
        activeAutoShootPath = null;
        farZoneActive = false;
        farZoneDistanceIn = 0.0;

        applyTeleOpTurretOffset();
        updateTurretTargetFromTeleOpGoal();

        robotHardware.reset_all();
        intake.intakeStop();
        outtake.stopOuttake();

        resetVelocityEstimate(follower.getPose());

        if (!autoAimMode) {
            turret.setForward();
        }

        telemetry.addLine("===== COMPETITION TELEOP INITIALISED =====");
        telemetry.addData("Alliance", allianceLabel);
        telemetry.addData("Goal", format("%.2f", TELEOP_GOAL_X) + ", " + format("%.2f", TELEOP_GOAL_Y));
        telemetry.addData("Reset", format("%.2f", TELEOP_RESET_X) + ", " + format("%.2f", TELEOP_RESET_Y));
        telemetry.addData("Reset Heading", format("%.1f", TELEOP_RESET_HEADING_DEG));
        telemetry.addData("Active Shoot Pose", formatPose(getAutoShootPose()));
        telemetry.addData("Auto Move Bind", "Circle = shoot pose, Cross = cancel");
        telemetry.addData("Bulk Caching", "MANUAL");
        telemetry.addData("Drive Input", "Normal FTC joystick signs");
        telemetry.addData("Hood Regression", "Always active from TeleOp loop");
        telemetry.addData("TeleOp Turret Offset", "%.3f", TELEOP_TURRET_AIM_OFFSET);

        telemetry.update();
    }

    @Override
    public void start() {
        clearBulkCache();

        follower.startTeleopDrive();

        shooterEnabled = false;
        autoAimMode = START_IN_AUTO_AIM;
        autoShootMoveActive = false;
        activeAutoShootPath = null;
        farZoneActive = false;
        farZoneDistanceIn = 0.0;

        applyAllianceFromPoseStorage();
        applyTeleOpTurretOffset();
        updateTurretTargetFromTeleOpGoal();

        robotHardware.reset_all();
        intake.intakeStop();
        outtake.stopOuttake();


        Pose currentPose = follower.getPose();
        resetVelocityEstimate(currentPose);

        double distCM = distanceToTeleOpGoalCM(currentPose);
        updateFarZoneState(currentPose);
        updateHoodRegressionAlwaysOn(distCM);

        if (!autoAimMode) {
            turret.setForward();
        }
    }

    @Override
    public void loop() {
        clearBulkCache();

        handlePoseReset();
        handleTurretModeControls();
        handleGamepad2TurretOffsetControls();
        handleShooterControls();
        handleAutoShootMoveControls();

        applyTeleOpTurretOffset();
        updateTurretTargetFromTeleOpGoal();

        if (!autoShootMoveActive) {
            driveRobot();
        }

        follower.update();

        if (autoShootMoveActive && !follower.isBusy()) {
            finishAutoShootMove();
        }

        Pose currentPose = follower.getPose();
        PoseStorage.setPose(currentPose);

        updateEstimatedFieldVelocity(currentPose);

        intake.update();

        double distCM = distanceToTeleOpGoalCM(currentPose);

        updateFarZoneState(currentPose);
        updateTurretAim(currentPose);

        updateHoodRegressionAlwaysOn(distCM);
        updateShooterOnlyWhenEnabled(distCM);

        outtake.updatePIDF();

        handleAutoFireSequence();

        handleIntakeAndFeedControls();

        updateTelemetry(distCM);
    }

    @Override
    public void stop() {
        clearBulkCache();

        PoseStorage.setPose(follower.getPose());

        shooterEnabled = false;
        autoAimMode = false;
        autoShootMoveActive = false;
        activeAutoShootPath = null;
        farZoneActive = false;

        outtake.stopOuttake();
        outtake.updatePIDF();

        intake.intakeStop();
        robotHardware.reset_all();

        turret.setForward();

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


    private void applyAllianceFromPoseStorage() {
        if (PoseStorage.isRed()) {
            allianceLabel = "RED";

            TELEOP_GOAL_X = RED_GOAL_X;
            TELEOP_GOAL_Y = RED_GOAL_Y;

            TELEOP_RESET_X = RED_RESET_X;
            TELEOP_RESET_Y = RED_RESET_Y;
            TELEOP_RESET_HEADING_DEG = RED_RESET_HEADING_DEG;

            return;
        }

        if (PoseStorage.isBlue()) {
            allianceLabel = "BLUE";

            TELEOP_GOAL_X = BLUE_GOAL_X;
            TELEOP_GOAL_Y = BLUE_GOAL_Y;

            TELEOP_RESET_X = BLUE_RESET_X;
            TELEOP_RESET_Y = BLUE_RESET_Y;
            TELEOP_RESET_HEADING_DEG = BLUE_RESET_HEADING_DEG;

            return;
        }

        allianceLabel = "UNKNOWN - DEFAULT BLUE";

        TELEOP_GOAL_X = BLUE_GOAL_X;
        TELEOP_GOAL_Y = BLUE_GOAL_Y;

        TELEOP_RESET_X = BLUE_RESET_X;
        TELEOP_RESET_Y = BLUE_RESET_Y;
        TELEOP_RESET_HEADING_DEG = BLUE_RESET_HEADING_DEG;
    }

    private void driveRobot() {
        double forward = -gamepad1.left_stick_y * DRIVE_SPEED;
        double strafe = -gamepad1.left_stick_x * DRIVE_SPEED;
        double turn = -gamepad1.right_stick_x * DRIVE_SPEED;

        if (isCollectIntakeActive()) {
            turn *= INTAKE_TURN_MULTIPLIER;
        }

        if (isFeedRequested()) {
            forward *= FEED_DRIVE_MULTIPLIER;
            strafe *= FEED_DRIVE_MULTIPLIER;
            turn *= FEED_DRIVE_MULTIPLIER;
        }

        follower.setTeleOpDrive(forward, strafe, turn);
    }

    private void handleAutoShootMoveControls() {
        boolean currentCircle = gamepad1.b;
        boolean currentCross = gamepad1.a;

        if (currentCircle && !previousCircle) {
            startAutoShootMove();
        }

        if (currentCross && !previousCross) {
            cancelAutoShootMove();
        }

        previousCircle = currentCircle;
        previousCross = currentCross;
    }

    private void startAutoShootMove() {
        Pose currentPose = follower.getPose();

        if (currentPose == null) {
            return;
        }

        Pose shootPose = getAutoShootPose();

        activeAutoShootPath = follower.pathBuilder()
                .addPath(new BezierLine(currentPose, shootPose))
                .setHeadingInterpolation(mostlyTangentThenFinalHeading(shootPose.getHeading()))
                .setConstraints(AUTO_SHOOT_MOVE_CONSTRAINTS)
                .build();

        autoShootMoveActive = true;
        autoAimMode = true;

        autoFireSequenceActive = false;
        autoFireStartTime = -1.0;


        applyTeleOpTurretOffset();
        updateTurretTargetFromTeleOpGoal();

        follower.setMaxPower(AUTO_SHOOT_MOVE_POWER);
        follower.followPath(activeAutoShootPath);
    }



    private void finishAutoShootMove() {
        autoShootMoveActive = false;
        activeAutoShootPath = null;

        PoseStorage.setPose(follower.getPose());

        follower.setMaxPower(1.0);
        follower.startTeleopDrive();
        follower.setTeleOpDrive(0.0, 0.0, 0.0);

        shooterEnabled = true;
        autoAimMode = true;

        autoFireSequenceActive = true;
        autoFireStartTime = -1.0;
    }



    private void cancelAutoShootMove() {
        if (!autoShootMoveActive) {
            return;
        }

        autoShootMoveActive = false;
        activeAutoShootPath = null;

        autoFireSequenceActive = false;
        autoFireStartTime = -1.0;


        follower.setMaxPower(1.0);
        follower.startTeleopDrive();
        follower.setTeleOpDrive(0.0, 0.0, 0.0);
    }
    private void handleAutoFireSequence() {

        if (!autoFireSequenceActive) {
            return;
        }

        boolean shooterReady =
                outtake.isAtSpeed(AUTO_FIRE_READY_THRESHOLD);

        if (autoFireStartTime < 0.0) {

            if (!shooterReady) {
                return;
            }

            autoFireStartTime = getRuntime();
        }

        double elapsed =
                getRuntime() - autoFireStartTime;

        if (elapsed < AUTO_FIRE_DURATION_SEC) {

            robotHardware.release();

            if (farZoneActive) {
                intake.intake(
                        FAR_ZONE_FEEDER_POWER,
                        FAR_ZONE_FEEDER_POWER
                );
            } else {
                intake.intake(
                        SHOOT_INTAKE_LEFT_POWER,
                        SHOOT_INTAKE_RIGHT_POWER
                );
            }

            return;
        }

        robotHardware.block();
        intake.intakeStop();

        autoFireSequenceActive = false;
    }
    private HeadingInterpolator mostlyTangentThenFinalHeading(double finalHeadingRadians) {
        double tangentUntil = clamp(AUTO_SHOOT_TANGENT_UNTIL_T, 0.0, 1.0);

        return HeadingInterpolator.piecewise(
                new HeadingInterpolator.PiecewiseNode(
                        0.0,
                        tangentUntil,
                        HeadingInterpolator.tangent
                ),
                new HeadingInterpolator.PiecewiseNode(
                        tangentUntil,
                        1.0,
                        HeadingInterpolator.constant(finalHeadingRadians)
                )
        );
    }

    private Pose getAutoShootPose() {
        if (PoseStorage.isRed()) {
            return new Pose(
                    RED_AUTO_SHOOT_X,
                    RED_AUTO_SHOOT_Y,
                    Math.toRadians(RED_AUTO_SHOOT_HEADING_DEG)
            );
        }

        return new Pose(
                BLUE_AUTO_SHOOT_X,
                BLUE_AUTO_SHOOT_Y,
                Math.toRadians(BLUE_AUTO_SHOOT_HEADING_DEG)
        );
    }

    private void handleTurretModeControls() {
        boolean currentLeftBumper = gamepad1.left_bumper;
        boolean currentDpadUp = gamepad1.dpad_up;

        if (currentLeftBumper && !previousLeftBumper) {
            autoAimMode = !autoAimMode;

            if (!autoAimMode) {
                turret.setForward();
            }
        }

        if (currentDpadUp && !previousG1DpadUp) {
            autoAimMode = true;
            updateTurretTargetFromTeleOpGoal();
        }

        previousLeftBumper = currentLeftBumper;
        previousG1DpadUp = currentDpadUp;
    }

    private void updateTurretAim(Pose currentPose) {
        if (autoAimMode) {
            turret.aimTurret(
                    currentPose,
                    estimatedFieldVelocityX,
                    estimatedFieldVelocityY
            );
        } else {
            turret.setForward();
        }
    }

    private void handleGamepad2TurretOffsetControls() {
        boolean currentG2DpadLeft = gamepad2.dpad_left;
        boolean currentG2DpadRight = gamepad2.dpad_right;
        boolean currentG2Square = gamepad2.x;

        if (currentG2DpadLeft && !previousG2DpadLeft) {
            TELEOP_TURRET_AIM_OFFSET -= TELEOP_TURRET_AIM_OFFSET_STEP;
            TELEOP_TURRET_AIM_OFFSET = clamp(
                    TELEOP_TURRET_AIM_OFFSET,
                    TELEOP_TURRET_AIM_OFFSET_MIN,
                    TELEOP_TURRET_AIM_OFFSET_MAX
            );
        }

        if (currentG2DpadRight && !previousG2DpadRight) {
            TELEOP_TURRET_AIM_OFFSET += TELEOP_TURRET_AIM_OFFSET_STEP;
            TELEOP_TURRET_AIM_OFFSET = clamp(
                    TELEOP_TURRET_AIM_OFFSET,
                    TELEOP_TURRET_AIM_OFFSET_MIN,
                    TELEOP_TURRET_AIM_OFFSET_MAX
            );
        }

        if (currentG2Square && !previousG2Square) {
            TELEOP_TURRET_AIM_OFFSET = 0.0;
        }

        previousG2DpadLeft = currentG2DpadLeft;
        previousG2DpadRight = currentG2DpadRight;
        previousG2Square = currentG2Square;
    }

    private void applyTeleOpTurretOffset() {
        Turret.AIM_OFFSET = TELEOP_TURRET_AIM_OFFSET;
    }

    private void handleShooterControls() {
        boolean currentSquare = gamepad1.x;
        boolean currentTriangle = gamepad1.y;
        boolean currentG2Triangle = gamepad2.y;

        if (currentSquare && !previousSquare) {
            shooterEnabled = true;
        }

        boolean gamepad1TrianglePressed = currentTriangle && !previousTriangle;
        boolean gamepad2TrianglePressed = currentG2Triangle && !previousG2Triangle;

        if (gamepad1TrianglePressed || gamepad2TrianglePressed) {
            resetShooterIntakeHoodAndTurret();
        }

        previousSquare = currentSquare;
        previousTriangle = currentTriangle;
        previousG2Triangle = currentG2Triangle;
    }

    private void resetShooterIntakeHoodAndTurret() {
        shooterEnabled = false;
        autoAimMode = false;
        autoShootMoveActive = false;
        activeAutoShootPath = null;
        farZoneActive = false;

        outtake.stopOuttake();
        intake.intakeStop();

        autoFireSequenceActive = false;
        autoFireStartTime = -1.0;

        robotHardware.reset_all();

        turret.setForward();

        follower.startTeleopDrive();
        follower.setTeleOpDrive(0.0, 0.0, 0.0);
    }

    private void handlePoseReset() {
        boolean currentDpadRight = gamepad1.dpad_right;

        if (currentDpadRight && !previousG1DpadRight) {
            Pose resetPose = getTeleOpResetPose();

            autoShootMoveActive = false;
            activeAutoShootPath = null;

            follower.startTeleopDrive();
            follower.setPose(resetPose);
            PoseStorage.setPose(resetPose);

            resetVelocityEstimate(resetPose);

            autoAimMode = true;
            updateTurretTargetFromTeleOpGoal();
        }

        previousG1DpadRight = currentDpadRight;
    }

    private void updateHoodRegressionAlwaysOn(double distCM) {
        if (farZoneActive) {
            robotHardware.linearHoodRegression(FAR_ZONE_HOOD_DISTANCE_CM);
        } else {
            robotHardware.linearHoodRegression(distCM);
        }
    }

    private void updateShooterOnlyWhenEnabled(double distCM) {
        if (shooterEnabled) {
            if (farZoneActive) {
                outtake.setFarZoneTargetTPS(FAR_ZONE_TARGET_TPS);
            } else {
                if (USE_STATIC_TARGET_TPS) {
                    outtake.setTargetTPS(STATIC_TARGET_TPS);
                } else {
                    outtake.linearRegression(distCM);
                }
            }
        } else {
            outtake.stopOuttake();
        }
    }

    private void handleIntakeAndFeedControls() {

            if (autoFireSequenceActive) {
                return;
            }

            if (isFeedRequested() && shooterEnabled) {
            robotHardware.release();

            if (farZoneActive) {
                intake.intake(FAR_ZONE_FEEDER_POWER, FAR_ZONE_FEEDER_POWER);
            } else {
                intake.intake(SHOOT_INTAKE_LEFT_POWER, SHOOT_INTAKE_RIGHT_POWER);
            }

            return;
        }

        if (isCollectIntakeActive()) {
            robotHardware.block();
            intake.intake(COLLECT_INTAKE_LEFT_POWER, COLLECT_INTAKE_RIGHT_POWER);
            return;
        }

        robotHardware.block();
        intake.intakeStop();
    }

    private boolean isCollectIntakeActive() {
        return gamepad1.right_bumper;
    }

    private boolean isFeedRequested() {
        return gamepad1.right_trigger > SHOOT_TRIGGER_THRESHOLD;
    }

    private void updateFarZoneState(Pose robotPose) {
        if (robotPose == null) {
            farZoneActive = false;
            farZoneDistanceIn = 0.0;
            return;
        }

        farZoneDistanceIn = distanceToTriangleEdges(
                robotPose.getX(),
                robotPose.getY()
        );

        double effectiveDistance =
                farZoneDistanceIn - ROBOT_RADIUS_IN;

        if (!farZoneActive &&
                effectiveDistance <= FAR_ZONE_ENTER_DISTANCE_IN) {

            farZoneActive = true;

        } else if (farZoneActive &&
                effectiveDistance >= FAR_ZONE_EXIT_DISTANCE_IN) {

            farZoneActive = false;
        }
    }

    private double distanceToTriangleEdges(double px, double py) {
        double distanceLeftToTop = distanceToLineSegment(
                px,
                py,
                FAR_TRIANGLE_LEFT_X_IN,
                FAR_TRIANGLE_LEFT_Y_IN,
                FAR_TRIANGLE_TOP_X_IN,
                FAR_TRIANGLE_TOP_Y_IN
        );

        double distanceTopToRight = distanceToLineSegment(
                px,
                py,
                FAR_TRIANGLE_TOP_X_IN,
                FAR_TRIANGLE_TOP_Y_IN,
                FAR_TRIANGLE_RIGHT_X_IN,
                FAR_TRIANGLE_RIGHT_Y_IN
        );

        double distanceRightToLeft = distanceToLineSegment(
                px,
                py,
                FAR_TRIANGLE_RIGHT_X_IN,
                FAR_TRIANGLE_RIGHT_Y_IN,
                FAR_TRIANGLE_LEFT_X_IN,
                FAR_TRIANGLE_LEFT_Y_IN
        );

        return Math.min(
                distanceLeftToTop,
                Math.min(distanceTopToRight, distanceRightToLeft)
        );
    }

    private double distanceToLineSegment(
            double px,
            double py,
            double ax,
            double ay,
            double bx,
            double by
    ) {
        double abX = bx - ax;
        double abY = by - ay;

        double apX = px - ax;
        double apY = py - ay;

        double abLengthSquared = (abX * abX) + (abY * abY);

        if (abLengthSquared == 0.0) {
            return Math.hypot(px - ax, py - ay);
        }

        double t = ((apX * abX) + (apY * abY)) / abLengthSquared;
        t = clamp(t, 0.0, 1.0);

        double closestX = ax + (t * abX);
        double closestY = ay + (t * abY);

        return Math.hypot(px - closestX, py - closestY);
    }

    private void updateEstimatedFieldVelocity(Pose currentPose) {
        if (!USE_POSE_DELTA_VELOCITY || currentPose == null) {
            estimatedFieldVelocityX = 0.0;
            estimatedFieldVelocityY = 0.0;
            estimatedFieldSpeed = 0.0;
            return;
        }

        double currentTime = getRuntime();

        if (previousVelocityPose == null) {
            resetVelocityEstimate(currentPose);
            return;
        }

        double dt = currentTime - previousVelocityTime;

        if (dt <= 0.001) {
            estimatedFieldVelocityX = 0.0;
            estimatedFieldVelocityY = 0.0;
            estimatedFieldSpeed = 0.0;
            return;
        }

        double dx = currentPose.getX() - previousVelocityPose.getX();
        double dy = currentPose.getY() - previousVelocityPose.getY();

        estimatedFieldVelocityX = dx / dt;
        estimatedFieldVelocityY = dy / dt;
        estimatedFieldSpeed = Math.hypot(
                estimatedFieldVelocityX,
                estimatedFieldVelocityY
        );

        previousVelocityPose = currentPose;
        previousVelocityTime = currentTime;
    }

    private void resetVelocityEstimate(Pose pose) {
        previousVelocityPose = pose;
        previousVelocityTime = getRuntime();

        estimatedFieldVelocityX = 0.0;
        estimatedFieldVelocityY = 0.0;
        estimatedFieldSpeed = 0.0;
    }

    private Pose getTeleOpGoalPose() {
        return new Pose(
                TELEOP_GOAL_X,
                TELEOP_GOAL_Y,
                0
        );
    }

    private Pose getTeleOpResetPose() {
        return new Pose(
                TELEOP_RESET_X,
                TELEOP_RESET_Y,
                Math.toRadians(TELEOP_RESET_HEADING_DEG)
        );
    }

    private void updateTurretTargetFromTeleOpGoal() {
        turret.setTargetPose(getTeleOpGoalPose());
    }

    private double distanceToTeleOpGoalCM(Pose robotPose) {
        if (robotPose == null) {
            return 0.0;
        }

        Pose goalPose = getTeleOpGoalPose();

        double dx = goalPose.getX() - robotPose.getX();
        double dy = goalPose.getY() - robotPose.getY();

        return Math.hypot(dx, dy) * 2.54;
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private String format(String pattern, double value) {
        return String.format(Locale.US, pattern, value);
    }

    private String formatPose(Pose pose) {
        if (pose == null) {
            return "null";
        }

        return format("%.1f", pose.getX()) +
                ", " +
                format("%.1f", pose.getY()) +
                ", " +
                format("%.1f", Math.toDegrees(pose.getHeading())) +
                " deg";
    }

    private void updateTelemetry(double distCM) {
        boolean atSpeed = outtake.isAtSpeed(0.95);

        String shooterState = shooterEnabled ? "ON" : "OFF";
        String readyState = atSpeed ? "READY" : "SPIN UP";
        String turretState = autoAimMode ? "AUTO" : "FORWARD";
        String feedState = isFeedRequested() ? "FEED" : "IDLE";
        String collectState = isCollectIntakeActive() ? "COLLECT" : "IDLE";
        String farZoneState = farZoneActive ? "FAR ZONE" : "NORMAL";
        String shooterMode = farZoneActive ? "FAR FIXED" : "REGRESSION";
        String hoodMode = farZoneActive ? "FAR HOOD" : "REGRESSION HOOD";
        String autoMoveState = autoShootMoveActive ? "MOVING" : "IDLE";

        Pose currentPose = follower.getPose();
        Pose targetShootPose = getAutoShootPose();

        telemetry.addLine("===== DRIVER HUD =====");

        telemetry.addLine(
                allianceLabel +
                        " | SHOOTER:" + shooterState +
                        " | " + readyState +
                        " | AIM:" + turretState
        );

        telemetry.addLine(
                "FEED:" + feedState +
                        " | INTAKE:" + collectState +
                        " | ZONE:" + farZoneState
        );

        telemetry.addLine(
                "AUTO MOVE:" + autoMoveState +
                        " | CIRCLE:SHOOT POSE | CROSS:CANCEL"
        );

        telemetry.addLine("");

        telemetry.addLine("===== AUTO SHOOT MOVE =====");


        telemetry.addLine(
                "AUTO FIRE:" + autoFireSequenceActive +
                        " | SHOOTER READY:" +
                        outtake.isAtSpeed(AUTO_FIRE_READY_THRESHOLD)
        );

        telemetry.addLine(
                "CURRENT:" + formatPose(currentPose)
        );

        telemetry.addLine(
                "TARGET:" + formatPose(targetShootPose)
        );

        telemetry.addLine(
                "POWER:" + format("%.2f", AUTO_SHOOT_MOVE_POWER) +
                        " | BUSY:" + follower.isBusy() +
                        " | TANGENT UNTIL:" + format("%.2f", AUTO_SHOOT_TANGENT_UNTIL_T)
        );

        telemetry.addLine("");

        telemetry.addLine("===== SHOOTER / HOOD =====");

        telemetry.addLine(
                "SHOOTER:" + shooterMode +
                        " | HOOD:" + hoodMode +
                        " | DIST:" + format("%.0f", distCM) + "cm"
        );

        telemetry.addLine(
                "TPS:" + format("%.0f", Outtake.currentTPS) +
                        "/" + format("%.0f", Outtake.target) +
                        " | READY:" + atSpeed
        );

        telemetry.addLine(
                "FAR TPS:" + format("%.0f", FAR_ZONE_TARGET_TPS) +
                        " | FAR EDGE:" + format("%.1f", farZoneDistanceIn) + "in"
        );

        telemetry.addLine("");

        telemetry.addLine("===== AIMING =====");

        telemetry.addLine(
                "GOAL:" + format("%.1f", TELEOP_GOAL_X) +
                        "," + format("%.1f", TELEOP_GOAL_Y) +
                        " | TELE OFFSET:" + format("%.3f", TELEOP_TURRET_AIM_OFFSET)
        );

        telemetry.addLine(
                "ACTIVE OFFSET:" + format("%.3f", Turret.AIM_OFFSET) +
                        " | STEP:" + format("%.3f", TELEOP_TURRET_AIM_OFFSET_STEP)
        );

        telemetry.addLine(
                "OFFSET RANGE:" + format("%.3f", TELEOP_TURRET_AIM_OFFSET_MIN) +
                        " to " + format("%.3f", TELEOP_TURRET_AIM_OFFSET_MAX) +
                        " | FIELD SPEED:" + format("%.1f", estimatedFieldSpeed) + "in/s"
        );

        telemetry.addLine("");

        telemetry.addLine("===== FAR ZONE =====");
        telemetry.addData(
                "Far Zone Active",
                farZoneActive
        );
        telemetry.addLine("===== INTAKE SENSOR / LED =====");

        telemetry.addLine(
                "RAW:" + Intake.rawSensorState +
                        " | TRIGGERED:" + Intake.sensorTriggered +
                        " | LED:" + format("%.3f", Intake.lastLedPosition)
        );

        telemetry.addLine("");

        telemetry.addLine("===== DRIVE =====");

        telemetry.addLine("Circle = auto drive to alliance shoot pose");
        telemetry.addLine("Cross = cancel auto drive");

        telemetry.update();
    }
}