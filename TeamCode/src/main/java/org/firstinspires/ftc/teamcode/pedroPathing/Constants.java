package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PredictiveBrakingCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {


    public static PIDFCoefficients headingCoefficients =
            new PIDFCoefficients(0.8, 0, 0.002, 0.025);

    public static PIDFCoefficients secondaryHeadingCoefficients =
            new PIDFCoefficients(0.8, 0, 0.005, 0.025);

    /*
     * Predictive braking
     *
     * If robot still overshoots:
     * - increase the second value slightly
     * - increase the third value slightly
     *
     * If robot brakes too early / stops short:
     * - decrease the second value slightly
     * - decrease the third value slightly
     */
    public static PredictiveBrakingCoefficients predictiveBrakingCoefficients =
            new PredictiveBrakingCoefficients(
                    0.05,
                    0.06177067553833598,
                    0.002046302556539832
            );

    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(16)
            .forwardZeroPowerAcceleration(-32.15143312578543)
            .lateralZeroPowerAcceleration(-71.2695437782977)
            .headingPIDFCoefficients(headingCoefficients)
            .secondaryHeadingPIDFCoefficients(secondaryHeadingCoefficients)
            .predictiveBrakingCoefficients(predictiveBrakingCoefficients)
            .centripetalScaling(0)
            .holdPointHeadingScaling(1);

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .rightFrontMotorName("frontRight")
            .rightRearMotorName("backRight")
            .leftRearMotorName("backLeft")
            .leftFrontMotorName("frontLeft")
            .leftFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .leftRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .xVelocity(79.89137039785311)
            .yVelocity(55.52848515548105);

    public static PinpointConstants localizerConstants = new PinpointConstants()
            .forwardPodY(-5.9)
            .strafePodX(0)
            .distanceUnit(DistanceUnit.MM)
            .hardwareMapName("pinpoint")
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD);

    public static PathConstraints pathConstraints = new PathConstraints(
            0.95,
            0.5,
            0.5,
            0.03,
            40,
            1,
            10,
            1
    );

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .build();
    }
}