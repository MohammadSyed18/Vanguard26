
package org.firstinspires.ftc.teamcode.Components;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.ftc.localization.Encoder;
import com.pedropathing.ftc.localization.constants.DriveEncoderConstants;
public class Constants {

    public static final String SHOOTER_FIRST_MOTOR_NAME = "FIRST";
    public static final String SHOOTER_SECOND_MOTOR_NAME = "SECOND";
    public static final DcMotorSimple.Direction SHOOTER_FIRST_DIRECTION =
            DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction SHOOTER_SECOND_DIRECTION =
            DcMotorSimple.Direction.REVERSE;
    public static final com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior SHOOTER_ZERO_POWER_BEHAVIOR =
            com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.FLOAT;
    public static final double SHOOTER_TRIGGER_DEADBAND = 0.05;
    public static final double SHOOTER_TELEOP_MAX_POWER = 0.72;

    public static final String TURRET_HOOD_SERVO_NAME = "hoodServo";
    // Small, closely spaced starting presets. Adjust these after safely testing the linkage.
    // Servo positions are absolute values from 0.0 to 1.0, not physical angles.
    public static final double HOOD_TRIANGLE_POSITION = 0.5;
    public static final double HOOD_CIRCLE_POSITION = 0.55;
    public static final double HOOD_SQUARE_POSITION = 0.6;
    public static final double HOOD_X_POSITION = 0.65;

    // BIOBUZZ autonomous tuning. Field units are inches; headings are radians.
    public static final double BIOBUZZ_FIELD_SIZE_IN = 144.0;
    // Conservative 18-inch starting footprint; change to the robot's actual width/length.
    public static final double BIOBUZZ_ROBOT_WIDTH_IN = 18.0;
    public static final double BIOBUZZ_ROBOT_LENGTH_IN = 18.0;
    public static final double BIOBUZZ_LOADING_ZONE_WIDTH_IN = 23.0;
    public static final double BIOBUZZ_LOADING_ZONE_DEPTH_IN = 11.0;

    public static final double BIOBUZZ_AUTO_DURATION_SECONDS = 30.0;
    // Stop shooting by this time to leave a large driving reserve for the park path.
    public static final double BIOBUZZ_AUTO_PARK_START_SECONDS = 18.0;
    public static final double BIOBUZZ_AUTO_PARK_TIMEOUT_SECONDS = 10.5;
    public static final double BIOBUZZ_AUTO_STOP_MARGIN_SECONDS = 0.25;
    public static final double BIOBUZZ_AUTO_DRIVE_TO_SHOOT_TIMEOUT_SECONDS = 7.0;

    // Both alliances start at their side wall, clear of the diagonally opposite Loading Zone.
    public static final double BIOBUZZ_AUTO_RED_START_X_IN = BIOBUZZ_ROBOT_LENGTH_IN / 2.0;
    public static final double BIOBUZZ_AUTO_RED_START_Y_IN = 72.0;
    public static final double BIOBUZZ_AUTO_RED_START_HEADING = 0.0;
    public static final double BIOBUZZ_AUTO_BLUE_START_X_IN =
            BIOBUZZ_FIELD_SIZE_IN - BIOBUZZ_ROBOT_LENGTH_IN / 2.0;
    public static final double BIOBUZZ_AUTO_BLUE_START_Y_IN = BIOBUZZ_AUTO_RED_START_Y_IN;
    public static final double BIOBUZZ_AUTO_BLUE_START_HEADING = Math.PI;

    // Approximate Hive centers from the official field drawing; calibrate these poses on-field.
    public static final double BIOBUZZ_AUTO_RED_HIVE_X_IN = 60.0;
    public static final double BIOBUZZ_AUTO_RED_HIVE_Y_IN = 72.0;
    public static final double BIOBUZZ_AUTO_BLUE_HIVE_X_IN = 84.0;
    public static final double BIOBUZZ_AUTO_BLUE_HIVE_Y_IN = 72.0;
    public static final double BIOBUZZ_AUTO_RED_SHOOT_X_IN = 36.0;
    public static final double BIOBUZZ_AUTO_RED_SHOOT_Y_IN = 72.0;
    public static final double BIOBUZZ_AUTO_RED_SHOOT_HEADING =
            Math.atan2(BIOBUZZ_AUTO_RED_HIVE_Y_IN - BIOBUZZ_AUTO_RED_SHOOT_Y_IN,
                    BIOBUZZ_AUTO_RED_HIVE_X_IN - BIOBUZZ_AUTO_RED_SHOOT_X_IN);
    public static final double BIOBUZZ_AUTO_BLUE_SHOOT_X_IN =
            BIOBUZZ_FIELD_SIZE_IN - BIOBUZZ_AUTO_RED_SHOOT_X_IN;
    public static final double BIOBUZZ_AUTO_BLUE_SHOOT_Y_IN = BIOBUZZ_AUTO_RED_SHOOT_Y_IN;
    public static final double BIOBUZZ_AUTO_BLUE_SHOOT_HEADING =
            Math.atan2(BIOBUZZ_AUTO_BLUE_HIVE_Y_IN - BIOBUZZ_AUTO_BLUE_SHOOT_Y_IN,
                    BIOBUZZ_AUTO_BLUE_HIVE_X_IN - BIOBUZZ_AUTO_BLUE_SHOOT_X_IN);

    // The official Loading Zones are opposite corners, so park poses are NOT x-mirrors.
    public static final double BIOBUZZ_AUTO_RED_PARK_X_IN = BIOBUZZ_ROBOT_LENGTH_IN / 2.0;
    public static final double BIOBUZZ_AUTO_RED_PARK_Y_IN =
            BIOBUZZ_FIELD_SIZE_IN - BIOBUZZ_ROBOT_WIDTH_IN / 2.0 - 3.0;
    public static final double BIOBUZZ_AUTO_RED_PARK_HEADING = 0.0;
    public static final double BIOBUZZ_AUTO_BLUE_PARK_X_IN =
            BIOBUZZ_FIELD_SIZE_IN - BIOBUZZ_ROBOT_LENGTH_IN / 2.0;
    public static final double BIOBUZZ_AUTO_BLUE_PARK_Y_IN =
            BIOBUZZ_ROBOT_WIDTH_IN / 2.0 + 3.0;
    public static final double BIOBUZZ_AUTO_BLUE_PARK_HEADING = Math.PI;

    public static final int BIOBUZZ_AUTO_PRELOAD_COUNT = 4;
    // Open-loop shooter power, then confirm measured encoder speed before feeding.
    public static final double BIOBUZZ_AUTO_SHOOTER_POWER = 0.8;
    public static final double BIOBUZZ_AUTO_SHOOTER_TARGET_TPS = 2200.0;
    public static final double BIOBUZZ_AUTO_SHOOTER_TOLERANCE_TPS = 300.0;
    public static final double BIOBUZZ_AUTO_SPINUP_TIMEOUT_SECONDS = 3.5;
    public static final double BIOBUZZ_AUTO_FEED_SECONDS = 0.35;
    public static final double BIOBUZZ_AUTO_RECOVERY_TIMEOUT_SECONDS = 0.8;

    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(9.1);

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .rightFrontMotorName("rightFront")
            .rightRearMotorName("rightBack")
            .leftRearMotorName("leftBack")
            .leftFrontMotorName("leftFront")
            .leftFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .leftRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.REVERSE);
    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static DriveEncoderConstants localizerConstants =
            new DriveEncoderConstants()
                    .rightFrontMotorName("rightFront")
                    .rightRearMotorName("rightBack")
                    .leftRearMotorName("leftBack")
                    .leftFrontMotorName("leftFront")
                    .leftFrontEncoderDirection(Encoder.FORWARD)
                    .leftRearEncoderDirection(Encoder.FORWARD)
                    .rightFrontEncoderDirection(Encoder.FORWARD)
                    // This motor is reversed above, so reverse its encoder multiplier too.
                    .rightRearEncoderDirection(Encoder.REVERSE);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .driveEncoderLocalizer(localizerConstants)
                .build();
    }

}
