
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.Components.DriveTrain;
import org.firstinspires.ftc.teamcode.Components.Constants;
import org.firstinspires.ftc.teamcode.Components.TurretHood;

@TeleOp(name = "TestTeleOp1")
public class TestTeleOp1 extends LinearOpMode {

    private DriveTrain drivetrain;
    private TurretHood hood;

    @Override
    public void runOpMode() {

        // ----------------------------
        // INITIALIZE DRIVETRAIN
        // ----------------------------
        drivetrain = new DriveTrain(hardwareMap);
        drivetrain.initialize();
        hood = new TurretHood(hardwareMap);
        // Match the robot-specific wheel directions used by the park-only OpModes.
        drivetrain.leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        drivetrain.leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        drivetrain.rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        drivetrain.rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addLine("DRIVETRAIN READY");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // ----------------------------
            // MECANUM DRIVING
            // ----------------------------

            // Forward / backward
            double movement = gamepad1.left_stick_y;

            // Left / right strafing
            double strafe = -gamepad1.left_stick_x;

            // Rotation
            double rotation = gamepad1.right_stick_x;

            drivetrain.TeleOpControl(
                    false,
                    movement,
                    rotation,
                    strafe
            );

            double triggerCommand =
                    gamepad1.left_trigger - gamepad1.right_trigger;
            drivetrain.shooter.setPower(
                    Math.abs(triggerCommand) <= Constants.SHOOTER_TRIGGER_DEADBAND
                            ? 0
                            : triggerCommand * Constants.SHOOTER_TELEOP_MAX_POWER);

            if (gamepad1.triangle) {
                hood.setPosition(Constants.HOOD_TRIANGLE_POSITION);
            } else if (gamepad1.circle) {
                hood.setPosition(Constants.HOOD_CIRCLE_POSITION);
            } else if (gamepad1.square) {
                hood.setPosition(Constants.HOOD_SQUARE_POSITION);
            } else if (gamepad1.cross) {
                hood.setPosition(Constants.HOOD_X_POSITION);
            }

            // ----------------------------
            // TELEMETRY
            // ----------------------------

            telemetry.addLine("=== DRIVE INPUTS ===");

            telemetry.addData(
                    "Movement",
                    movement
            );

            telemetry.addData(
                    "Strafe",
                    strafe
            );

            telemetry.addData(
                    "Rotation",
                    rotation
            );
            telemetry.addData("Hood Servo Position", hood.getPosition());

            telemetry.addLine("=== MOTOR POWERS ===");

            telemetry.addData(
                    "Left Front",
                    drivetrain.getLeftFrontPower()
            );

            telemetry.addData(
                    "Left Back",
                    drivetrain.getLeftBackPower()
            );

            telemetry.addData(
                    "Right Front",
                    drivetrain.getRightFrontPower()
            );

            telemetry.addData(
                    "Right Back",
                    drivetrain.getRightBackPower()
            );

            telemetry.update();
        }

        drivetrain.stop();
    }
}
