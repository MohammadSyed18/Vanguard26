package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.Components.DriveTrain;
import org.firstinspires.ftc.teamcode.Components.Constants;
import org.firstinspires.ftc.teamcode.Components.TurretHood;

@TeleOp(name = "Basic TeleOp", group = "Drive")
public class BasicTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() {
        DriveTrain drive = new DriveTrain(hardwareMap);
        drive.initialize();
        TurretHood hood = new TurretHood(hardwareMap);

        waitForStart();

        try {
            while (opModeIsActive()) {
                // left stick moves, right stick turns
                drive.TeleOpControl(
                        gamepad1.left_bumper,
                        -gamepad1.left_stick_y,
                        gamepad1.right_stick_x,
                        gamepad1.left_stick_x
                );

                // Left trigger spins FIRST and SECOND forward.
                // Right trigger spins both motors backward.
                double triggerCommand =
                        gamepad1.left_trigger - gamepad1.right_trigger;
                drive.shooter.setPower(
                        Math.abs(triggerCommand) <= Constants.SHOOTER_TRIGGER_DEADBAND
                                ? 0
                                : triggerCommand * Constants.SHOOTER_TELEOP_MAX_POWER);

                // Press a face button to select its hood preset. Adjust the preset values
                // in Constants.java in tiny increments after checking the linkage safely.
                if (gamepad1.triangle) {
                    hood.setPosition(Constants.HOOD_TRIANGLE_POSITION);
                } else if (gamepad1.circle) {
                    hood.setPosition(Constants.HOOD_CIRCLE_POSITION);
                } else if (gamepad1.square) {
                    hood.setPosition(Constants.HOOD_SQUARE_POSITION);
                } else if (gamepad1.cross) {
                    hood.setPosition(Constants.HOOD_X_POSITION);
                }

                telemetry.addData("Shooter FIRST Power", drive.shooter.getFirstPower());
                telemetry.addData("Shooter SECOND Power", drive.shooter.getSecondPower());
                telemetry.addData("FIRST Velocity", drive.shooter.getFirstTicksPerSecond());
                telemetry.addData("SECOND Velocity", drive.shooter.getSecondTicksPerSecond());
                telemetry.addData("Hood Servo Position", hood.getPosition());
                telemetry.update();

                idle();
            }
        } finally {
            drive.stop();
        }
    }
}
