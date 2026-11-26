package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.teamcode.Components.DriveTrain;

@TeleOp(name = "Basic TeleOp", group = "Drive")
public class BasicTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() {
        DriveTrain drive = new DriveTrain(hardwareMap);
        drive.initialize();
        // Match the robot-specific wheel directions used by the park-only OpModes.
        drive.leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        drive.leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        drive.rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        drive.rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        waitForStart();

        try {
            while (opModeIsActive()) {
                // left stick moves, right stick turns
                drive.TeleOpControl(
                        gamepad1.left_bumper,
                        gamepad1.left_stick_y,
                        gamepad1.right_stick_x,
                        gamepad1.left_stick_x
                );

                idle();
            }
        } finally {
            drive.stop();
        }
    }
}
