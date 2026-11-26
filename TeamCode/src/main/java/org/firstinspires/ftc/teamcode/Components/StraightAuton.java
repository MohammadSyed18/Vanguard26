package org.firstinspires.ftc.teamcode.Components;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Straight Auton Test", group = "Autonomous")
public class StraightAuton extends LinearOpMode {
    private static final double FORWARD_POWER = 0.4;
    private static final double DRIVE_SECONDS = 2.00;

    @Override
    public void runOpMode() {
        DriveTrain drive = new DriveTrain(hardwareMap);
        drive.initialize();
        drive.leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        drive.leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        drive.rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        drive.rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        try {
            telemetry.addLine("Straight Auton Test: short forward move");
            telemetry.update();
            waitForStart();
            if (!opModeIsActive()) {
                return;
            }

            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && timer.seconds() < DRIVE_SECONDS) {
                drive.TeleOpControl(false, -FORWARD_POWER, 0, 0);
                idle();
            }
        } finally {
            drive.stop();
        }
    }
}
