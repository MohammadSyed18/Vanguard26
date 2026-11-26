package org.firstinspires.ftc.teamcode.Components;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Push Pollen", group = "Autonomous")
public class PushPollen extends LinearOpMode {
    private static final double BACKWARD_POWER = 0.20;
    private static final double DRIVE_SECONDS = 1.5;

    @Override
    public void runOpMode() {
        DriveTrain drive = new DriveTrain(hardwareMap);
        drive.initialize();
        drive.leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        drive.leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        drive.rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        drive.rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        try {
            telemetry.addLine("Push Pollen: 1.5 second backward move");
            telemetry.update();
            waitForStart();
            if (!opModeIsActive()) {
                return;
            }

            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && timer.seconds() < DRIVE_SECONDS) {
                drive.TeleOpControl(false, BACKWARD_POWER, 0, 0);
                idle();
            }
        } finally {
            drive.stop();
        }
    }
}