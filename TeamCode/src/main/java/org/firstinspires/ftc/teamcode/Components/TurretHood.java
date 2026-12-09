package org.firstinspires.ftc.teamcode.Components;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/** Positional servo presets for adjusting the turret hood. */
public final class TurretHood {
    private final Servo servo;

    public TurretHood(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, Constants.TURRET_HOOD_SERVO_NAME);
    }

    public void setPosition(double position) {
        if (!Double.isFinite(position) || position < 0 || position > 1) {
            throw new IllegalArgumentException("Hood servo position must be between 0 and 1");
        }
        servo.setPosition(position);
    }

    public double getPosition() {
        return servo.getPosition();
    }
}
