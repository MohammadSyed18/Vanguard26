package org.firstinspires.ftc.teamcode.Components;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Both motors drive the shared shooter shaft and secondary transfer.
 * Starting either direction also moves that transfer; there is no independent feed gate.
 */
public final class Shooter {
    private final DcMotorEx first;
    private final DcMotorEx second;

    /**
     * Directions must make both motors assist the shaft in the same physical direction.
     */
    public Shooter(HardwareMap hardwareMap, String FIRST, String SECOND,
                   DcMotorSimple.Direction firstDirection, DcMotorSimple.Direction secondDirection,
                   DcMotor.ZeroPowerBehavior zeroPowerBehavior) {
        if (FIRST == null || FIRST.trim().isEmpty()
                || SECOND == null || SECOND.trim().isEmpty()
                || FIRST.equals(SECOND)
                || firstDirection == null || secondDirection == null || zeroPowerBehavior == null) {
            throw new IllegalArgumentException("Supply distinct motor names, directions, and stop behavior");
        }
        first = hardwareMap.get(DcMotorEx.class, FIRST);
        second = hardwareMap.get(DcMotorEx.class, SECOND);
        if (first == second) {
            throw new IllegalArgumentException("Shooter motors must be separate devices");
        }
        stop();
        try {
            configure(first, firstDirection, zeroPowerBehavior);
            configure(second, secondDirection, zeroPowerBehavior);
        } catch (RuntimeException error) {
            stop();
            throw error;
        }
    }

    private static void configure(DcMotorEx motor, DcMotorSimple.Direction direction,
                                  DcMotor.ZeroPowerBehavior zeroPowerBehavior) {
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(zeroPowerBehavior);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setPower(double power) {
        if (!Double.isFinite(power) || power < -1 || power > 1) {
            stop();
            throw new IllegalArgumentException("Power must be between -1 and 1");
        }
        try {
            first.setPower(power);
            second.setPower(power);
        } catch (RuntimeException error) {
            stop();
            throw error;
        }
    }

    public void stop() {
        try {
            first.setPower(0);
        } finally {
            second.setPower(0);
        }
    }

    public double getFirstPower() {
        return first.getPower();
    }

    public double getSecondPower() {
        return second.getPower();
    }

    public double getFirstTicksPerSecond() {
        return first.getVelocity();
    }

    public double getSecondTicksPerSecond() {
        return second.getVelocity();
    }
}
