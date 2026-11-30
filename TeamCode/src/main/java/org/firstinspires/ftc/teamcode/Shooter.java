
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Shooter {

    private DcMotorEx sr;
    private DcMotorEx sl;

    // ==============================
    // SHOOTER SETTINGS
    // ==============================

    private static final double TARGET_VELOCITY = 1200;
    private static final double VELOCITY_TOLERANCE = 50;

    private ElapsedTime shooterTimer = new ElapsedTime();

    private boolean shooterRunning = false;

    private double srReachTime = -1;
    private double slReachTime = -1;

    public Shooter(HardwareMap hardwareMap) {

        // ==============================
        // INITIALIZE SHOOTER MOTORS
        // ==============================

        sr = hardwareMap.get(DcMotorEx.class, "SR");
        sl = hardwareMap.get(DcMotorEx.class, "SL");

        // ==============================
        // SET MOTOR DIRECTIONS
        // ==============================

        sr.setDirection(DcMotorSimple.Direction.REVERSE);
        sl.setDirection(DcMotorSimple.Direction.FORWARD);

        // ==============================
        // SET ZERO POWER BEHAVIOR
        // ==============================

        sr.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        sl.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        // ==============================
        // ENABLE ENCODER VELOCITY CONTROL
        // ==============================

        sr.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        sl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // ==============================
        // SET PIDF
        // ==============================

        PIDFCoefficients srPIDF =
                new PIDFCoefficients(18, 0.09, 0, 12);

        PIDFCoefficients slPIDF =
                new PIDFCoefficients(18, 0.09, 0, 12);

        sr.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                srPIDF);

        sl.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                slPIDF);
    }

    // ==============================
    // SHOOTER CONTROL
    // ==============================

    public void controlShooter(boolean rightBumper) {

        if (rightBumper) {

            if (!shooterRunning) {

                shooterTimer.reset();

                srReachTime = -1;
                slReachTime = -1;

                shooterRunning = true;
            }

            // Both motors use positive target velocity.
            // Motor direction is set during initialization.

            sr.setVelocity(TARGET_VELOCITY);
            sl.setVelocity(TARGET_VELOCITY);

            // ==============================
            // CHECK SR REACH TIME
            // ==============================

            if (srReachTime < 0 &&
                    Math.abs(
                            sr.getVelocity() - TARGET_VELOCITY
                    ) <= VELOCITY_TOLERANCE) {

                srReachTime = shooterTimer.seconds();
            }

            // ==============================
            // CHECK SL REACH TIME
            // ==============================

            if (slReachTime < 0 &&
                    Math.abs(
                            sl.getVelocity() - TARGET_VELOCITY
                    ) <= VELOCITY_TOLERANCE) {

                slReachTime = shooterTimer.seconds();
            }

        } else {

            sr.setVelocity(0);
            sl.setVelocity(0);

            shooterRunning = false;
        }
    }

    // ==============================
    // CHECK BOTH SHOOTER MOTORS
    // ==============================

    public boolean isAtTargetVelocity() {

        if (!shooterRunning) {
            return false;
        }

        double srVelocity = sr.getVelocity();
        double slVelocity = sl.getVelocity();

        boolean srReady =
                Math.abs(srVelocity - TARGET_VELOCITY)
                        <= VELOCITY_TOLERANCE;

        boolean slReady =
                Math.abs(slVelocity - TARGET_VELOCITY)
                        <= VELOCITY_TOLERANCE;

        return srReady && slReady;
    }

    // ==============================
    // STOP SHOOTER
    // ==============================

    public void stopShooter() {

        sr.setVelocity(0);
        sl.setVelocity(0);

        shooterRunning = false;
    }

    // ==============================
    // GETTERS
    // ==============================

    public double getTargetVelocity() {
        return TARGET_VELOCITY;
    }

    public double getSRVelocity() {
        return sr.getVelocity();
    }

    public double getSLVelocity() {
        return sl.getVelocity();
    }

    public double getSRReachTime() {
        return srReachTime;
    }

    public double getSLReachTime() {
        return slReachTime;
    }

    public double getElapsedTime() {
        return shooterTimer.seconds();
    }

    public boolean isShooterRunning() {
        return shooterRunning;
    }
}
