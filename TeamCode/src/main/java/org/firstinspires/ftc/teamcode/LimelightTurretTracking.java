
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

public class LimelightTurretTracking {

    // ==============================
    // TURRET MOTOR SETTINGS
    // ==============================

    private static final double TURRET_POWER = 0.70;

    // Encoder barriers: -180 to +180 degrees
    private static final int MIN_TICKS = -1189;
    private static final int MAX_TICKS = 1189;

    private static final double TICKS_PER_REV = 2378.0;

    // ==============================
    // LIMELIGHT SETTINGS
    // ==============================

    private static final int PIPELINE = 0;
    private static final double KP = 0.035;
    private static final double MAX_POWER = 0.70;
    private static final double DEADBAND_DEG = 1.5;
    private static final double MAX_STALENESS_MS = 250.0;
    private static final double TURN_SIGN = -1.0;

    private final Limelight3A limelight;
    private final DcMotor turret;

    private boolean trackingEnabled = false;
    private boolean tagDetected = false;

    private boolean encoderCalibrated = false;

    private double tx = 0;
    private double trackingPower = 0;

    // ==============================
    // CONSTRUCTOR
    // ==============================

    public LimelightTurretTracking(HardwareMap hardwareMap) {

        limelight = hardwareMap.get(
                Limelight3A.class, "limelight");

        turret = hardwareMap.get(
                DcMotor.class, "turret");

        turret.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        turret.setPower(0);
        turret.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        limelight.pipelineSwitch(PIPELINE);
    }

    // ==============================
    // RESET ENCODER AT STARTING 0°
    // ==============================

    public void resetEncoder() {

        turret.setPower(0);

        turret.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        turret.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        encoderCalibrated = true;
    }

    // ==============================
    // ENCODER BARRIER CONDITION
    // ==============================

    private void setLimitedPower(double power) {

        // Prevent movement until encoder is calibrated
        if (!encoderCalibrated) {
            turret.setPower(0);
            return;
        }

        int currentTicks = turret.getCurrentPosition();

        // Positive direction barrier
        if (currentTicks >= MAX_TICKS && power > 0) {
            power = 0;
        }

        // Negative direction barrier
        if (currentTicks <= MIN_TICKS && power < 0) {
            power = 0;
        }

        turret.setPower(power);
    }

    // ==============================
    // MANUAL TURRET CONTROL
    // ==============================

    public void controlTurret(
            boolean dpadLeft,
            boolean dpadRight) {

        // Manual control only when tracking disabled
        if (trackingEnabled) {
            return;
        }

        double power = 0;

        // Original manual motor directions
        if (dpadLeft && !dpadRight) {

            power = TURRET_POWER;

        } else if (dpadRight && !dpadLeft) {

            power = -TURRET_POWER;
        }

        // Apply encoder barrier
        setLimitedPower(power);
    }

    // ==============================
    // START LIMELIGHT
    // ==============================

    public void start() {
        limelight.start();
    }

    // ==============================
    // UPDATE APRILTAG TRACKING
    // ==============================

    public void update() {

        LLResult result = limelight.getLatestResult();

        tagDetected = result != null
                && result.isValid()
                && result.getPipelineIndex() == PIPELINE
                && result.getStaleness() <= MAX_STALENESS_MS
                && result.getFiducialResults() != null
                && !result.getFiducialResults().isEmpty();

        tx = 0;
        trackingPower = 0;

        if (tagDetected) {

            tx = result.getTx();

            if (Math.abs(tx) > DEADBAND_DEG) {

                trackingPower = Range.clip(
                        TURN_SIGN * KP * tx,
                        -MAX_POWER,
                        MAX_POWER);
            }
        }

        // Apply barrier during automatic tracking
        if (trackingEnabled) {

            setLimitedPower(trackingPower);
        }
    }

    // ==============================
    // ENABLE TRACKING
    // ==============================

    public void enableTracking() {

        if (tagDetected && encoderCalibrated) {

            trackingEnabled = true;
        }
    }

    // ==============================
    // DISABLE TRACKING
    // ==============================

    public void disableTracking() {

        trackingEnabled = false;
        trackingPower = 0;

        turret.setPower(0);
    }

    // ==============================
    // GETTERS
    // ==============================

    public boolean isTrackingEnabled() {
        return trackingEnabled;
    }

    public boolean isTagDetected() {
        return tagDetected;
    }

    public double getTx() {
        return tx;
    }

    public double getTrackingPower() {
        return trackingPower;
    }

    public int getCurrentTicks() {
        return turret.getCurrentPosition();
    }

    public double getCurrentAngle() {
        return getCurrentTicks() * 360.0 / TICKS_PER_REV;
    }

    public double getPower() {
        return turret.getPower();
    }

    // ==============================
    // STOP TURRET
    // ==============================

    public void stopTurret() {
        turret.setPower(0);
    }

    // ==============================
    // STOP LIMELIGHT + TURRET
    // ==============================

    public void stop() {

        trackingEnabled = false;
        trackingPower = 0;

        turret.setPower(0);
        limelight.stop();
    }
}
