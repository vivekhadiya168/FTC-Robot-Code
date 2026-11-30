
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Turret_Angle_Test")
public class Turret_Angle_Test extends LinearOpMode {

    private DcMotor turret;

    // Measured: 2378 ticks per turret revolution
    private static final double TICKS_PER_REV = 2378.0;
    private static final double TICKS_PER_DEGREE =
            TICKS_PER_REV / 360.0;

    // Allowed range: -180 to +180 degrees
    private static final int MIN_TICKS = -1189;
    private static final int MAX_TICKS = 1189;

    private static final double MANUAL_POWER = 0.50;
    private static final double AUTO_POWER = 0.50;

    private static final int POSITION_TOLERANCE = 5;

    private int targetTicks = 0;
    private boolean autoMode = false;

    // Previous button states for one press = one command
    private boolean previousX = false;
    private boolean previousY = false;
    private boolean previousB = false;
    private boolean previousA = false;

    private int clampTicks(int ticks) {
        return Math.max(MIN_TICKS,
                Math.min(MAX_TICKS, ticks));
    }

    private int angleToTicks(double angle) {
        return clampTicks(
                (int) Math.round(angle * TICKS_PER_DEGREE));
    }

    private void moveToTicks(int ticks) {

        targetTicks = clampTicks(ticks);
        autoMode = true;

        turret.setTargetPosition(targetTicks);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(AUTO_POWER);
    }

    private void manualControl(double power) {

        autoMode = false;

        if (turret.getMode() !=
                DcMotor.RunMode.RUN_WITHOUT_ENCODER) {

            turret.setPower(0);
            turret.setMode(
                    DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        turret.setPower(power);
    }

    @Override
    public void runOpMode() {

        turret = hardwareMap.get(
                DcMotor.class, "turret");

        turret.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        turret.setPower(0);

        // Physically align turret to forward zero first
        turret.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        turret.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("Turret Angle Test Ready");
        telemetry.addLine("Range: -180 to +180 degrees");
        telemetry.addLine("Align turret to 0 before INIT");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            int currentTicks = turret.getCurrentPosition();

            // Detect new button presses
            boolean xPressed =
                    gamepad1.x && !previousX;
            boolean yPressed =
                    gamepad1.y && !previousY;
            boolean bPressed =
                    gamepad1.b && !previousB;
            boolean aPressed =
                    gamepad1.a && !previousA;

            // Manual control has priority
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;

            if (left || right) {

                double power = 0;

                // Assumption: positive power increases ticks
                if (right && !left &&
                        currentTicks < MAX_TICKS) {
                    power = MANUAL_POWER;
                }
                else if (left && !right &&
                        currentTicks > MIN_TICKS) {
                    power = -MANUAL_POWER;
                }

                manualControl(power);

            } else if (bPressed) {

                moveToTicks(angleToTicks(-90));

            } else if (yPressed) {

                moveToTicks(angleToTicks(0));

            } else if (xPressed) {

                moveToTicks(angleToTicks(90));

            } else if (aPressed) {

                // Select endpoint from ACTUAL position
                if (currentTicks >= 0) {
                    moveToTicks(MAX_TICKS);
                } else {
                    moveToTicks(MIN_TICKS);
                }

            } else if (!autoMode) {

                // Stop manual motor on release
                manualControl(0);
            }

            // Stop automatic movement at target
            if (autoMode) {

                int error = targetTicks -
                        turret.getCurrentPosition();

                if (Math.abs(error) <=
                        POSITION_TOLERANCE) {

                    turret.setPower(0);
                    turret.setMode(
                            DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    autoMode = false;
                }
            }

            // Save button states
            previousX = gamepad1.x;
            previousY = gamepad1.y;
            previousB = gamepad1.b;
            previousA = gamepad1.a;

            // Live telemetry
            int ticks = turret.getCurrentPosition();
            double angle = ticks / TICKS_PER_DEGREE;

            telemetry.addData("Encoder Ticks", ticks);
            telemetry.addData("Turret Angle", "%.2f", angle);
            telemetry.addData("Target Ticks", targetTicks);
            telemetry.addData("Target Angle", "%.2f",
                    targetTicks / TICKS_PER_DEGREE);
            telemetry.addData("Motor Power",
                    turret.getPower());

            telemetry.addData("Mode",
                    autoMode ? "AUTO" : "MANUAL");

            telemetry.addData("Position Error",
                    targetTicks - ticks);

            if (ticks >= MAX_TICKS) {
                telemetry.addLine("POSITIVE LIMIT");
            }
            else if (ticks <= MIN_TICKS) {
                telemetry.addLine("NEGATIVE LIMIT");
            }

            telemetry.addLine("---------------------");
            telemetry.addLine("Dpad Left/Right: Manual");
            telemetry.addLine("B: -90 degrees");
            telemetry.addLine("Y: 0 degrees");
            telemetry.addLine("X: +90 degrees");
            telemetry.addLine("A: +/-180 degrees");

            telemetry.update();
            idle();
        }

        turret.setPower(0);
    }
}
