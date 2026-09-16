package org.firstinspires.ftc.teamcode;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
@TeleOp(name = "BIOBUZZ Auto Turret")
public class AhmedF_Shooter_Turret extends LinearOpMode {
    private Limelight3A limelight;
    private DcMotorEx turret;
    private DcMotorEx ramp;
    private DcMotorEx flywheelLeft;
    private DcMotorEx flywheelRight;
    private static final double TURRET_TICKS_PER_REV = 537.7;
    private static final double TURRET_GEAR_RATIO = 1.0;
    private static final double RAMP_TICKS_PER_REV = 537.7;
    private static final double RAMP_GEAR_RATIO = 3.0;
    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    private static final double TURRET_MIN = -80.0;
    private static final double TURRET_MAX = 80.0;
    private static final double RAMP_MIN = 10.0;
    private static final double RAMP_MAX = 45.0;
    private static final double TURRET_KP = 0.018;
    private static final double TURRET_KI = 0.00015;
    private static final double TURRET_KD = 0.0012;
    private static final double RAMP_KP = 0.025;
    private static final double RAMP_KI = 0.0001;
    private static final double RAMP_KD = 0.001;
    private double turretIntegral = 0;
    private double turretLastError = 0;
    private double rampIntegral = 0;
    private double rampLastError = 0;
    private long lastLoopTime;
    private boolean autoAim = true;
    private boolean lastAimButton = false;
    private boolean lastFireButton = false;
    private final ElapsedTime fireTimer = new ElapsedTime();
    private static final double AIM_TOLERANCE = 1.0;
    private static final double RAMP_TOLERANCE = 1.0;
    private static final double MIN_DISTANCE = 12.0;
    private static final double MAX_DISTANCE = 100.0;
    @Override
    public void runOpMode() {
        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );
        turret = hardwareMap.get(
                DcMotorEx.class,
                "turret"
        );
        ramp = hardwareMap.get(
                DcMotorEx.class,
                "ramp"
        );
        flywheelLeft = hardwareMap.get(
                DcMotorEx.class,
                "flywheelLeft"
        );
        flywheelRight = hardwareMap.get(
                DcMotorEx.class,
                "flywheelRight"
        );
        turret.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );
        ramp.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );
        flywheelLeft.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );
        flywheelRight.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );
        turret.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );
        turret.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );
        ramp.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );
        ramp.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();
        lastLoopTime = System.nanoTime();
        waitForStart();
        while (opModeIsActive()) {
            double now = System.nanoTime();
            double dt = (now - lastLoopTime) / 1e9;
            if (dt <= 0) {
                dt = 0.01;
            }
            lastLoopTime = (long) now;
            boolean aimButton = gamepad1.right_bumper;
            if (aimButton && !lastAimButton) {
                autoAim = !autoAim;
            }
            lastAimButton = aimButton;
            if (autoAim) {
                autoAim();
            } else {
                manualTurret();
            }
            manualRampOverride();
            boolean fireButton = gamepad1.right_trigger > 0.5;
            if (fireButton && !lastFireButton) {
                fireTimer.reset();
            }
            lastFireButton = fireButton;
            if (fireButton) {
                runShooter();
            } else {
                stopShooter();
            }
            if (gamepad1.left_bumper) {
                runShooter();
            }
            if (gamepad1.a) {
                stopShooter();
            }
            if (gamepad1.b) {
                autoAim = true;
            }
            sleep(5);
        }
        limelight.stop();
        turret.setPower(0);
        ramp.setPower(0);
        stopShooter();
    }
    private void autoAim() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            turret.setPower(0);
            return;
        }
        double tx = result.getTx();
        double turretAngle = getTurretAngle();
        double targetAngle = turretAngle + tx;
        targetAngle = clamp(
                targetAngle,
                TURRET_MIN,
                TURRET_MAX
        );
        double error = targetAngle - turretAngle;
        turretIntegral += error * 0.01;
        turretIntegral = clamp(
                turretIntegral,
                -50,
                50
        );
        double derivative =
                (error - turretLastError) / 0.01;
        double power =
                TURRET_KP * error
                        + TURRET_KI * turretIntegral
                        + TURRET_KD * derivative;
        power = clamp(
                power,
                -0.75,
                0.75
        );
        if (Math.abs(error) < 0.15) {
            power = 0;
        }
        turret.setPower(power);
        turretLastError = error;
        double distance = getDistance(result);
        if (distance > 0) {
            double rampTarget =
                    calculateRampAngle(distance);
            runRampPID(rampTarget);
        }
    }
    private void manualTurret() {
        double power =
                -gamepad1.left_stick_x * 0.5;
        turret.setPower(power);
        turretIntegral = 0;
        turretLastError = 0;
    }
    private void manualRampOverride() {
        double input =
                -gamepad1.right_stick_y;
        if (Math.abs(input) > 0.08) {
            ramp.setPower(
                    input * 0.35
            );
            rampIntegral = 0;
            rampLastError = 0;
        }
    }
    private void runRampPID(
            double targetAngle
    ) {
        double currentAngle =
                getRampAngle();
        double error =
                targetAngle - currentAngle;
        rampIntegral += error * 0.01;
        rampIntegral = clamp(
                rampIntegral,
                -50,
                50
        );
        double derivative =
                (error - rampLastError) / 0.01;
        double power =
                RAMP_KP * error
                        + RAMP_KI * rampIntegral
                        + RAMP_KD * derivative;
        power = clamp(
                power,
                -0.65,
                0.65
        );
        if (Math.abs(error) < 0.25) {
            power = 0;
        }
        ramp.setPower(power);
        rampLastError = error;
    }
    private void runShooter() {
        LLResult result =
                limelight.getLatestResult();
        double distance = 0;
        if (result != null && result.isValid()) {
            distance = getDistance(result);
        }
        double rpm =
                calculateRPM(distance);
        double ticksPerSecond =
                rpm *
                        FLYWHEEL_TICKS_PER_REV /
                        60.0;
        flywheelLeft.setVelocity(
                ticksPerSecond
        );
        flywheelRight.setVelocity(
                ticksPerSecond
        );
    }
    private void stopShooter() {
        flywheelLeft.setVelocity(0);
        flywheelRight.setVelocity(0);
    }
    private double getDistance(
            LLResult result
    ) {
        double ty =
                result.getTy();
        double cameraHeight =
                0.40;
        double targetHeight =
                1.20;
        double cameraAngle =
                0.0;
        double angle =
                Math.toRadians(
                        cameraAngle + ty
                );
        double heightDifference =
                targetHeight -
                        cameraHeight;
        if (Math.abs(
                Math.tan(angle)
        ) < 0.001) {
            return MAX_DISTANCE;
        }
        double distance =
                heightDifference /
                        Math.tan(angle);
        return Math.abs(distance);
    }
    private double calculateRPM(
            double distance
    ) {
        distance =
                clamp(
                        distance,
                        MIN_DISTANCE,
                        MAX_DISTANCE
                );
        if (distance <= 24) {
            return 3000;
        }
        if (distance <= 36) {
            return interpolate(
                    distance,
                    24,
                    36,
                    3000,
                    3500
            );
        }
        if (distance <= 48) {
            return interpolate(
                    distance,
                    36,
                    48,
                    3500,
                    4000
            );
        }
        if (distance <= 60) {
            return interpolate(
                    distance,
                    48,
                    60,
                    4000,
                    4500
            );
        }
        if (distance <= 72) {
            return interpolate(
                    distance,
                    60,
                    72,
                    4500,
                    5000
            );
        }
        return 5300;
    }
    private double calculateRampAngle(
            double distance
    ) {
        distance =
                clamp(
                        distance,
                        MIN_DISTANCE,
                        MAX_DISTANCE
                );
        if (distance <= 24) {
            return 38;
        }
        if (distance <= 36) {
            return interpolate(
                    distance,
                    24,
                    36,
                    38,
                    33
            );
        }
        if (distance <= 48) {
            return interpolate(
                    distance,
                    36,
                    48,
                    33,
                    29
            );
        }
        if (distance <= 60) {
            return interpolate(
                    distance,
                    48,
                    60,
                    29,
                    25
            );
        }
        if (distance <= 72) {
            return interpolate(
                    distance,
                    60,
                    72,
                    25,
                    22
            );
        }
        return 20;
    }
    private double getTurretAngle() {
        return (
                turret.getCurrentPosition()
                        / TURRET_TICKS_PER_REV
        ) * 360.0
                / TURRET_GEAR_RATIO;
    }
    private double getRampAngle() {
        return (
                ramp.getCurrentPosition()
                        / RAMP_TICKS_PER_REV
        ) * 360.0
                / RAMP_GEAR_RATIO;
    }
    private double interpolate(
            double x,
            double x1,
            double x2,
            double y1,
            double y2
    ) {
        return y1 +
                (x - x1) *
                        (y2 - y1) /
                        (x2 - x1);
    }
    private double clamp(
            double value,
            double min,
            double max
    ) {
        return Math.max(
                min,
                Math.min(
                        max,
                        value
                )
        );
    }
}