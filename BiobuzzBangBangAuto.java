package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "BiobuzzBangBangAuto", group = "Auto")
public class BiobuzzBangBangAuto extends LinearOpMode {

    // Edit the autonomous sequence here.
    private void runAuto() {
        forward(0.5, 1.0);
        shoot(3.0);
        forward(0.5, 1.0);
    }

    // Shooter settings (encoder ticks per second).
    private static final double SHOOTER_SPEED = 1350;
    private static final double BLOCKER_OPEN_SPEED = 1200;
    private static final double SHOOTER_IDLE_SPEED = 650;

    // Servo positions.
    private static final double BLOCKER_CLOSED = 1.0;
    private static final double BLOCKER_OPEN = 0.75;

    private static final double INTAKE_POWER = 1.0;
    private static final double SPINUP_TIMEOUT = 3.0;
    private static final double PAUSE_BETWEEN = 0.2;

    private DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private DcMotorEx intake1, intake2, shooter1, shooter2;
    private Servo blocker;

    private double shooterTarget = SHOOTER_IDLE_SPEED;
    private boolean blockerIsOpen = false;
    private final ElapsedTime matchTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        initializeHardware();

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        matchTimer.reset();
        runAuto();

        stopAll();
        telemetry.addLine("Autonomous complete");
        telemetry.update();
    }

    // -------------------- Autonomous actions --------------------

    private void forward(double power, double seconds) {
        move(power, 0, 0, seconds);
    }

    private void backward(double power, double seconds) {
        move(-power, 0, 0, seconds);
    }

    private void strafeRight(double power, double seconds) {
        move(0, power, 0, seconds);
    }

    private void strafeLeft(double power, double seconds) {
        move(0, -power, 0, seconds);
    }

    private void turnRight(double power, double seconds) {
        move(0, 0, power, seconds);
    }

    private void turnLeft(double power, double seconds) {
        move(0, 0, -power, seconds);
    }

    private void move(double forward, double strafe, double turn, double seconds) {
        if (!opModeIsActive()) return;

        drive(-forward, -strafe, turn);
        waitWithShooter(seconds);
        drive(0, 0, 0);

        if (PAUSE_BETWEEN > 0) waitWithShooter(PAUSE_BETWEEN);
    }

    private void pause(double seconds) {
