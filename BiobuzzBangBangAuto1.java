package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "BiobuzzBangBangAuto", group = "Auto")
public class BiobuzzBangBangAuto1 extends LinearOpMode {
    // ===================== YOUR AUTO =====================
    // Edit, add, remove or reorder these lines. They run top to bottom.
    //
    // Timed moves: forward, backward, strafeLeft, strafeRight, turnLeft, turnRight (power, seconds)
    // Tunable moves: forwardInches, backwardInches, turnLeftDegrees, turnRightDegrees
    // Shoot: shoot(seconds) - spins up with bang-bang, opens blocker at speed, feeds for that long
    // Wait:  pause(seconds)
    private void runAuto() {
        forwardInches(FIRST_FORWARD_INCHES);
        shoot(3.0);
        turnLeftDegrees(90);
        forwardInches(10);
        turnRightDegrees(90);
        forwardInches(20);
    }
    // ====================================================

    // ===== AUTO TUNING (change these first!) =====
    static final double DRIVE_POWER = 0.5;            // power used for all inch moves
    static final double TURN_POWER = 0.4;             // power used for all degree turns
    static final double SECONDS_PER_INCH = 0.06;      // time to drive 1 inch at DRIVE_POWER
    static final double SECONDS_PER_DEGREE = 0.010;   // time to turn 1 degree at TURN_POWER
    static final double FIRST_FORWARD_INCHES = 12;    // first move, before shooting

    // ======================= SETTINGS (same as BiobuzzShooterTeleop) =======================
    // Shooter (ticks per second, read from the encoders)
    static final double SHOOTER_VELOCITY = 1350;         // speed the shooter spins up to
    static final double BLOCKER_OPEN_VELOCITY = 1200;    // both shooters must reach this before the blocker opens
    static final double SHOOTER_IDLE_VELOCITY = 650;     // shooter always spins at this so it ramps up faster

    // Bang-bang + feedforward (WPILib style)
    static final double SHOOTER_KS = 0.0;                // volts to overcome friction
    static final double SHOOTER_KV = 0.0;                // volts per tick/s
    static final double FEEDFORWARD_SCALE = 0.9;         // shrink feedforward so the shooter doesn't over-speed
    static final double BANG_BANG_VOLTS = 12.0;          // extra volts when below the target

    // Blocker servo position
    static final double BLOCKER_CLOSED = 1.0;
    static final double BLOCKER_OPEN = 0.75;

    // Intake
    static final double INTAKE_POWER = 1.0;

    // Auto timing
    static final double START_DELAY = 0.0;               // seconds to wait after Start
    static final double PAUSE_BETWEEN = 0.2;             // seconds to stop between steps
    static final double SPINUP_TIMEOUT = 3.0;            // open the blocker anyway after this many seconds

    // If a direction is backwards, flip it here
    static final boolean FLIP_FORWARD = false;
    static final boolean FLIP_STRAFE = false;
    static final boolean FLIP_TURN = false;
    // ======================================================================================

    private DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private DcMotorEx intake1, intake2;
    private DcMotorEx shooter1, shooter2;
    private Servo blocker;
    private VoltageSensor battery;
    private final BangBangController shooterController = new BangBangController();

    private final ElapsedTime matchTimer = new ElapsedTime();
    private String currentStep = "Waiting";
    private double shooterTarget = SHOOTER_IDLE_VELOCITY;
    private boolean blockerOpen = false;

    @Override
    public void runOpMode() {
        initializeHardware();

        telemetry.addLine("Ready - edit runAuto() to change the path");
        telemetry.update();

        waitForStart();
        matchTimer.reset();

        if (START_DELAY > 0) pause(START_DELAY);
        if (opModeIsActive()) runAuto();

        drive(0, 0, 0);
        shooter1.setPower(0);
        shooter2.setPower(0);
        intake1.setPower(0);
        intake2.setPower(0);
        setBlocker(false);
        currentStep = "Done";
        showTelemetry();
    }

    // ----- Moves (timed) -----
    private void forward(double power, double seconds)     { move("Forward", power, 0, 0, seconds); }
    private void backward(double power, double seconds)    { move("Backward", -power, 0, 0, seconds); }
    private void strafeRight(double power, double seconds) { move("Strafe right", 0, power, 0, seconds); }
    private void strafeLeft(double power, double seconds)  { move("Strafe left", 0, -power, 0, seconds); }
    private void turnRight(double power, double seconds)   { move("Turn right", 0, 0, power, seconds); }
    private void turnLeft(double power, double seconds)    { move("Turn left", 0, 0, -power, seconds); }

    // ----- Moves by distance / angle (use the tuning numbers above) -----
    private void forwardInches(double inches)     { forward(DRIVE_POWER, inches * SECONDS_PER_INCH); }
    private void backwardInches(double inches)    { backward(DRIVE_POWER, inches * SECONDS_PER_INCH); }
    private void turnLeftDegrees(double degrees)  { turnLeft(TURN_POWER, degrees * SECONDS_PER_DEGREE); }
    private void turnRightDegrees(double degrees) { turnRight(TURN_POWER, degrees * SECONDS_PER_DEGREE); }

    private void move(String name, double f, double s, double t, double seconds) {
        if (!opModeIsActive()) return;
        currentStep = name;
        drive(f, s, t);
        waitFor(seconds);
        drive(0, 0, 0);
        if (PAUSE_BETWEEN > 0) pause(PAUSE_BETWEEN);
    }

    private void pause(double seconds) {
        String before = currentStep;
        currentStep = "Pause";
        waitFor(seconds);
        currentStep = before;
    }

    // Waits while keeping the bang-bang shooter control running
    private void waitFor(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            updateShooter();
            showTelemetry();
        }
    }

    // ----- Shooting -----
    private void shoot(double feedSeconds) {
        if (!opModeIsActive()) return;

        // Spin up with the blocker closed
        currentStep = "Shoot - spinning up";
        shooterTarget = SHOOTER_VELOCITY;
        setBlocker(false);
        intake1.setPower(0);
        intake2.setPower(0);

        ElapsedTime spinup = new ElapsedTime();
        while (opModeIsActive() && !atSpeed() && spinup.seconds() < SPINUP_TIMEOUT) {
            updateShooter();
            showTelemetry();
        }

        // At speed: open the blocker and feed
        currentStep = "Shoot - feeding";
        setBlocker(true);
        intake1.setPower(INTAKE_POWER);
        intake2.setPower(INTAKE_POWER);
        waitFor(feedSeconds);

        // Done: back to idle
        intake1.setPower(0);
        intake2.setPower(0);
        setBlocker(false);
        shooterTarget = SHOOTER_IDLE_VELOCITY;
        if (PAUSE_BETWEEN > 0) pause(PAUSE_BETWEEN);
    }

    private boolean atSpeed() {
        return shooter1.getVelocity() >= BLOCKER_OPEN_VELOCITY
                && shooter2.getVelocity() >= BLOCKER_OPEN_VELOCITY;
    }

    private void updateShooter() {
        runShooter(shooter1, shooter1.getVelocity(), shooterTarget);
        runShooter(shooter2, shooter2.getVelocity(), shooterTarget);
    }

    // motor voltage = bangBang * 12 + 0.9 * feedforward, converted to power using battery voltage
    // (same as BiobuzzShooterTeleop)
    private void runShooter(DcMotorEx motor, double currentVelo, double targetVelo) {
        double sign = targetVelo < 0 ? -1.0 : 1.0;
        double measurement = currentVelo * sign;
        double setpoint = targetVelo * sign;

        double feedforward = setpoint > 0 ? SHOOTER_KS + SHOOTER_KV * setpoint : 0.0;
        double volts = shooterController.calculate(measurement, setpoint) * BANG_BANG_VOLTS
                + FEEDFORWARD_SCALE * feedforward;

        double power = volts / Math.max(battery.getVoltage(), 1.0);
        motor.setPower(sign * Math.min(power, 1.0));
    }

    private void setBlocker(boolean open) {
        blockerOpen = open;
        blocker.setPosition(open ? BLOCKER_OPEN : BLOCKER_CLOSED);
    }

    // ----- Drive math (matches BiobuzzShooterTeleop's sticks) -----
    // forward: + is forward, right: + strafes right, turnRight: + turns right
    private void drive(double forward, double right, double turnRight) {
        // In the TeleOp, pushing the stick forward gives a negative "drive" and
        // pushing it right gives a negative "strafe", so the same signs are used here.
        double d = FLIP_FORWARD ? forward : -forward;
        double s = FLIP_STRAFE ? right : -right;
        double t = FLIP_TURN ? -turnRight : turnRight;

        double fl = d + s + t;
        double fr = d - s - t;
        double bl = d - s + t;
        double br = d + s - t;

        double max = Math.max(1.0, Math.max(
                Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));

        frontLeft.setPower(fl / max);
        frontRight.setPower(fr / max);
        backLeft.setPower(bl / max);
        backRight.setPower(br / max);
    }

    private void showTelemetry() {
        telemetry.addData("Step", currentStep);
        telemetry.addData("Shooter1 velocity", "%.0f", shooter1.getVelocity());
        telemetry.addData("Shooter2 velocity", "%.0f", shooter2.getVelocity());
        telemetry.addData("Target velocity", "%.0f", shooterTarget);
        telemetry.addData("Blocker", blockerOpen ? "OPEN" : "CLOSED");
        telemetry.addData("Intake power", "%.2f", intake1.getPower());
        telemetry.addData("Time", "%.1f", matchTimer.seconds());
        telemetry.update();
    }

    private void initializeHardware() {
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");
        intake1 = hardwareMap.get(DcMotorEx.class, "intake1");
        intake2 = hardwareMap.get(DcMotorEx.class, "intake2");
        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        blocker = hardwareMap.get(Servo.class, "blocker");
        battery = hardwareMap.voltageSensor.iterator().next();

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        intake1.setDirection(DcMotorSimple.Direction.FORWARD);
        intake2.setDirection(DcMotorSimple.Direction.REVERSE);

        shooter1.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter2.setDirection(DcMotorSimple.Direction.FORWARD);

        blocker.setDirection(Servo.Direction.REVERSE);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // Bang-bang sets raw power; encoders still report velocity in this mode.
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        setBlocker(false);
    }

    // Asymmetric bang-bang controller, same behavior as WPILib's BangBangController:
    // returns 1 when the measurement is below the setpoint, 0 otherwise.
    static class BangBangController {
        private final double tolerance;
        private double measurement;
        private double setpoint;

        BangBangController() { this(Double.POSITIVE_INFINITY); }
        BangBangController(double tolerance) { this.tolerance = tolerance; }

        double calculate(double measurement, double setpoint) {
            this.measurement = measurement;
            this.setpoint = setpoint;
            return measurement < setpoint ? 1.0 : 0.0;
        }

        boolean atSetpoint() {
            return Math.abs(setpoint - measurement) < tolerance;
        }
    }
}
