package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.Locale;

/**
 * Utility OpMode to set up, calibrate, and test the {@code garagedoor1} and {@code garagedoor2} servos.
 *
 * <p>By default, {@code garagedoor1} is {@code FORWARD} and {@code garagedoor2} is {@code REVERSE}
 * with {@code BOTH} selected so they operate together in opposite physical directions.
 * Safe startup: servos are NOT commanded on {@code init()} so the mechanism will not jump before
 * you choose a position or jog.
 *
 * <p>Controls (gamepad1):
 * <ul>
 *   <li>X: Cycle active target (BOTH -> GARAGEDOOR_1 -> GARAGEDOOR_2)</li>
 *   <li>D-pad Up / Down: Step position +step / -step</li>
 *   <li>D-pad Left / Right: Cycle step size (0.005, 0.01, 0.05, 0.10)</li>
 *   <li>Left Stick Y: Smooth continuous jog</li>
 *   <li>Y: Move active servo(s) to Center (0.50)</li>
 *   <li>A: Move active servo(s) to saved Closed position (hold Left Trigger + A to save)</li>
 *   <li>B: Move active servo(s) to saved Open position (hold Left Trigger + B to save)</li>
 *   <li>Left Bumper: Toggle garagedoor1 direction (FORWARD / REVERSE)</li>
 *   <li>Right Bumper: Toggle garagedoor2 direction (FORWARD / REVERSE)</li>
 *   <li>Left Stick Press (L3): Toggle Auto-Cycle test (Closed <-> Open)</li>
 *   <li>Right Stick Press (R3): Toggle PWM Disable / Enable (Limp mode) for active servo(s)</li>
 * </ul>
 */
@Utility(
        name = "Util: Garage Door Servo Setup",
        description = "Set up, calibrate endpoints/directions, and test garagedoor1 & garagedoor2"
)
@Config
public class GarageDoorServoSetup extends OpMode {

    public static final String DOOR1_NAME = "garagedoor1";
    public static final String DOOR2_NAME = "garagedoor2";

    // Dashboard-tunable defaults and saved endpoints
    public static double door1ClosedPos = 0.0;
    public static double door1OpenPos = 1.0;
    public static double door2ClosedPos = 0.0;
    public static double door2OpenPos = 1.0;
    public static double centerPos = 0.5;
    public static double maxJogRatePerSec = 0.40;
    public static double cyclePeriodSec = 1.5;

    private static final double[] STEP_SIZES = {0.005, 0.01, 0.05, 0.10};
    private static final double STICK_DEADZONE = 0.15;
    private static final double TRIGGER_THRESHOLD = 0.5;

    private enum TargetMode {
        BOTH("BOTH"),
        GARAGEDOOR_1("garagedoor1 ONLY"),
        GARAGEDOOR_2("garagedoor2 ONLY");

        final String label;

        TargetMode(String label) {
            this.label = label;
        }

        TargetMode next() {
            TargetMode[] values = values();
            return values[(ordinal() + 1) % values.length];
        }
    }

    private Servo door1;
    private Servo door2;

    private TargetMode targetMode = TargetMode.BOTH;
    private int stepIndex = 1; // default 0.01

    private double door1Target = centerPos;
    private double door2Target = centerPos;
    private boolean door1Commanded = false;
    private boolean door2Commanded = false;

    private boolean autoCycleActive = false;
    private boolean autoCycleOpenPhase = false;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime cycleTimer = new ElapsedTime();

    private String statusMessage = "Initialized (servos uncommanded). Press Y/A/B or jog to move.";

    // Edge-detection state
    private boolean prevX, prevY, prevA, prevB;
    private boolean prevDpadUp, prevDpadDown, prevDpadLeft, prevDpadRight;
    private boolean prevLeftBumper, prevRightBumper;
    private boolean prevLeftStickBtn, prevRightStickBtn;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        door1 = hardwareMap.tryGet(Servo.class, DOOR1_NAME);
        door2 = hardwareMap.tryGet(Servo.class, DOOR2_NAME);

        // Operate together in opposite directions by default
        if (door1 != null) {
            door1.setDirection(Servo.Direction.FORWARD);
        }
        if (door2 != null) {
            door2.setDirection(Servo.Direction.REVERSE);
        }

        door1Target = Range.clip(centerPos, Servo.MIN_POSITION, Servo.MAX_POSITION);
        door2Target = Range.clip(centerPos, Servo.MIN_POSITION, Servo.MAX_POSITION);
        door1Commanded = false;
        door2Commanded = false;
        autoCycleActive = false;

        if (door1 != null && door2 != null) {
            targetMode = TargetMode.BOTH;
        } else if (door1 == null && door2 != null) {
            targetMode = TargetMode.GARAGEDOOR_2;
        } else {
            targetMode = TargetMode.GARAGEDOOR_1;
        }

        statusMessage = "Ready (door1=FWD, door2=REV). Servos idle until first command.";
        updateTelemetry();
    }

    @Override
    public void init_loop() {
        updateTelemetry();
    }

    @Override
    public void start() {
        loopTimer.reset();
        cycleTimer.reset();
    }

    @Override
    public void loop() {
        // Clamp dt to avoid jumps if a loop iteration stalls
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();

        boolean x = gamepad1.x;
        boolean y = gamepad1.y;
        boolean a = gamepad1.a;
        boolean b = gamepad1.b;
        boolean dpadUp = gamepad1.dpad_up;
        boolean dpadDown = gamepad1.dpad_down;
        boolean dpadLeft = gamepad1.dpad_left;
        boolean dpadRight = gamepad1.dpad_right;
        boolean leftBumper = gamepad1.left_bumper;
        boolean rightBumper = gamepad1.right_bumper;
        boolean leftStickBtn = gamepad1.left_stick_button;
        boolean rightStickBtn = gamepad1.right_stick_button;
        boolean saveHeld = gamepad1.left_trigger > TRIGGER_THRESHOLD;

        // Cycle active servo target
        if (x && !prevX) {
            targetMode = targetMode.next();
            statusMessage = "Target -> " + targetMode.label;
        }

        // Cycle step size
        if (dpadRight && !prevDpadRight) {
            stepIndex = (stepIndex + 1) % STEP_SIZES.length;
            statusMessage = String.format(Locale.US, "Step size -> %.3f", STEP_SIZES[stepIndex]);
        } else if (dpadLeft && !prevDpadLeft) {
            stepIndex = (stepIndex - 1 + STEP_SIZES.length) % STEP_SIZES.length;
            statusMessage = String.format(Locale.US, "Step size -> %.3f", STEP_SIZES[stepIndex]);
        }

        // Toggle directions (do not immediately move servos to avoid sudden 180-degree slams)
        if (leftBumper && !prevLeftBumper && door1 != null) {
            Servo.Direction nextDir = (door1.getDirection() == Servo.Direction.FORWARD)
                    ? Servo.Direction.REVERSE
                    : Servo.Direction.FORWARD;
            door1.setDirection(nextDir);
            door1Commanded = false;
            autoCycleActive = false;
            statusMessage = DOOR1_NAME + " direction -> " + nextDir + " (command pos to test)";
        }
        if (rightBumper && !prevRightBumper && door2 != null) {
            Servo.Direction nextDir = (door2.getDirection() == Servo.Direction.FORWARD)
                    ? Servo.Direction.REVERSE
                    : Servo.Direction.FORWARD;
            door2.setDirection(nextDir);
            door2Commanded = false;
            autoCycleActive = false;
            statusMessage = DOOR2_NAME + " direction -> " + nextDir + " (command pos to test)";
        }

        // Toggle PWM Enable / Disable (Limp mode) for active servo(s)
        if (rightStickBtn && !prevRightStickBtn) {
            autoCycleActive = false;
            togglePwmForActive();
        }

        // Toggle Auto-Cycle test
        if (leftStickBtn && !prevLeftStickBtn) {
            autoCycleActive = !autoCycleActive;
            if (autoCycleActive) {
                autoCycleOpenPhase = false;
                cycleTimer.reset();
                applyClosedToActive();
                statusMessage = "Auto-Cycle STARTED (Closed <-> Open)";
            } else {
                statusMessage = "Auto-Cycle STOPPED";
            }
        }

        // Discrete step jog
        double step = STEP_SIZES[stepIndex];
        if (dpadUp && !prevDpadUp) {
            autoCycleActive = false;
            jogActive(step);
        } else if (dpadDown && !prevDpadDown) {
            autoCycleActive = false;
            jogActive(-step);
        }

        // Continuous stick jog
        double stickY = -gamepad1.left_stick_y; // up is positive
        if (Math.abs(stickY) > STICK_DEADZONE) {
            autoCycleActive = false;
            double scaled = (Math.abs(stickY) - STICK_DEADZONE) / (1.0 - STICK_DEADZONE);
            double delta = Math.signum(stickY) * scaled * maxJogRatePerSec * dt;
            jogActive(delta);
        }

        // Center preset
        if (y && !prevY) {
            autoCycleActive = false;
            setActivePosition(centerPos);
            statusMessage = String.format(Locale.US, "Moved %s to Center (%.3f)", targetMode.label, centerPos);
        }

        // Closed / Open save or move
        if (a && !prevA) {
            autoCycleActive = false;
            if (saveHeld) {
                saveClosedForActive();
            } else {
                applyClosedToActive();
                statusMessage = "Moved " + targetMode.label + " to CLOSED";
            }
        }
        if (b && !prevB) {
            autoCycleActive = false;
            if (saveHeld) {
                saveOpenForActive();
            } else {
                applyOpenToActive();
                statusMessage = "Moved " + targetMode.label + " to OPEN";
            }
        }

        // Auto-cycle state machine
        if (autoCycleActive && cycleTimer.seconds() >= Math.max(0.25, cyclePeriodSec)) {
            cycleTimer.reset();
            autoCycleOpenPhase = !autoCycleOpenPhase;
            if (autoCycleOpenPhase) {
                applyOpenToActive();
                statusMessage = "Auto-Cycle -> OPEN";
            } else {
                applyClosedToActive();
                statusMessage = "Auto-Cycle -> CLOSED";
            }
        }

        prevX = x;
        prevY = y;
        prevA = a;
        prevB = b;
        prevDpadUp = dpadUp;
        prevDpadDown = dpadDown;
        prevDpadLeft = dpadLeft;
        prevDpadRight = dpadRight;
        prevLeftBumper = leftBumper;
        prevRightBumper = rightBumper;
        prevLeftStickBtn = leftStickBtn;
        prevRightStickBtn = rightStickBtn;

        updateTelemetry();
    }

    private boolean isDoor1Active() {
        return targetMode == TargetMode.GARAGEDOOR_1 || targetMode == TargetMode.BOTH;
    }

    private boolean isDoor2Active() {
        return targetMode == TargetMode.GARAGEDOOR_2 || targetMode == TargetMode.BOTH;
    }

    private void jogActive(double delta) {
        if (isDoor1Active() && door1 != null) {
            door1Target = Range.clip(door1Target + delta, Servo.MIN_POSITION, Servo.MAX_POSITION);
            commandServo(door1, door1Target);
            door1Commanded = true;
        }
        if (isDoor2Active() && door2 != null) {
            door2Target = Range.clip(door2Target + delta, Servo.MIN_POSITION, Servo.MAX_POSITION);
            commandServo(door2, door2Target);
            door2Commanded = true;
        }
        statusMessage = String.format(Locale.US, "Jogged %s", targetMode.label);
    }

    private void setActivePosition(double pos) {
        double clipped = Range.clip(pos, Servo.MIN_POSITION, Servo.MAX_POSITION);
        if (isDoor1Active() && door1 != null) {
            door1Target = clipped;
            commandServo(door1, door1Target);
            door1Commanded = true;
        }
        if (isDoor2Active() && door2 != null) {
            door2Target = clipped;
            commandServo(door2, door2Target);
            door2Commanded = true;
        }
    }

    private void applyClosedToActive() {
        if (isDoor1Active() && door1 != null) {
            door1Target = Range.clip(door1ClosedPos, Servo.MIN_POSITION, Servo.MAX_POSITION);
            commandServo(door1, door1Target);
            door1Commanded = true;
        }
        if (isDoor2Active() && door2 != null) {
            door2Target = Range.clip(door2ClosedPos, Servo.MIN_POSITION, Servo.MAX_POSITION);
            commandServo(door2, door2Target);
            door2Commanded = true;
        }
    }

    private void applyOpenToActive() {
        if (isDoor1Active() && door1 != null) {
            door1Target = Range.clip(door1OpenPos, Servo.MIN_POSITION, Servo.MAX_POSITION);
            commandServo(door1, door1Target);
            door1Commanded = true;
        }
        if (isDoor2Active() && door2 != null) {
            door2Target = Range.clip(door2OpenPos, Servo.MIN_POSITION, Servo.MAX_POSITION);
            commandServo(door2, door2Target);
            door2Commanded = true;
        }
    }

    private void saveClosedForActive() {
        if (isDoor1Active() && door1 != null) {
            door1ClosedPos = door1Target;
        }
        if (isDoor2Active() && door2 != null) {
            door2ClosedPos = door2Target;
        }
        statusMessage = String.format(
                Locale.US,
                "Saved CLOSED -> d1: %.3f | d2: %.3f",
                door1ClosedPos,
                door2ClosedPos
        );
    }

    private void saveOpenForActive() {
        if (isDoor1Active() && door1 != null) {
            door1OpenPos = door1Target;
        }
        if (isDoor2Active() && door2 != null) {
            door2OpenPos = door2Target;
        }
        statusMessage = String.format(
                Locale.US,
                "Saved OPEN -> d1: %.3f | d2: %.3f",
                door1OpenPos,
                door2OpenPos
        );
    }

    private void commandServo(Servo servo, double position) {
        if (servo instanceof PwmControl) {
            PwmControl pwm = (PwmControl) servo;
            if (!pwm.isPwmEnabled()) {
                pwm.setPwmEnable();
            }
        }
        servo.setPosition(position);
    }

    private void togglePwmForActive() {
        boolean anyDisabled = false;
        boolean anyEnabled = false;

        if (isDoor1Active() && door1 instanceof PwmControl) {
            PwmControl pwm1 = (PwmControl) door1;
            if (pwm1.isPwmEnabled()) {
                pwm1.setPwmDisable();
                door1Commanded = false;
                anyDisabled = true;
            } else {
                pwm1.setPwmEnable();
                anyEnabled = true;
            }
        }
        if (isDoor2Active() && door2 instanceof PwmControl) {
            PwmControl pwm2 = (PwmControl) door2;
            if (pwm2.isPwmEnabled()) {
                pwm2.setPwmDisable();
                door2Commanded = false;
                anyDisabled = true;
            } else {
                pwm2.setPwmEnable();
                anyEnabled = true;
            }
        }

        if (anyDisabled) {
            statusMessage = "PWM DISABLED (Limp) for " + targetMode.label;
        } else if (anyEnabled) {
            statusMessage = "PWM ENABLED for " + targetMode.label + " (command pos to move)";
        } else {
            statusMessage = "PWM control not supported on active servo(s)";
        }
    }

    private String formatServoStatus(String name, Servo servo, double target, boolean commanded,
                                     double closedPos, double openPos) {
        if (servo == null) {
            return "NOT FOUND in hardwareMap (\"" + name + "\")";
        }
        String pwmState;
        if (servo instanceof PwmControl) {
            pwmState = ((PwmControl) servo).isPwmEnabled() ? "PWM ON" : "PWM OFF";
        } else {
            pwmState = "PWM N/A";
        }
        String posText = commanded
                ? String.format(Locale.US, "%.3f", target)
                : String.format(Locale.US, "IDLE (next %.3f)", target);
        return String.format(
                Locale.US,
                "Pos: %s | Dir: %s | %s | Closed: %.3f | Open: %.3f",
                posText,
                servo.getDirection(),
                pwmState,
                closedPos,
                openPos
        );
    }

    private void updateTelemetry() {
        String targetLabel = targetMode.label;
        if (targetMode == TargetMode.BOTH && door1 != null && door2 != null) {
            targetLabel = (door1.getDirection() != door2.getDirection())
                    ? "BOTH (Opposite Dirs)"
                    : "BOTH (Same Dir)";
        }
        telemetry.addData("Status", statusMessage);
        telemetry.addData("Target (X)", targetLabel);
        telemetry.addData("Step (Dpad L/R)", String.format(Locale.US, "%.3f", STEP_SIZES[stepIndex]));
        telemetry.addData("Auto-Cycle (L3)", autoCycleActive ? "RUNNING" : "OFF");
        telemetry.addLine();
        telemetry.addData(DOOR1_NAME, formatServoStatus(
                DOOR1_NAME, door1, door1Target, door1Commanded, door1ClosedPos, door1OpenPos));
        telemetry.addData(DOOR2_NAME, formatServoStatus(
                DOOR2_NAME, door2, door2Target, door2Commanded, door2ClosedPos, door2OpenPos));
        telemetry.addLine();
        telemetry.addLine("--- Controls (gamepad1) ---");
        telemetry.addLine("X: Cycle Target (BOTH / door1 / door2)");
        telemetry.addLine("Dpad Up/Down: Step Pos | Left Stick Y: Smooth Jog");
        telemetry.addLine("Dpad Left/Right: Step Size | Y: Center (0.50)");
        telemetry.addLine("A: Go Closed | B: Go Open | Hold LT + A/B: Save Closed/Open");
        telemetry.addLine("LB / RB: Flip door1 / door2 Direction");
        telemetry.addLine("L3: Auto-Cycle | R3: Toggle PWM (Limp)");
        telemetry.update();
    }
}
