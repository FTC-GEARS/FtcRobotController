package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

/**
 * Shared poses, paths, and mechanism controls for Pedro Pathing autonomous OpModes.
 */
public class AutoCommon {

    public static final PoseFactory poseFactory = PoseFactory.degrees();

    // -------------------------------------------------------------------------
    // Poses
    // -------------------------------------------------------------------------

    public static final Pose startPose         = poseFactory.of(58, 9, 270);
    public static final Pose scorePose         = poseFactory.of(58, 9+4, 270);
    public static final Pose controlPose1      = poseFactory.of(24, 24, 270);
    public static final Pose pickupPose        = poseFactory.of(9, 10, 180);
    public static final Pose parkPose          = poseFactory.of(17, 94, 270);
    public static final Pose secondStartPose = poseFactory.of(58, 132.5, 90);
    public static final Pose secondcontroltPose = poseFactory.of(58, 132.5 - 9, 90);
    public static final Pose secondScorePose = poseFactory.of(58, 132.5-4, 90);

    public static final Pose farParkPose       = poseFactory.of(17, 125, 90);

    public static final Pose control2Pose     = poseFactory.of(24, 113, 180);


    public static final Pose instaparkstartPose       = poseFactory.of(17, 132.5, 90);
    // -------------------------------------------------------------------------
    // Paths
    // -------------------------------------------------------------------------

    public static Path startToScore() {
        return line(startPose, scorePose).linear(startPose, scorePose);
    }
    public static Path secondStartToScore() { return line(secondStartPose,secondScorePose ).linear(secondStartPose,secondScorePose); }
    public static Path secondScoreToPark() { return curve(secondScorePose,secondcontroltPose,farParkPose ).linear(secondStartPose,farParkPose); }
    public static Path instaPark() { return line(instaparkstartPose , farParkPose).linear(instaparkstartPose , farParkPose); }
    public static Path scoreToPickup() { return line(scorePose, pickupPose).linear(startPose, pickupPose); }
    public static Path pickupToScore() { return line(pickupPose, scorePose).linear(pickupPose, scorePose); }

    public static Path pickuptosecondscore() { return curve(pickupPose, control2Pose, secondScorePose).linear(pickupPose, secondScorePose); }

    public static Path park() { return curve(scorePose, controlPose1, parkPose).linear(scorePose, parkPose);}

    // -------------------------------------------------------------------------
    // Mechanisms & Configuration
    // -------------------------------------------------------------------------

    public static final double DEFAULT_MAX_INTAKE = 0.8;
    public static final double DEFAULT_MAX_PASSER = 0.8;
    public static final double DEFAULT_SHOOTER_RPM = 1120;

    public final MainGuts mGuts = new MainGuts();
    public final IntakeV3 intake = new IntakeV3();

    private double shooterRPM = DEFAULT_SHOOTER_RPM;

    public void initMechanisms(HardwareMap hardwareMap) {
        initMechanisms(hardwareMap, DEFAULT_MAX_INTAKE, DEFAULT_MAX_PASSER, DEFAULT_SHOOTER_RPM);
    }

    public void initMechanisms(HardwareMap hardwareMap, double maxIntake, double maxPasser, double shooterRPM) {
        this.shooterRPM = shooterRPM;

        mGuts.initGuts(hardwareMap, maxPasser, this.shooterRPM);
        intake.initIntake(hardwareMap, maxIntake);
    }

    // -------------------------------------------------------------------------
    // Ivy Mechanism Commands
    // -------------------------------------------------------------------------

    /** Spins the shooter up to the configured shooterRPM using PIDF. Completes when within 5% of target. */
    public Command shooterOn() {
        return shooterOn(this.shooterRPM);
    }

    /** Spins the shooter up to the given targetRPM using PIDF. Completes when within 5% of target. */
    public Command shooterOn(double targetRPM) {
        return Command.build()
                .setStart(() -> {
                    if (mGuts.getShooterState() == MainGuts.ShooterState.MOTOR_OFF) {
                        mGuts.toggleShooter(); // → MOTOR_ON + shooter.setVelocity(targetRPM)
                    }
                })
                .setExecute(() -> mGuts.updateShooter(targetRPM))
                .setDone(() -> {
                    double current = mGuts.getShooterVelocity();
                    return Math.abs(current - targetRPM) < targetRPM * 0.05;
                })
                .setEnd(endCondition -> {
                    // Shooter stays on so the robot can fire while driving
                });
    }

    /** Turns the shooter motor OFF. */
    public Command shooterOff() {
        return instant(() -> {
            if (mGuts.getShooterState() == MainGuts.ShooterState.MOTOR_ON) {
                mGuts.toggleShooter();
            }
        });
    }

    /** Turns the intake motor ON (same power level used in MainGuts / TeleOp). */
    public Command intakeOn() {
        return instant(() -> intake.setIntakeState(IntakeV3.MotorState.MOTOR_ON));
    }

    /** Turns the intake motor OFF. */
    public Command intakeOff() {
        return instant(() -> intake.setIntakeState(IntakeV3.MotorState.MOTOR_OFF));
    }

    public Command doorOpen() {
        return instant(() -> mGuts.doorOpen());
    }

    public Command doorCLose() {
        return instant(() -> mGuts.doorClose());
    }

    /**
     * Turns the passer (transfer) motor ON, waits 2 seconds, then turns it OFF.
     * Uses the same togglePasser() logic as MainGuts TeleOp controls.
     */
    public Command passerOnThenOff() {
        return sequential(
                instant(mGuts::togglePasser),   // → PasserState.MOTOR_ON
                waitMs(2000),
                instant(mGuts::togglePasser)    // → PasserState.MOTOR_OFF
        );
    }
}
