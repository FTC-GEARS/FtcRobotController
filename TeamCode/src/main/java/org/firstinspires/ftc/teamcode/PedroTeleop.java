package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.Sensors;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.util.Range;

import java.util.HashMap;
import java.util.Map;

@TeleOp(name = "Robot: PEDRO MECANUM", group = "Robot")
@Config
public class PedroTeleop extends OpMode {









    private FtcDashboard dashboard;


    public static double maxIntake = 0.8;
    public static double maxPasser = 0.7;
    public static double maxPower = 1.0;
    public static double maxSpeed = 1.0;
    public static double shooterRPM = 1225;

    IntakeV3 intake = new IntakeV3();
    MainGuts mGuts = new MainGuts();
    Sensors sensors = new Sensors();
    MACROS macros = new MACROS();
    private Follower follower;


    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        intake.initIntake(hardwareMap, maxIntake);
        mGuts.initGuts(hardwareMap, maxPasser, shooterRPM);
        dashboard = FtcDashboard.getInstance();
        sensors.initCam(hardwareMap, telemetry);
        macros.initMacros(hardwareMap, follower);

        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();

    }

    private boolean previousA, previousShoot, previousX, previousY, previousDU, previousDD, previousL1, previousDR, previousDL, previousResetYaw = false;



    public void addTele(TelemetryPacket packet,
                        String caption, Object data) {

        telemetry.addData(caption, data);
        packet.put(caption, data);
    }

    public static double kP = 1;

    @Override
    public void loop() {

        telemetry.clearAll();

        // Create a fresh packet every loop
        TelemetryPacket mainPacket = new TelemetryPacket();

        // Add camera and AprilTag information
        sensors.runCam(mainPacket);

        // Update follower/odometry first to get cur rent pose
        follower.update();
        Pose robotPose = follower.pose(); // returns current Pose object (X, Y, Heading)

        double heading = robotPose.heading();
        double turn = -gamepad1.right_stick_x;



        if (macros.tLockOn) {
            double target = MACROS.TargetLock.getLockAngle(robotPose.x(), robotPose.y(), 500);
            double error = AngleUnit.normalizeRadians(target - heading);
            turn = Range.clip(kP * error, -1, 1);   // simple P (add D if it oscillates)
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                turn,
                robotPose.heading()
        );
        follower.manual(powers);



        // Button inputs
        boolean currentA = gamepad2.a;
        boolean currentShoot = gamepad2.b||gamepad1.b;
        boolean currentX = gamepad2.x;
        boolean currentY = gamepad2.y;
        boolean currentDU = gamepad2.dpad_up;
        boolean currentDD = gamepad2.dpad_down;
        boolean currentResetYaw = gamepad1.left_trigger_pressed && gamepad1.right_trigger_pressed;
        boolean currentL1 = gamepad2.left_bumper;
        boolean currentDR = gamepad2.dpad_right;
        boolean currentDL = gamepad2.dpad_left;

        if (currentDU && !previousDU) {
            shooterRPM += 10;
        } else if (currentDD && !previousDD) {
            shooterRPM -= 10;
        }
        mGuts.updateShooter(shooterRPM);

        // Triggers

        if (currentY && !previousY) {
            mGuts.toggleShooter();
        }

        if (currentDL && !previousDL) {
            mGuts.doorOpen();
        }

        if (currentDR && !previousDR) {
            mGuts.doorClose();
        }

        if (currentResetYaw && !previousResetYaw) {
            Pose cornerPose = new Pose(robotPose.x(), robotPose.y(), Math.toRadians(0));

            follower.setPose(cornerPose);
        }

        if(!currentL1){
            if (currentA && !previousA) {
                intake.toggleState();
            }
            if (currentShoot && !previousShoot) {
                mGuts.togglePasser();
            }
        }

        if(currentL1){
            intake.reverseIntake(true);
            mGuts.reversePasser(true);
        }
        else if(previousL1){
            intake.reverseIntake(false);
            mGuts.reversePasser(false);
        }




        // Save state for next frame
        previousA = currentA;
        previousShoot = currentShoot;
        previousX = currentX;
        previousY = currentY;
        previousDU = currentDU;
        previousDD = currentDD;
        previousResetYaw = currentResetYaw;
        previousL1 = currentL1;
        previousDR = currentDR;
        previousDL = currentDL;

        addTele(mainPacket,"Robot X", robotPose.x());
        addTele(mainPacket,"Robot Y", robotPose.y());
        addTele(mainPacket,"Robot Heading", Math.toDegrees(robotPose.heading()));
        addTele(mainPacket,"Passer State", mGuts.getPasserState());
        addTele(mainPacket,"Passer Power", mGuts.getPasserPower())  ;
        addTele(mainPacket,"Shooter State", mGuts.getShooterState());
        addTele(mainPacket,"Shooter Velocity", mGuts.getShooterVelocity());
        addTele(mainPacket,"Target Shooter RPM", shooterRPM);
        addTele(mainPacket,"--- Controls ---", "");
        addTele(mainPacket,"X: Toggle Intake | O: Toggle Passer | tri: Toggle Shooter","");

        telemetry.update();
        dashboard.sendTelemetryPacket(mainPacket);
    }

    @Override
    public void stop(){
        sensors.close();
    }
}

