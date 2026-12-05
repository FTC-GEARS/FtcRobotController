package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Sensors;
import org.firstinspires.ftc.teamcode.Autopickup;
import org.firstinspires.ftc.teamcode.autoSecondShooter;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Auto: auto shooter ", group = "Autonomous")
public class AutoAutoHive extends OpMode {
    private Follower follower;
    private final Sensors sensors = new Sensors();
    private final AutoCommon auto = new AutoCommon();


    private Command Routine() {
        return sequential(
                auto.shooterOn(),
                auto.intakeOn(),
                follow(follower, AutoCommon.startToScore()),
                auto.passerOnThenOff(),
                follow(follower, AutoCommon.scoreToPickup()), //ALWAYS RUN
                conditional(
                        this::gotCluster,

                        sequential(
                            follow(follower, AutoCommon.pickuptosecondscore())
                        ),

                        sequential(
                            follow(follower, AutoCommon.pickupToScore())
                        )
                ),
                auto.passerOnThenOff(),
                auto.shooterOff(),
                auto.intakeOff(),
                follow(follower, AutoCommon.park())
        );
    }



    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(AutoCommon.startPose);
        follower.update();

        auto.initMechanisms(hardwareMap);
        sensors.initCam(hardwareMap, telemetry);
    }

    @Override
    public void init_loop() {
        sensors.runCam(new TelemetryPacket());
        telemetry.addData("Cluster Detected", sensors.clusterDetected);
        telemetry.update();
    }

    public boolean gotCluster() {
        sensors.runCam(new TelemetryPacket());
        telemetry.addData("Cluster Detected", sensors.clusterDetected);
        telemetry.update();

        return sensors.clusterDetected;
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Cluster Detected", sensors.clusterDetected);
        telemetry.update();
    }

    @Override
    public void stop() {
        sensors.close();
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}
