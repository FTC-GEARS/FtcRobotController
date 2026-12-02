package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Auto: pickup shooter ", group = "Autonomous")
public class Autopickup extends OpMode {
    private Follower follower;
    private final AutoCommon auto = new AutoCommon();

    private Command autoRoutine() {
        return sequential(
                auto.shooterOn(),
                auto.intakeOn(),
                follow(follower, AutoCommon.startToScore()),
                auto.passerOnThenOff(),
                follow(follower, AutoCommon.scoreToPickup()),
                follow(follower, AutoCommon.pickupToScore()),
                follow(follower, AutoCommon.pickuptosecondscore()),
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
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose(); //saves your position in that file
    }
}
