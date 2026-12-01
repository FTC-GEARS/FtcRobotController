package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@Utility(name = "Util: Garage Door Servo Setup")
public class GarageDoorServoSetup extends OpMode {

    private static final double STEP = 0.1;

    private Servo door1;
    private Servo door2;
    private double pos = 0.5;

    @Override
    public void init() {
        door1 = hardwareMap.get(Servo.class, "garagedoor1");
        door2 = hardwareMap.get(Servo.class, "garagedoor2");

        door1.setDirection(Servo.Direction.FORWARD);
        door2.setDirection(Servo.Direction.REVERSE);

        door1.setPosition(pos);
        door2.setPosition(pos);
    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection();
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) {
            pos = Range.clip(Math.round((pos + STEP) * 10.0) / 10.0, 0.0, 1.0);
            door1.setPosition(pos);
            door2.setPosition(pos);
        } else if (gamepad1.dpadDownWasPressed()) {
            pos = Range.clip(Math.round((pos - STEP) * 10.0) / 10.0, 0.0, 1.0);
            door1.setPosition(pos);
            door2.setPosition(pos);
        }

        telemetry.addData("garagedoor1 (FWD)", door1.getPosition());
        telemetry.addData("garagedoor2 (REV)", door2.getPosition());
        telemetry.addLine("D-Pad Up / Down: +/- 0.1");
        telemetry.update();
    }
}
