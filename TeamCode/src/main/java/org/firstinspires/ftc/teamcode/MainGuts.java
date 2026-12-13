package org.firstinspires.ftc.teamcode;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.MotorControlAlgorithm;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.MACROS;

@Config
public class MainGuts {

    private static double p = 54.3623, i = 0.0000, d = 5.4362, f = 12.1345;

    private DcMotorEx shooter, passer;
    private Servo gDoorL, gDoorR;

    private double shooterRPM;
    private double maxPasser = 0.8;
    private double pos = 0.5;

    MACROS macros = new MACROS();


    public enum PasserState {
        MOTOR_ON,
        MOTOR_OFF,
        MOTOR_REVERSE
    }

    public enum ShooterState {
        MOTOR_ON,
        MOTOR_OFF,
    }

    public enum GDoorState {
        OPEN,
        CLOSED,
    }

    private ElapsedTime timer = new ElapsedTime();
    private boolean isTimerActive = false;

    private PasserState passerState = PasserState.MOTOR_OFF;
    private ShooterState shooterState = ShooterState.MOTOR_OFF;
    private GDoorState gDoorState = GDoorState.CLOSED;

    public void setPasserState(MainGuts.PasserState state) {
        this.passerState = state;
        switch (passerState) {
            case MOTOR_ON:
                passer.setPower(maxPasser);
                break;
            case MOTOR_REVERSE:
                timer.reset();
                isTimerActive = true;
                if (isTimerActive) {
                    passer.setPower(-maxPasser);

                }
                break;
            case MOTOR_OFF:
                passer.setPower(0.0);
                break;
            default:
                passer.setPower(0.0);
                break;
        }
    }

    public void initGuts(HardwareMap hardwareMap, double maxPasser, double shooterRPM) {
        this.maxPasser = maxPasser;
        this.shooterRPM = shooterRPM;

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        passer = hardwareMap.get(DcMotorEx.class, "transfer");
        gDoorL = hardwareMap.get(Servo.class, "garagedoorL");
        gDoorR = hardwareMap.get(Servo.class, "garagedoorR");

        shooter.setDirection(DcMotor.Direction.REVERSE);
        passer.setDirection(DcMotor.Direction.REVERSE);
        gDoorR.setDirection(Servo.Direction.FORWARD);
        gDoorL.setDirection(Servo.Direction.REVERSE);

        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        passer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, i, d, f, MotorControlAlgorithm.PIDF));
    }

    public void updateShooter(double shooterRPM) {
        this.shooterRPM = shooterRPM;
        if (shooterState == ShooterState.MOTOR_ON) {
            setShooterOn();
        }
    }

    private void setShooterOn() {
        /*if (!macros.tLockOn){
            shooter.setVelocity(shooterRPM);
        }
        else {
            shooter.setVelocity(MACROS.TargetLock.getLockRpm());
        }*/
        shooter.setVelocity(shooterRPM);
        //shooter.setVelocityPIDFCoefficients(p, i, d, f);
        //shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void togglePasser() {
        if (passerState != PasserState.MOTOR_ON) {

            passerState = PasserState.MOTOR_ON;
        } else {

            passerState = PasserState.MOTOR_OFF;

        }
        setPasserState(passerState);
    }

    public void reversePasser(boolean toState) {
        if(toState) {
            passerState = PasserState.MOTOR_REVERSE;
        }
        else{
            passerState = PasserState.MOTOR_OFF;
        }

        setPasserState(passerState);
    }
    public void toggleShooter() {
        if (shooterState == ShooterState.MOTOR_OFF) {
            shooterState = ShooterState.MOTOR_ON;
            setShooterOn();
        } else {
            shooterState = ShooterState.MOTOR_OFF;
            shooter.setPower(0.0);
        }

    }

    public void doorOpen(){
        gDoorR.setPosition(0);
        gDoorL.setPosition(0);
    }

    public void doorClose(){
        gDoorR.setPosition(1);
        gDoorL.setPosition(1);

    }



    public PasserState getPasserState() {
        return passerState;
    }

    public ShooterState getShooterState() {
        return shooterState;
    }

    public String getPasserPower() {
        return Double.toString( passer != null ? passer.getPower() : 0.0);

    }

    public double getShooterVelocity() {
        return shooter != null ? shooter.getVelocity() : 0.0;
    }
}
