package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.HashMap;
import java.util.Map;

public class MACROS {

    private HardwareMap hwMap;
    private Follower follower;

    public boolean tLockOn = false;



    public void initMacros(HardwareMap hardwareMap, Follower follower) {
        this.hwMap = hardwareMap;
        this.follower = follower;
    }

    public enum TLockState {
        TLock_ON(1.0),
        TLock_OFF(0.0);

        public final double state;

        TLockState(double state) {
            this.state = state;
        }
    }

    public enum Color{ //X POS
        RED(50),
        BLUE(75);

        public final double hx;
        Color(int hx) { this.hx = hx;}
    }

    public enum Side{ //Y POS
        AUD(30),
        SCO(90);

        public final double hy;
        Side(int hy) { this.hy = hy;}
    }


    private TLockState tLockState = TLockState.TLock_OFF;
    public static Color color = Color.RED;
    public static Side side = Side.AUD;

    public void toggleTL() {
        tLockOn = !tLockOn;
        tLockState = tLockOn ? TLockState.TLock_ON : TLockState.TLock_OFF;
    }

    public void toggleColor(){
        MACROS.color = this.color == Color.RED ? Color.BLUE : Color.RED;
    }


    public static void toggleSide(boolean side){
        MACROS.side = side ? Side.AUD : Side.SCO;
    }
    public static class TargetLock {


        public static double getLockAngle(double x, double y, double width) {

            toggleSide(y > width / 2);

            double a = color.hx - x;
            double b = side.hy - y;


            double theta = Math.atan2(b, a);

            if (side == Side.AUD){
                theta *= -1;
            }

            return theta;
        }
    }
}



//RE_DO HOW THE LISTS ARE. MAYBE DO A PER SIDE THING SO IT WOUILD BE MAINLIST[COLOR[SIDE[X/Y]]]