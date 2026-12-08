package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;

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
    private TLockState tLockState = TLockState.TLock_OFF;

    public void toggleTL() {
        tLockOn = !tLockOn;
        tLockState = tLockOn ? TLockState.TLock_ON : TLockState.TLock_OFF;
    }

    public static class TargetLock {

        public static double getLockAngle(double x, double y, double targetX, double targetY, double width) {
            double a = targetX - x;
            double b = targetY - y;
            double theta = Math.atan2(b, a);

            if (y > width / 2) {
                theta *= -1;
            }

            return theta;
        }
    }
}
