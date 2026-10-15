package org.carlmontrobotics;
import edu.wpi.first.wpilibj.XboxController.Button;


public final class Constants {
    public static final class DrivetrainC {
        public static final double MAX_SPEED_MPS = 4;
        public static final double DEAD_BAND_VALUE = 0.05;
        public static final int FRONT_LEFT_MOTOR_ID = 1;
        public static final int FRONT_RIGHT_MOTOR_ID = 2;
        public static final int BACK_LEFT_MOTOR_ID = 3;
        public static final int BACK_RIGHT_MOTOR_ID = 4;
    }
    public static final class OI {
        public static final class Driver {
            public static final int port = 0;
            public static final int ZERO_GYRO_BUTTON = Button.kRightBumper.value;
            public static final int SLOW_MODE_BUTTON = Button.kLeftBumper.value;
        }
        public static final class Manipulator {
            public static final int port = 1;
        }
        
    }
}
