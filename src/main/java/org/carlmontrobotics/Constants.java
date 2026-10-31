package org.carlmontrobotics;

import org.carlmontrobotics.lib199.MotorConfig;

// lib199
import edu.wpi.first.wpilibj.XboxController.Button;


public final class Constants {
    public static final class DrivetrainC {
        public static final double MAX_SPEED_MPS = 4;
        public static final double MAX_ANGULAR_SPEED_RPS = 3;

        public static final int FL = 0;
        public static final int BL = 1;
        public static final int FR = 2;
        public static final int BR = 3;

        public static final int FRONT_LEFT_MOTOR_ID = 1;
        public static final int FRONT_RIGHT_MOTOR_ID = 13;
        public static final int BACK_LEFT_MOTOR_ID = 2;
        public static final int BACK_RIGHT_MOTOR_ID = 3;

        public static final MotorConfig DT_MOTOR_CONFIG = MotorConfig.NEO;

        public static final double wheelBase = 0.3; // TODO
        public static final double trackWidth = 0.3; 

        public static final double wheelDiameterMeters = 0.15; // TODO
        public static final double GEAR_REDUCTION = 8.5; 
        public static final double POSITION_CONVERSION_FACTOR = (wheelDiameterMeters * Math.PI) / GEAR_REDUCTION;
        public static final double VELOCITY_CONVERSION_FACTOR = POSITION_CONVERSION_FACTOR / 60.0;

        public static final double kP = 0.1;
        public static final double kI = 0.0;
        public static final double kD = 0.0;
    
    }
    public static final class OI {
        public static final class Driver {
            public static final int port = 0;
            public static final int ZERO_GYRO_BUTTON = Button.kRightBumper.value;
            public static final int SLOW_MODE_BUTTON = Button.kLeftBumper.value;
        }
        public static final class Manipulator {
            public static final int port = 1;
            public static final double DEAD_BAND_VALUE = 0.05;
        }
        
    }
}
