package org.carlmontrobotics;

import org.carlmontrobotics.lib199.MotorConfig;

// lib199
import edu.wpi.first.wpilibj.XboxController.Button;


public final class Constants {
    public static final class DrivetrainC {
        public static final double robotPeriod = 0.02;
        
        public static final double WHEEL_BASE = 0.3; // TODO
        public static final double TRACK_WIDTH = 0.3; 

        public static final double WHEEL_DIAMETER_METERS = 0.15; // TODO
        public static final double GEAR_REDUCTION = 8.5; 
        public static final double POSITION_CONVERSION_FACTOR = (WHEEL_DIAMETER_METERS * Math.PI) / GEAR_REDUCTION;
        public static final double VELOCITY_CONVERSION_FACTOR = POSITION_CONVERSION_FACTOR / 60.0;
        public static final double POSITION_TOLERANCE_METERS = 0.05; // 5 cm
        public static final double ROTATION_TOLERANCE_RADIANS = Math.toRadians(5); // 5 degrees
        
        public static final double mu = 1; // static friction coefficient
        public static final double g = 9.81;
        public static final double MAX_ACCELERATION_MPS2 = mu * g; // max acc = mu * 9.81 m/s^2
        
        public static final double MAX_SPEED_MPS = 2;
        public static final double MAX_ANGULAR_SPEED_RPS = 3;
        public static final double TRACK_RADIUS = Math.hypot(WHEEL_BASE / 2.0, TRACK_WIDTH / 2.0);
        public static final double MAX_ANGULAR_ACCEL_RPS2 = MAX_ACCELERATION_MPS2 / TRACK_RADIUS;

        public static final int FL = 0;
        public static final int BL = 1;
        public static final int FR = 2;
        public static final int BR = 3;

        public static final int X = 0;
        public static final int Y = 1;

        public static final int FRONT_LEFT_MOTOR_ID = 1;
        public static final int FRONT_RIGHT_MOTOR_ID = 13;
        public static final int BACK_LEFT_MOTOR_ID = 2;
        public static final int BACK_RIGHT_MOTOR_ID = 3;

        public static final MotorConfig DT_MOTOR_CONFIG = MotorConfig.NEO;

        public static final double kP = 0.1; //TODO: tune pid
        public static final double kI = 0.0;
        public static final double kD = 0.0;
        public static final double kP_ROTATION = 0.1;
        public static final double kI_ROTATION = 0.0;
        public static final double kD_ROTATION = 0.0;
        public static final double kP_TRANSLATION = 0.1;
        public static final double kI_TRANSLATION = 0.0;
        public static final double kD_TRANSLATION = 0.0;
    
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
