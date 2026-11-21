package org.carlmontrobotics;

import org.carlmontrobotics.lib199.MotorConfig;

import edu.wpi.first.wpilibj.XboxController.Axis;

import edu.wpi.first.wpilibj.XboxController.Button;


public final class Constants {
    public static final class DrivetrainC {
        public static final double WHEEL_DIAMETER_METERS = 0.15; // TODO
        public static final double GEAR_REDUCTION = 8.5; 
        public static final double POSITION_CONVERSION_FACTOR = (WHEEL_DIAMETER_METERS * Math.PI) / GEAR_REDUCTION;
        public static final double VELOCITY_CONVERSION_FACTOR = POSITION_CONVERSION_FACTOR / 60.0;
        public static final double POSITION_TOLERANCE_METERS = 0.05; // 5 cm
        public static final double ROTATION_TOLERANCE_DEGREES = 5; // 5 degrees
        
        public static final double mu = 0.5; // static friction coefficient
        public static final double g = 9.81;
        public static final double MAX_ACCELERATION_MPS2 = mu * g; // max acc = mu * 9.81 m/s^2
        public static final double allowedProfileError = 0.1;
        
        public static final double MAX_SPEED_MPS = 2;
        public static final double MAX_ANGULAR_SPEED_RPS = 3;

        public static final int FL = 0;
        public static final int BL = 1;
        public static final int FR = 2;
        public static final int BR = 3;

        //for pos controllers
        public static final int X = 0;
        public static final int Y = 1;

        //DO NOT CHANGE!!
        public static final int[] motorIDs = {1, 13, 2, 3}; // FL, BL, FR, BR
        
        public static final MotorConfig DT_MOTOR_TYPE = MotorConfig.NEO;

        public static double kP = 0.1; //TODO: tune pid. change to final
        public static double kI = 0.0;
        public static double kD = 0.0;
    
    }
    public static final class AutonC {
        public static final double AUTON_DRIVE_PERCENTAGE = 0.3;
        public static final double AUTON_ALIGN_PERCENTAGE = 0.1;
        public static final double turnkP = 0.02; 
        public static final double turnkI = 0.0; 
        public static final double turnkD = 0.0; 
    }
    public static final class AutoBalanceC {
        public static double balancekP = 0.015;;
        public static double balancekI = 0.0;
        public static double balancekD = 0.0;
        public static double BALANCE_TOLERANCE_DEG = 5;
        public static double BALANCE_TIME = 2;
        public static double CLIMB_SPEED = 0.2;
        public static double CLIMB_TIME = 1.5;
        public static double SPEED_LIMIT = 0.25;
    }
    public static final class OI {
        public static final class Driver {
            //may change
            public static final int port = 0;
            public static final int ZERO_GYRO_BUTTON = Button.kRightBumper.value;
            public static final int SLOW_MODE_BUTTON = Button.kLeftBumper.value;
            public static final int FIELD_ORIENTATION_BUTTON = Button.kY.value;
            public static final Axis RAMP_BUTTON = Axis.kRightTrigger;
            public static final int BRAKE_BUTTON = Button.kB.value;
            public static final int BALANCE_BUTTON = Button.kX.value;
        }
        public static final class Manipulator {
            public static final int port = 1;
            public static final double DEAD_BAND_VALUE = 0.05;
        }
    }
}
