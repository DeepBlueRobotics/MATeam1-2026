package org.carlmontrobotics;

import org.carlmontrobotics.lib199.MotorConfig;
import edu.wpi.first.wpilibj.XboxController.Axis;
import edu.wpi.first.wpilibj.XboxController.Button;
import edu.wpi.first.wpilibj.XboxController;

public final class Constants {

    public static final class DrivetrainC {
        public static final double WHEEL_DIAMETER_METERS = 0.1016;
        public static final double GEAR_REDUCTION = 6;
        public static final double POSITION_CONVERSION_FACTOR = (WHEEL_DIAMETER_METERS * Math.PI) / GEAR_REDUCTION;
        public static final double VELOCITY_CONVERSION_FACTOR = POSITION_CONVERSION_FACTOR / 60.0;
        public static final double POSITION_TOLERANCE_METERS = 0.05;
        public static final double ROTATION_TOLERANCE_DEGREES = 5;
        public static final double mu = 0.5;
        public static final double g = 9.81;
        public static final double MAX_ACCELERATION_MPS2 = mu * g;
        public static final double ALLOWED_PROFILE_ERROR = 0.1;
        public static final double MAX_SPEED_MPS = 2;
        public static final double MAX_ANGULAR_SPEED_RPS = 3;

        public static final int FL = 0;
        public static final int BL = 1;
        public static final int FR = 2;
        public static final int BR = 3;

        public static final int[] motorIDs = {13, 2, 1, 3};
        public static final boolean[] MOTOR_INVERTED = {true, true, false, false};
        public static final MotorConfig DT_MOTOR_TYPE = MotorConfig.NEO;

        public static double kP = 0.02;
        public static double kI = 0.0;
        public static double kD = 0.0;
    }

    public static final class AutonC {
        public static final double turnkP = 0.01;
        public static final double turnkI = 0.0;
        public static final double turnkD = 0.0;
        public static final double AUTON_DRIVE_PERCENTAGE = 0.2;
        public static final double AUTON_ALIGN_PERCENTAGE = 0.3;
        public static final double RAMP_TILT_THRESHOLD = 8;
    }

    public static final class AutoBalanceC {
        public static double balancekP = 0.015;;
        public static double balancekI = 0.0;
        public static double balancekD = 0.0;
        public static double BALANCE_TOLERANCE_DEG = 2;
        public static double BALANCE_TIME = 2;
        public static double CLIMB_SPEED = 0.2;
        public static double CLIMB_TIME = 1.5;
        public static double SPEED_LIMIT = 0.1;
    }

    public static final class OI {
        public static final double JOY_THRESH = 0.13;

        public static final class Driver {
            public static final int port = 0;

            public static final int ZERO_HEADING_BUTTON = Button.kRightBumper.value;
            public static final int SLOW_MODE_BUTTON = Button.kLeftBumper.value;
            public static final int FIELD_ORIENTATION_BUTTON = Button.kY.value;
            public static final Axis RAMP_BUTTON = Axis.kRightTrigger;
            public static final int BRAKE_BUTTON = Button.kB.value;
            public static final int BALANCE_BUTTON = Button.kX.value;

            public static final double DEAD_BAND_VALUE = 0.05;

            public static final int X = 0;
            public static final int Y = 1;
        }

        public static final class DumperC {
            public static final double DUMPER_FORWARD_SPEED = 0.5;
            public static final double DUMPER_BACKWARD_SPEED = -0.3;
            public static final int DUMPER_GEAR_RATIO = 20;
            public static final double MIN_ANGLE_DEG = 0;
            public static final double MAX_ANGLE_DEG = 120;
            public static final double TOLERANCE_ANGLE_DEG = 5;
            public static final MotorConfig DUMPER_MOTOR_TYPE = MotorConfig.NEO_2;
            public static final int DUMPER_MOTOR_ID = 12;
            public static final Axis RAMP_TRIGGER = XboxController.Axis.kRightTrigger;
            public static final double TRIGGER_TOLERANCE = 0.1;
        }
    }
}
