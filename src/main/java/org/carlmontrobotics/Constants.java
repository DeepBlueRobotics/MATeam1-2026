package org.carlmontrobotics;

import org.carlmontrobotics.lib199.MotorConfig;

import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.XboxController.Axis;

public final class Constants {
    public static final class OI {
        public static final double JOY_THRESH = 0.13;
        public static final class Driver {
            public static final int port = 0;
        }
        public static final class DumperC {
            public static final double DUMPER_FORWARD_SPEED = 0.5; 
            public static final double DUMPER_BACKWARD_SPEED = -0.3;
            public static final int DUMPER_GEAR_RATIO = 20;

            public static final double MIN_ANGLE_DEG = 0;
            public static final double MAX_ANGLE_DEG = 80;
            public static final double TOLERANCE_ANGLE_DEG = 5; 
        
            public static final MotorConfig DUMPER_MOTOR_TYPE = MotorConfig.NEO_2;
            public static final int DUMPER_MOTOR_ID = 12;

            public static final Axis RAMP_TRIGGER = XboxController.Axis.kRightTrigger;
            public static final double TRIGGER_TOLERANCE = 0.1;
        }
    }
}
