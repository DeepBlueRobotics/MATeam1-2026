package org.carlmontrobotics;

import org.carlmontrobotics.lib199.MotorConfig;

import edu.wpi.first.wpilibj.XboxController;

public final class Constants {
    public static final class OI {
        public static final class Driver {
            public static final int port = 0;
        }
        public static final class DumperC {
            public static final double DUMPER_FORWARD_SPEED = 0.05; //TODO: these speeds are too slow
            public static final double DUMPER_BACKWARD_SPEED = -0.025;
            public static final int DUMPER_GEAR_RATIO = 20; //TODO: determine gear ratios
            public static final double MIN_ANGLE_DEG = -20; //TODO
            public static final double MAX_ANGLE_DEG = 80;
            public static final MotorConfig DUMPER_MOTOR_TYPE = MotorConfig.NEO_2;
            public static final int DUMPER_MOTOR_ID = 20;
            public static final int RAMP_TRIGGER = XboxController.Axis.kRightTrigger.value;
            public static final double TRIGGER_TOLERANCE = 0.5;
            public static final double RAMP_ROTATION_TOLERANCE_DEG = 5.0;
        }
    }
}
