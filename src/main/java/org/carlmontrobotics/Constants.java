package org.carlmontrobotics;

import org.carlmontrobotics.lib199.MotorConfig;

public final class Constants {
    public static final class RampC {
        public static final int RAMP_MOTOR_ID = 8;
        public static final MotorConfig MOTOR_CONFIG = MotorConfig.NEO;
        public static final double kP = 0.0;
        public static final double kI = 0.0; // keep at 0.0
        public static final double kD = 0.0;
        public static final double kFF = 0.0;

        public static final double gearRatio = 30.0; // TODO
        public static final double positionConversionFactor = 360.0 / gearRatio; 


    }
    public static final class OI {
        public static final class Driver {
            public static final int port = 0;
        }
        public static final class Manipulator {
            public static final int port = 1;
        }
    }
}
