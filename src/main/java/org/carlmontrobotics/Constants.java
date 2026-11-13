package org.carlmontrobotics;

import org.carlmontrobotics.lib199.MotorConfig;

import edu.wpi.first.wpilibj.XboxController.Button;

public final class Constants {
    public static final class OI {
        public static final class Driver {
            public static final int port = 0;
        }
        public static final class DumperC {
            public static final double DUMPER_FORWARD_SPEED = 0.05;
            public static final double DUMPER_BACKWARD_SPEED = -0.05;
            public static final MotorConfig DUMPER_MOTOR_TYPE = MotorConfig.NEO;
            public static final int DUMPER_MOTOR = 20;
            public static final int RAMP_BUTTON = Button.kRightBumper.value;
        }
    }
}
