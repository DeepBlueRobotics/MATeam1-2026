// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics;

import org.carlmontrobotics.lib199.MotorConfig;

import edu.wpi.first.wpilibj.XboxController.Button;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
    public static final class OI {
        public static final class Driver {
            public static final int port = 0;
        }
        public static final class Manipulator {
            public static final int port = 1;
        }

        public static final class RampC {
            public static final int RAMP_MOTOR_ID = 20;
            public static final double RAMP_FORWARD_SPEED = 0.1;
            public static final double RAMP_BACKWARD_SPEED = -0.2;
            // The speed is higher because there are no cubes when the ramp is resetting.
            public static final boolean RAMP_INVERTED = true;

            public static final int GEAR_RATIO = 20;
            // WILL CHANGE LATER IF NECESSARY
            public static final int POSITION_CONVERSION_FACTOR = 360 / GEAR_RATIO;
            public static final double VELOCITY_CONVERSION_FACTOR = 6.0 / GEAR_RATIO;

            public static final MotorConfig RAMP_MOTOR_TYPE = MotorConfig.NEO_2;
            public static final int RAMP_BUTTON = Button.kLeftBumper.value;

            public static final int REVERSE_MAX_RAMP_ANGLE = 10;
            public static final int FORWARD_MAX_RAMP_ANGLE = 100;
        }
    }
}