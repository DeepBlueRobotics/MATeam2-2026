// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics;

import edu.wpi.first.wpilibj.StadiaController.Button;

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
            public static final int TURN_ON_BACK_AXIS_BUTTON = Button.kLeftBumper.value;
            public static final int port = 0;
            public static final double kP = 0.04;
            public static final double kI = 0;
            public static final double kD = 0;
            public static final double MOTOR_SLOWDOWN = 0.4;
            public static final int FRONT_LEFT_MOTOR_ID = 1;
            public static final int FRONT_RIGHT_MOTOR_ID = 2;
            public static final int BACK_LEFT_MOTOR_ID = 3;
            public static final int BACK_RIGHT_MOTOR_ID = 4;
        }
        public static final class Manipulator {
            public static final int port = 1;
            public static final double CONVEYOR_SPEED = 0.65;
        }
    }
    public static final class AutonTimer {
        public static final double END_TIMER = 2;
    }
}
