// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics;

import org.carlmontrobotics.lib199.MotorConfig;

import edu.wpi.first.math.util.Units;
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
            public static final int SLOW_DRIVE_BUTTON = Button.kRightBumper.value;
        }
        public static final class Manipulator {
            public static final int port = 1;
        }
    }
    public static final class DrivetrainC{
        //TODO: test values and see if changes are needed
        public static final double DEAD_BAND_VALUE = 0.2;
        public static final double SLOW_DRIVE_SLOWDOWN = 0.4; //percentage of speed
        public static final double BABY_MODE_SLOWDOWN = 0.2; //percentage of speed
        public static final double MOTOR_SLOWDOWN = 0.5; //percentage of speed
        public static final double MAX_SPEED = 2.0; // meters per second
        public static final double MAX_TURN_SPEED = 20; // degrees per second
        //motor configs (FrontLeft, BackLeft, FrontRight, BackRight)
        public static final int[] DRIVE_MOTOR_IDS = {1, 3, 2, 4};
        public static final MotorConfig DRIVE_MOTOR_TYPE = MotorConfig.NEO;
        public static final double[] kP = {0.0, 0.0, 0.0, 0.0};
        public static final double[] kI = {0.0, 0.0, 0.0, 0.0};
        public static final double[] kD = {0.0, 0.0, 0.0, 0.0};
        public static final boolean[] INVERTED = {true, true, false, false};
        public static final double GEAR_RATIO = 11 / 72; //tooth count count_in / count_out
        public static final double WHEEL_DIAMETER_METERS = Units.inchesToMeters(0.0);
    }
}
