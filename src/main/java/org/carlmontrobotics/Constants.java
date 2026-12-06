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
            public static final int CONVEYOR_EJECT_BUTTON = Button.kA.value;
            public static final int RESET_HEADING_BUTTON = Button.kY.value;
        }
    }
    public static final class DrivetrainC {
        //TODO: test values and see if changes are needed
        public static final double DEAD_BAND_VALUE = 0.05;
        public static final double SLOW_DRIVE_SLOWDOWN = 0.4; //percentage of speed
        public static final double BABY_MODE_SLOWDOWN = 0.2; //percentage of speed
        public static final double MOTOR_SLOWDOWN = 0.7;
        public static final double MAX_SPEED = 1; // meters per second
        //motor configs (FrontLeft, BackLeft, FrontRight, BackRight)
        public static final int[] DRIVE_MOTOR_IDS = {1, 3, 2, 4};
        public static final MotorConfig DRIVE_MOTOR_TYPE = MotorConfig.NEO;
        public static final double[] kP = {0.1, 0.1, 0.1, 0.1}; // TODO
        public static final double[] kI = {0.0, 0.0, 0.0, 0.0};
        public static final double[] kD = {0.0, 0.0, 0.0, 0.0};
        public static final double MAX_ACCEL = 0.5 * 9.8; //TODO
        public static final boolean[] INVERTED = {true, true, false, false};
        public static final double GEAR_RATIO = 72.0 / 11.0; //tooth count count_out / count_in
        public static final double WHEEL_DIAMETER_METERS = Units.inchesToMeters(4.0);
        public static final double POSITION_CONVERSION_FACTOR = WHEEL_DIAMETER_METERS * Math.PI * GEAR_RATIO / 60;
        public static final double VELOCITY_CONVERSION_FACTOR = WHEEL_DIAMETER_METERS * Math.PI * GEAR_RATIO;
    }
    
    public static final class ConveyorC {
        public static final MotorConfig CONVEYOR_MOTOR_TYPE = MotorConfig.NEO;
        public static final int CONVEYOR_MOTOR_ID = 20; //TODO
        public static final double CONVEYOR_DEFAULT_SPEED = -0.15;
        public static final double CONVEYOR_EJECT_SPEED = 0.15;
        public static final boolean CONVEYOR_INVERT = true; //TODO
    }

    public static final class Auton {
        public static final double PUT_BLOCK_TIME = 3.0; //TODO
        public static final double DRIVE_TIME = 2.25; //TODO
        public static final double AUTON_SPEED = 0.15; 
    }
    public static final class AutonC {
        public static final double BALANCE_ANGLE_DEVIATION_TOLERANCE = 3;
        public static final double BALANCE_KP = 0.0;
        public static final double BALANCE_KI = 0.0;
        public static final double BALANCE_KD = 0.0;
        public static final double BALANCE_MAX_SPEED = 0.25;
        public static final double BALANCED_MINIMUM_SECONDS = 2;
        public static final double BALANCE_NO_PID_SPEED = 0.1;
    }
}

