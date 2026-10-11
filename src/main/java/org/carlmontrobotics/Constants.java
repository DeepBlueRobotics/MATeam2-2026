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
            public static final int CONVEYOR_EJECT_BUTTON = Button.kA.value;
        }
        public static final class Manipulator {
            public static final int port = 1;
        }
    }
    public static final class ConveyorC {
        public static final MotorConfig CONVEYOR_MOTOR_TYPE = MotorConfig.NEO;
        public static final int CONVEYOR_MOTOR_ID = 12; //TODO
        public static final double CONVEYOR_DEFAULT_SPEED = -0.1;
        public static final double CONVEYOR_EJECT_SPEED = 0.1;
        
    }
}
