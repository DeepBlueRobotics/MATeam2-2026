// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsytems;

import org.carlmontrobotics.Constants.ConveyorC;
import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

import com.revrobotics.spark.SparkBase;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Conveyor extends SubsystemBase {
  /** Creates a new Conveyor. */
  SparkBase conveyorMotor;
  public Conveyor() {
    conveyorMotor = MotorControllerFactory.createSpark(ConveyorC.CONVEYOR_MOTOR_ID, ConveyorC.CONVEYOR_MOTOR_TYPE);
  }

  public void runConveyor(double conveyorSpeed) {
    conveyorMotor.set(conveyorSpeed);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
