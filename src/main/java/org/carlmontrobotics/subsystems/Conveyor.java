// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;
import org.carlmontrobotics.Constants.OI.Manipulator;
import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

import com.revrobotics.spark.SparkBase;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Conveyor extends SubsystemBase {
  SparkBase conveyorMotor;
  /** Creates a new Conveyer. */
  public Conveyor() {
    conveyorMotor = MotorControllerFactory.createSpark(1, MotorConfig.NEO);
  }

  public void turnConveyor(){
    conveyorMotor.set(Manipulator.CONVEYOR_SPEED);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
