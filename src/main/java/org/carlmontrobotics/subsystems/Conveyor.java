// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;

import java.util.function.DoubleSupplier;

import org.carlmontrobotics.Constants.ConveyorC;
import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.config.SparkBaseConfig;

import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Conveyor extends SubsystemBase {
  /** Creates a new Conveyor. */
  private SparkBase conveyorMotor;
  private RelativeEncoder conveyorEncoder;
  public Conveyor() {
    SparkBaseConfig conveyorConfig = MotorControllerFactory.sparkConfig(MotorConfig.NEO);
    conveyorConfig.inverted(ConveyorC.CONVEYOR_INVERT);
    conveyorMotor = MotorControllerFactory.createSpark(ConveyorC.CONVEYOR_MOTOR_ID, ConveyorC.CONVEYOR_MOTOR_TYPE, conveyorConfig);
    conveyorEncoder = conveyorMotor.getEncoder();
  }

  public void runConveyor(double conveyorSpeed) {
    conveyorMotor.set(conveyorSpeed);
  }

  public double getSpeed() {
    return conveyorEncoder.getVelocity();
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
  @Override
  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);
    builder.setSmartDashboardType("Conveyor");
    builder.addDoubleProperty("Conveyor Speed", () -> this.getSpeed(), null);
  }

  
}
