// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics;

//199 files
// import org.carlmontrobotics.subsystems.*;
// import org.carlmontrobotics.commands.*;
import static org.carlmontrobotics.Constants.OI;

import org.carlmontrobotics.Constants.OI;
import org.carlmontrobotics.Constants.OI.Driver;
import org.carlmontrobotics.commands.TeleopDrive;
import org.carlmontrobotics.commands.auton.AutonConveyor;
import org.carlmontrobotics.commands.auton.AutonDrive;
import org.carlmontrobotics.subsystems.Drivetrain;
import org.carlmontrobotics.commands.Balance;
import org.carlmontrobotics.commands.ConveyorDefault;
import org.carlmontrobotics.commands.EjectConveyor;
import org.carlmontrobotics.subsystems.Conveyor;

//controllers
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController.Axis;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
//commands
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.PrintCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;

//control bindings
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.POVButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class RobotContainer {

  //1. using GenericHID allows us to use different kinds of controllers
  //2. Use absolute paths from constants to reduce confusion
  public final GenericHID driverController = new GenericHID(OI.Driver.port);
  public final Drivetrain drivetrain = new Drivetrain();
  public final Conveyor conveyor = new Conveyor();

  public RobotContainer() {
    setDefaultCommands();
    setBindingsDriver();
    setBindingsManipulator();
    registerAutoCommands();
  }

  private void setDefaultCommands() {
    drivetrain.setDefaultCommand(new TeleopDrive(
      drivetrain,
      () -> ProcessedAxisValue(driverController, Axis.kLeftY),
      () -> ProcessedAxisValue(driverController, Axis.kLeftX),
      () -> ProcessedAxisValue(driverController, Axis.kRightX),
      () -> driverController.getRawButton(OI.Driver.SLOW_DRIVE_BUTTON)
    ));
    conveyor.setDefaultCommand(new ConveyorDefault(conveyor));
  } 
  
  private void setBindingsManipulator() {}
  private void registerAutoCommands() {}
  

  
  private void setBindingsDriver() {
    new JoystickButton(driverController, Driver.CONVEYOR_EJECT_BUTTON)
    .whileTrue(new EjectConveyor(conveyor));

    new JoystickButton(driverController, OI.Driver.RESET_HEADING_BUTTON)
    .onTrue(new InstantCommand(()->drivetrain.resetHeading(), drivetrain));
  }

  
  public Command getAutonomousCommand() {
    return new SequentialCommandGroup(new AutonConveyor(conveyor), new AutonDrive(drivetrain), new Balance(drivetrain));
  }

  /**
   * Flips an axis' Y coordinates upside down, but only if the select axis is a joystick axis
   * 
   * @param hid The controller/plane joystick the axis is on
   * @param axis The processed axis
   * @return The processed value.
   */
  private double getStickValue(GenericHID hid, Axis axis) {
    return hid.getRawAxis(axis.value) * (axis == Axis.kLeftY || axis == Axis.kRightY ? -1 : 1);
  }
  /**
   * Processes an input from the joystick into a value between -1 and 1, sinusoidally instead of linearly
   * 
   * @param value The value to be processed.
   * @return The processed value.
   */
  private double inputProcessing(double value) {
    double processedInput;
    // processedInput =
    // (((1-Math.cos(value*Math.PI))/2)*((1-Math.cos(value*Math.PI))/2))*(value/Math.abs(value));
    processedInput = Math.copySign(((1 - Math.cos(value * Math.PI)) / 2) * ((1 - Math.cos(value * Math.PI)) / 2),
        value);
    return processedInput;
  }
  /**
   * Combines both getStickValue and inputProcessing into a single function for processing joystick outputs
   * 
   * @param hid The controller/plane joystick the axis is on
   * @param axis The processed axis
   * @return The processed value.
   */
  private double ProcessedAxisValue(GenericHID hid, Axis axis){
    return inputProcessing(getStickValue(hid, axis));
  }
}
