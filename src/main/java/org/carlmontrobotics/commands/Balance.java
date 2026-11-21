// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.commands;

import static org.carlmontrobotics.Constants.AutonC.*;

import org.carlmontrobotics.subsystems.Drivetrain;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class Balance extends Command {
  Timer timer = new Timer();
  Drivetrain drivetrain;
  double StartTimestamp = Timer.getFPGATimestamp();
  double CurrentTimestamp = Timer.getFPGATimestamp();
  Boolean originalFieldOriented;
  Boolean newFieldOriented;
  /** Creates a new isBalanced. */
  public Balance(Drivetrain drivetrain) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.originalFieldOriented = drivetrain.getIsFieldOriented();
    this.newFieldOriented = drivetrain.getIsFieldOrientedAuton();
    this.drivetrain = drivetrain;
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    // timer.restart();
    // if (newFieldOriented){
    //   drivetrain.setIsFieldOriented(true);
    // } else {
    //   drivetrain.setIsFieldOriented(false);
    // }
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    // drivetrain.drive(drivetrain.getBalanceSpeed(), 0.0, 0.0);
    // if (!(Math.abs(drivetrain.getPitch()) <= BALANCE_ANGLE_DEVIATION_TOLERANCE && drivetrain.getOnBeam())){
    //   CurrentTimestamp = Timer.getFPGATimestamp();
    // }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
    drivetrain.setIsFieldOriented(originalFieldOriented);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return CurrentTimestamp - StartTimestamp > BALANCED_MINIMUM_SECONDS && drivetrain.getIsBalanced();
  }
}
