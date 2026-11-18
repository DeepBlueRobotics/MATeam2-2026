// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.commands;

import static org.carlmontrobotics.Constants.AutonC.BALANCE_ANGLE_DEVIATION_TOLERANCE;

import org.carlmontrobotics.subsystems.Drivetrain;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class isBalanced extends Command {
  Timer timer = new Timer();
  Drivetrain drivetrain;
  double StartTimestamp = Timer.getFPGATimestamp();
  double CurrentTimestamp = Timer.getFPGATimestamp();
  /** Creates a new isBalanced. */
  public isBalanced(Drivetrain drivetrain) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.drivetrain = drivetrain;
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    timer.start();
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    if (!(Math.abs(drivetrain.getPitch()) < BALANCE_ANGLE_DEVIATION_TOLERANCE)){
      StartTimestamp = Timer.getFPGATimestamp();
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    drivetrain.setIsBalanced();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return CurrentTimestamp - StartTimestamp > 2;
  }
}
