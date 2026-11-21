// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.commands.auton;

import org.carlmontrobotics.Constants.Auton;
import org.carlmontrobotics.subsystems.Drivetrain;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class AutonDrive extends Command {
  /** Creates a new AutonDrive. */
  Drivetrain drivetrain;
  Boolean originalFieldOriented;
  Boolean newFieldOriented;
  Timer timer = new Timer();
  public AutonDrive(Drivetrain drivetrain) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.drivetrain = drivetrain;
    this.originalFieldOriented = drivetrain.getIsFieldOriented();
    this.newFieldOriented = drivetrain.getIsFieldOrientedAuton();
    addRequirements(drivetrain);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    timer.restart();
    if (newFieldOriented){
      drivetrain.setIsFieldOriented(true);
    } else {
      drivetrain.setIsFieldOriented(false);
    }
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    drivetrain.drive(Auton.AUTON_SPEED, 0, 0);
  }

  // Called once the command ends or is interrupted.
  @Override
  public  void end(boolean interrupted) {
    drivetrain.drive(0, 0, 0);
    drivetrain.setIsFieldOriented(originalFieldOriented);
   }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return timer.get() > Auton.DRIVE_TIME;
    }
    
}
