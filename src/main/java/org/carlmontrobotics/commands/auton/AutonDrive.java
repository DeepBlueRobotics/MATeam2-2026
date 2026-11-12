// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.commands.auton;

import static org.carlmontrobotics.Constants.DrivetrainC.BABY_MODE_SLOWDOWN;
import static org.carlmontrobotics.Constants.DrivetrainC.SLOW_DRIVE_SLOWDOWN;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import org.carlmontrobotics.Constants.Auton;
import org.carlmontrobotics.Constants.DrivetrainC;
import org.carlmontrobotics.subsystems.Drivetrain;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class AutonDrive extends Command {
  /** Creates a new AutonDrive. */
  Drivetrain drivetrain;

  Timer timer = new Timer();
  public AutonDrive(Drivetrain drivetrain) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.drivetrain = drivetrain;
    addRequirements(drivetrain);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    timer.restart();
 
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    if (timer.get() > Auton.PUT_BLOCK_TIME) {
      drivetrain.drive(Auton.AUTON_SPEED, 0, 0);
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public  void end(boolean interrupted) {
    drivetrain.drive(0, 0, 0);
   }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return timer.get() > Auton.DRIVE_TIME;
    }
    
}
