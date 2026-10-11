// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.commands;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import org.carlmontrobotics.Constants.DrivetrainC;
import org.carlmontrobotics.subsystems.Drivetrain;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class TeleopDrive extends Command {
  /*Creates a new TeleopDrive*/
  Drivetrain drivetrain;
  DoubleSupplier forward;
  DoubleSupplier swerve;
  DoubleSupplier rotation;
  BooleanSupplier babyMode;
  BooleanSupplier PID;
  public TeleopDrive(Drivetrain drivetrain, DoubleSupplier forward, DoubleSupplier swerve, DoubleSupplier rotation, BooleanSupplier babyMode, BooleanSupplier PID) {
    this.forward = forward;
    this.swerve = swerve;
    this.rotation = rotation;
    this.drivetrain = drivetrain;
    this.babyMode = babyMode;
    this.PID = PID;
    // Use addRequirements() here to declare subsystem dependencies.
    addRequirements(drivetrain);
  }

// Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    if(babyMode.getAsBoolean()){ 
      drivetrain.mecanumDriveCartesian(
        MathUtil.applyDeadband(forward.getAsDouble() * DrivetrainC.BABY_MODE_SLOWDOWN, DrivetrainC.DEAD_BAND_VALUE), 
        MathUtil.applyDeadband(swerve.getAsDouble() * DrivetrainC.BABY_MODE_SLOWDOWN,DrivetrainC.DEAD_BAND_VALUE),
        MathUtil.applyDeadband(rotation.getAsDouble() * DrivetrainC.BABY_MODE_SLOWDOWN, DrivetrainC.DEAD_BAND_VALUE),
        drivetrain.getPID());
    } else {
      drivetrain.mecanumDriveCartesian(
        MathUtil.applyDeadband(forward.getAsDouble() * DrivetrainC.MOTOR_SLOWDOWN, DrivetrainC.DEAD_BAND_VALUE), 
        MathUtil.applyDeadband(swerve.getAsDouble() * DrivetrainC.MOTOR_SLOWDOWN,DrivetrainC.DEAD_BAND_VALUE),
        MathUtil.applyDeadband(rotation.getAsDouble() * DrivetrainC.MOTOR_SLOWDOWN, DrivetrainC.DEAD_BAND_VALUE),
        drivetrain.getPID()
        );
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
