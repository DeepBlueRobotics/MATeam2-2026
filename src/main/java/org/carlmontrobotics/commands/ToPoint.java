// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.commands;

import java.util.function.DoubleSupplier;

import org.carlmontrobotics.subsystems.Drivetrain;

import static org.carlmontrobotics.Constants.AutonC.DEVIATION_TOLERANCE;
import static org.carlmontrobotics.Constants.DrivetrainC.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.MecanumDriveWheelSpeeds;
import edu.wpi.first.wpilibj.drive.MecanumDrive;
import edu.wpi.first.wpilibj2.command.Command;
public class ToPoint extends Command {
  /** Creates a new ToBalanceBeam. */
  Drivetrain drivetrain;
  DoubleSupplier forwardPosition;
  DoubleSupplier swervePosition;
  Rotation2d angularPosition;
  public ToPoint(Drivetrain drivetrain, DoubleSupplier forwardPosition, DoubleSupplier swervePosition, Rotation2d angularPosition) {
    // Add your commands in the addCommands() call, e.g.
    // addCommands(new FooCommand(), new BarCommand());
    this.drivetrain = drivetrain;
    this.forwardPosition = forwardPosition;
    this.swervePosition = swervePosition;
    this.angularPosition = angularPosition;
  }
  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    double[] speeds = calculateWheelSpeeds();
    drivetrain.drive(speeds[0], speeds[1], speeds[2]);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return (Math.abs(drivetrain.getPose2d().getX()) - Math.abs(swervePosition.getAsDouble())) < DEVIATION_TOLERANCE
    && (Math.abs(drivetrain.getPose2d().getY()) - Math.abs(forwardPosition.getAsDouble())) < DEVIATION_TOLERANCE;
  }

  private double[] calculateWheelSpeeds(){
    Pose2d initPosition = drivetrain.getPose2d();
    Pose2d targetPosition = new Pose2d(
      forwardPosition.getAsDouble(),
      swervePosition.getAsDouble(),
      angularPosition);
    double forwardSpeed;
    double swerveSpeed;
    double rotateSpeed;
    if (targetPosition.getY() > initPosition.getY()){
      forwardSpeed = targetPosition.getY() - initPosition.getY();
    } else if (targetPosition.getY() < initPosition.getY()){
      forwardSpeed = initPosition.getY() - targetPosition.getY();
    } else {
      forwardSpeed = 0;
    }
    if (targetPosition.getX() > initPosition.getX()){
      swerveSpeed = targetPosition.getX() - initPosition.getX();
    } else if (targetPosition.getX() < initPosition.getX()){
      swerveSpeed = initPosition.getX() - targetPosition.getX();
    } else {
      swerveSpeed = 0;
    }
    double gyroAngleDegrees = drivetrain.getGyroAngle().getDegrees();
    rotateSpeed = Math.abs(gyroAngleDegrees) > 360? -(gyroAngleDegrees % 360): -gyroAngleDegrees;
    if (rotateSpeed > 180){
      rotateSpeed = Math.toRadians(-(360 - rotateSpeed));
    } else if (rotateSpeed < -180){
      rotateSpeed = Math.toRadians(360 + rotateSpeed);
    } else {
      rotateSpeed = Math.toRadians(rotateSpeed);
    }
    if (forwardSpeed > swerveSpeed){
      forwardSpeed = 1;
      swerveSpeed = swerveSpeed / forwardSpeed;
    } else {
      swerveSpeed = 1;
      forwardSpeed = forwardSpeed / swerveSpeed;
    }
    return new double[] {forwardSpeed, swerveSpeed, rotateSpeed};
  }
}
