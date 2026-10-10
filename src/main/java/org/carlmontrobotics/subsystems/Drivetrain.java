// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;

import edu.wpi.first.wpilibj.drive.MecanumDrive;

import java.util.function.DoubleSupplier;

import org.carlmontrobotics.Constants.DrivetrainC;
import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

import com.revrobotics.spark.SparkBase;
import edu.wpi.first.math.MathUtil;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Drivetrain extends SubsystemBase {
  /** Creates a new Drivetrain. */
  MecanumDrive mecanumDrive;
  SparkBase frontLeftMotor;
  SparkBase frontRightMotor;
  SparkBase backLeftMotor;
  SparkBase backRightMotor;
  Boolean babyMode = false;
  public Drivetrain() {
    frontLeftMotor = MotorControllerFactory.createSpark(DrivetrainC.FRONT_LEFT_MOTOR_ID, MotorConfig.NEO);
    frontRightMotor = MotorControllerFactory.createSpark(DrivetrainC.FRONT_RIGHT_MOTOR_ID, MotorConfig.NEO);
    backLeftMotor = MotorControllerFactory.createSpark(DrivetrainC.BACK_LEFT_MOTOR_ID, MotorConfig.NEO);
    backRightMotor = MotorControllerFactory.createSpark(DrivetrainC.BACK_RIGHT_MOTOR_ID, MotorConfig.NEO);
    mecanumDrive = new MecanumDrive(
      frontLeftMotor::set, 
      backLeftMotor::set , 
      frontRightMotor::set, 
      backRightMotor::set
    );
  }

public void oldMecanumDrive(double forward, double strafe, double rotation){
    double topLeftSpeed = forward + strafe + rotation;
    double topRightSpeed = forward - strafe - rotation;
    double bottomLeftSpeed = forward - strafe + rotation;
    double bottomRightSpeed = forward + strafe - rotation;
    frontLeftMotor.set(MathUtil.clamp(topLeftSpeed, -1.0, 1.0) * DrivetrainC.MOTOR_SLOWDOWN);
    frontRightMotor.set(MathUtil.clamp(topRightSpeed, -1.0, 1.0) * DrivetrainC.MOTOR_SLOWDOWN);
    backLeftMotor.set(MathUtil.clamp(bottomLeftSpeed, -1.0, 1.0) * DrivetrainC.MOTOR_SLOWDOWN);
    backRightMotor.set(MathUtil.clamp(bottomRightSpeed, -1.0, 1.0) * DrivetrainC.MOTOR_SLOWDOWN);
  }

  public void mecanumDriveCartesian(double forward, double strafe, double rotate){
    mecanumDrive.driveCartesian(forward, strafe, rotate);
    // MathUtil.applyDeadband(forward.getAsDouble() * DrivetrainC.MOTOR_SLOWDOWN, DrivetrainC.DEAD_BAND_VALUE), 
    // MathUtil.applyDeadband(swerve.getAsDouble() * DrivetrainC.MOTOR_SLOWDOWN,DrivetrainC.DEAD_BAND_VALUE),
    // MathUtil.applyDeadband(rotation.getAsDouble() * DrivetrainC.MOTOR_SLOWDOWN, DrivetrainC.DEAD_BAND_VALUE));
  }
  public void toggleBabyMode(){
    babyMode = !babyMode;
  }
  public Boolean getBabyMode(){
    return babyMode;
  }
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
