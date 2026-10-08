// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;

import edu.wpi.first.wpilibj.drive.MecanumDrive;
import org.carlmontrobotics.Constants.OI.Driver;
import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

import com.revrobotics.spark.SparkBase;
import edu.wpi.first.math.MathUtil;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Drivetrain extends SubsystemBase {
  /** Creates a new Drivetrain. */
  SparkBase frontLeftMotor;
  SparkBase frontRightMotor;
  SparkBase backLeftMotor;
  SparkBase backRightMotor;
  MecanumDrive mecanumDrive;
  public Drivetrain() {
    frontLeftMotor = MotorControllerFactory.createSpark(Driver.FRONT_LEFT_MOTOR_ID, MotorConfig.NEO);
    frontRightMotor = MotorControllerFactory.createSpark(Driver.FRONT_RIGHT_MOTOR_ID, MotorConfig.NEO);
    backLeftMotor = MotorControllerFactory.createSpark(Driver.BACK_LEFT_MOTOR_ID, MotorConfig.NEO);
    backRightMotor = MotorControllerFactory.createSpark(Driver.BACK_RIGHT_MOTOR_ID, MotorConfig.NEO);
    mecanumDrive = new MecanumDrive(
      frontLeftMotor::set, 
      frontRightMotor::set, 
      backLeftMotor::set, 
      backRightMotor::set
    );
  }

public void oldMecanumDrive(double forward, double strafe, double rotation, boolean turnOnBackAxis){
    double topLeftSpeed = forward + strafe + rotation;
    double topRightSpeed = forward - strafe - rotation;
    double bottomLeftSpeed;
    double bottomRightSpeed;
    if (turnOnBackAxis && forward == 0 && strafe == 0){
      bottomLeftSpeed = 0;
      bottomRightSpeed = 0;
    } else{
      bottomLeftSpeed = forward - strafe + rotation;
      bottomRightSpeed = forward + strafe - rotation;
    }
    frontLeftMotor.set(MathUtil.clamp(topLeftSpeed, -1.0, 1.0) * Driver.MOTOR_SLOWDOWN);
    frontRightMotor.set(MathUtil.clamp(topRightSpeed, -1.0, 1.0) * Driver.MOTOR_SLOWDOWN);
    backLeftMotor.set(MathUtil.clamp(bottomLeftSpeed, -1.0, 1.0) * Driver.MOTOR_SLOWDOWN);
    backRightMotor.set(MathUtil.clamp(bottomRightSpeed, -1.0, 1.0) * Driver.MOTOR_SLOWDOWN);
  }

  public void mecanumDriveCartesian(double swerve, double forward, double rotation){
    mecanumDrive.driveCartesian(swerve, forward, rotation);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
