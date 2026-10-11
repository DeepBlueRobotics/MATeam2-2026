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
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.MathUtil;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Drivetrain extends SubsystemBase {
  /** Creates a new Drivetrain. */
  MecanumDrive mecanumDrivePID;
  MecanumDrive mecanumDrive;
  SparkBase frontLeftMotor;
  SparkBase frontRightMotor;
  SparkBase backLeftMotor;
  SparkBase backRightMotor;
  private SparkBaseConfig frontLeftConfig;
  private SparkBaseConfig frontRightConfig;
  private SparkBaseConfig backLeftConfig;
  private SparkBaseConfig backRightConfig;
  private SparkClosedLoopController frontLeftPIDController;
  private SparkClosedLoopController frontRightPIDController;
  private SparkClosedLoopController backLeftPIDController;
  private SparkClosedLoopController backRightPIDController;
  private final AHRS gyro = new AHRS(NavXComType.kMXP_SPI);
  Boolean babyMode = false;
  Boolean PID = true;
  public Drivetrain() {
    configureMotors();
    frontLeftMotor = MotorControllerFactory.createSpark(DrivetrainC.FRONT_LEFT_MOTOR_ID, MotorConfig.NEO, frontLeftConfig);
    frontRightMotor = MotorControllerFactory.createSpark(DrivetrainC.FRONT_RIGHT_MOTOR_ID, MotorConfig.NEO, frontRightConfig);
    backLeftMotor = MotorControllerFactory.createSpark(DrivetrainC.BACK_LEFT_MOTOR_ID, MotorConfig.NEO, backLeftConfig);
    backRightMotor = MotorControllerFactory.createSpark(DrivetrainC.BACK_RIGHT_MOTOR_ID, MotorConfig.NEO, backRightConfig);
    mecanumDrivePID = new MecanumDrive(
      this::setRPMFrontLeft,
      this::setRPMFrontRight,
      this::setRPMBackLeft,
      this::setRPMBackRight
    );
    mecanumDrive = new MecanumDrive(
      frontLeftMotor::set,
      frontRightMotor::set,
      backLeftMotor::set,
      backRightMotor::set
    );
  }
private void configureMotors(){
  frontLeftConfig = MotorControllerFactory.sparkConfig(DrivetrainC.FRONT_LEFT_MOTOR_CONFIG);
  frontLeftConfig.inverted(false);
  frontLeftConfig.closedLoop.pid(DrivetrainC.kP[0], DrivetrainC.kI[0], DrivetrainC.kD[0]);

  frontRightConfig = MotorControllerFactory.sparkConfig(DrivetrainC.FRONT_RIGHT_MOTOR_CONFIG);
  frontRightConfig.inverted(false);
  frontRightConfig.closedLoop.pid(DrivetrainC.kP[1], DrivetrainC.kI[1], DrivetrainC.kD[1]);

  backLeftConfig = MotorControllerFactory.sparkConfig(DrivetrainC.BACK_LEFT_MOTOR_CONFIG);
  backLeftConfig.inverted(false);
  backLeftConfig.closedLoop.pid(DrivetrainC.kP[2], DrivetrainC.kI[2], DrivetrainC.kD[2]);

  backRightConfig = MotorControllerFactory.sparkConfig(DrivetrainC.BACK_RIGHT_MOTOR_CONFIG);
  backRightConfig.inverted(false);
  backRightConfig.closedLoop.pid(DrivetrainC.kP[3], DrivetrainC.kI[3], DrivetrainC.kD[3]);

  frontLeftPIDController = frontLeftMotor.getClosedLoopController();
  frontRightPIDController = frontRightMotor.getClosedLoopController();
  backLeftPIDController = backRightMotor.getClosedLoopController();
  backRightPIDController = backRightMotor.getClosedLoopController();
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
  public void setRPMFrontLeft(double setpoint){
    frontLeftPIDController.setSetpoint(setpoint, ControlType.kVelocity);
  }
  public void setRPMFrontRight(double setpoint){
    frontRightPIDController.setSetpoint(setpoint, ControlType.kVelocity);
  }
  public void setRPMBackLeft(double setpoint){
    backLeftPIDController.setSetpoint(setpoint, ControlType.kVelocity);
  }
  public void setRPMBackRight(double setpoint){
    backRightPIDController.setSetpoint(setpoint, ControlType.kVelocity);
  }
  public void mecanumDriveCartesian(double forward, double strafe, double rotate, boolean PID){
    if (PID){
      mecanumDrivePID.driveCartesian(forward, strafe, rotate, gyro.getRotation2d());
    } else {
      mecanumDrive.driveCartesian(forward, strafe, rotate, gyro.getRotation2d());
    }
  }
  public void toggleBabyMode(){
    babyMode = !babyMode;
  }
  public Boolean getBabyMode(){
    return babyMode;
  }
  public Boolean getPID(){
    return PID;
  }
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
