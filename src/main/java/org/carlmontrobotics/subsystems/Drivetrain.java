// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.drive.MecanumDrive;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import static org.carlmontrobotics.Constants.DrivetrainC.*;
import static org.carlmontrobotics.Constants.AutonC.*;
import org.carlmontrobotics.lib199.MotorControllerFactory;
import org.carlmontrobotics.lib199.vendorLibs.Elastic;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Drivetrain extends SubsystemBase {
  /** Creates a new Drivetrain. */
  //balance
  private Boolean isBalanced;
  //gyro
  private final AHRS gyro = new AHRS(NavXComType.kMXP_SPI);
  private double fieldOffset = 0;
  //motors
  private MecanumDrive mecanumDrive;
  private SparkBase[] motors = new SparkBase[4];
  private SparkBaseConfig[] configs = new SparkBaseConfig[4];
  private RelativeEncoder[] motorEncoders = new RelativeEncoder[4];
  private SparkClosedLoopController[] PIDControllers = new SparkClosedLoopController[4];
  //Configs
  private Boolean isBabyMode = false;
  private Boolean isPID = false;
  private Boolean isFieldOriented = true;
  private Boolean isPIDAuton = false;
  private Boolean isFieldOrientedAuton = false;
  private int teleopSeconds = 120;
  private int teleopSecondsPast = 0;
  //Auton
  private Boolean onBeam = false;
  private PIDController balancePID = new PIDController(BALANCE_KP, BALANCE_KI, BALANCE_KD);
  public Drivetrain() {
    calibrateGyro();
    configureMotors();
    SmartDashboard.putData(this);
    if (isPID){
      mecanumDrive = new MecanumDrive(
        this::setRPMFrontLeft,
        this::setRPMBackLeft,
        this::setRPMFrontRight,
        this::setRPMBackRight
      );} else {
      mecanumDrive = new MecanumDrive(
        motors[0]::set,
        motors[1]::set,
        motors[2]::set,
        motors[3]::set
    );}
  }
  // #region init methods
  private void configureMotors(){
    for (int i = 0; i < 4; i++) {
      configs[i] = MotorControllerFactory.sparkConfig(DRIVE_MOTOR_TYPE);
      configs[i].inverted(INVERTED[i]);
      if (isPID){
        configs[i].encoder.velocityConversionFactor(VELOCITY_CONVERSION_FACTOR)
                          .positionConversionFactor(POSITION_CONVERSION_FACTOR);
        configs[i].closedLoop.pid(kP[i], kI[i], kD[i])
                  .maxMotion.maxAcceleration(MAX_ACCEL);
      }
      motors[i] = MotorControllerFactory.createSpark(DRIVE_MOTOR_IDS[i], DRIVE_MOTOR_TYPE, configs[i]);
      motorEncoders[i] = motors[i].getEncoder();
      PIDControllers[i] = motors[i].getClosedLoopController();
    }
  }
  private void calibrateGyro(){
    double startTimestamp = Timer.getFPGATimestamp();
    double runTime = startTimestamp;
    while (gyro.isCalibrating() && runTime < 10){
      runTime = Timer.getFPGATimestamp() - startTimestamp;
      try {
        Thread.sleep(1000);
      } catch(InterruptedException e) {
        e.printStackTrace();
      }
      System.out.println("Gyro is calibrating so you have to wait");
    }
    gyro.reset();
    System.out.println("NavX-MXP firmware version: " + gyro.getFirmwareVersion());
  }
  //#endregion
  // #region driver methods
  public void drive(double forward, double swerve, double rotate){
    mecanumDrive.driveCartesian(forward, swerve, rotate, isFieldOriented ? new Rotation2d(Math.toRadians(this.getHeading())).unaryMinus(): new Rotation2d());
  }
  public double getBalanceSpeed(){
    double Speed = BALANCE_NO_PID_SPEED;
    if (!onBeam){
      Speed = BALANCE_MAX_SPEED * (this.getIsBabyMode() ? BABY_MODE_SLOWDOWN : 1);
      if (Math.abs(this.getPitch()) >= BALANCE_ANGLE_DEVIATION_TOLERANCE){
        onBeam = true;
      }
    } else if (Math.abs(this.getPitch()) <= BALANCE_ANGLE_DEVIATION_TOLERANCE) {
      // will NOT run if onBeam is not true
        Speed = 0.0;
        isBalanced = true;
    } else {
      isBalanced = false;
      if (isPIDAuton){
        Speed = -balancePID.calculate(this.getPitch(), 0.0);
        Speed = MathUtil.clamp(Speed, -BALANCE_MAX_SPEED, BALANCE_MAX_SPEED);
      }
    }
    return Speed;
  }
 //#endregion
 // #region getter, setter
  private void setRPMFrontLeft(double setpoint){
    PIDControllers[0].setSetpoint(setpoint * MAX_SPEED, ControlType.kMAXMotionVelocityControl);
  }
  private void setRPMBackLeft(double setpoint){
    PIDControllers[1].setSetpoint(setpoint * MAX_SPEED, ControlType.kMAXMotionVelocityControl);
  }
  private void setRPMFrontRight(double setpoint){
    PIDControllers[2].setSetpoint(setpoint * MAX_SPEED, ControlType.kMAXMotionVelocityControl);
  }
  private void setRPMBackRight(double setpoint){
    PIDControllers[3].setSetpoint(setpoint * MAX_SPEED, ControlType.kMAXMotionVelocityControl);
  }
  public void stop(){
    if (isPID){
      for (SparkClosedLoopController motor:PIDControllers){
        motor.setSetpoint(0, ControlType.kMAXMotionVelocityControl);
      }
    } else {
      for (SparkBase motor:motors){
        motor.set(0);
      }
    }
  }
  public void resetHeading(){
    fieldOffset = gyro.getAngle();
  }
  public double getHeading(){
    double gyroAngle = gyro.getAngle();
    if (isFieldOriented){
      gyroAngle -= fieldOffset;
    }
    return Math.IEEEremainder(gyroAngle, 360);
  }
  // getter
  public Boolean getIsPID(){
    return isPID;
  }
  public Boolean setPID(boolean newPID){
    this.isPID = newPID;
    return newPID;
  }
  public Boolean getIsFieldOrientedAuton(){
    return isFieldOrientedAuton;
  }
  public void setIsFieldOrientedAuton(boolean newIsFieldOrientedAuton){
    isFieldOrientedAuton = newIsFieldOrientedAuton;
  }
  public Boolean getIsBabyMode(){
    return isBabyMode;
  }
  public Boolean setBabyMode(boolean newBabyMode){
    this.isBabyMode = newBabyMode;
    return isBabyMode;
  }
  public Boolean getIsFieldOriented(){
    return isFieldOriented;
  }
  public void setIsFieldOriented(boolean newFieldOriented){
    this.isFieldOriented = newFieldOriented;
  }
  public Boolean getIsPIDAuton(){
    return this.isPIDAuton;
  }
  public void setIsPIDAuton(boolean newPIDAuton){
    this.isPIDAuton = newPIDAuton;
  }
  public double getSpeed(){
    double xSpeed = Math.abs(gyro.getVelocityX());
    double ySpeed = Math.abs(gyro.getVelocityY());
    return Math.hypot(xSpeed, ySpeed);
  }
  public double getPitch(){
    return gyro.getPitch();
  }
  public Boolean getIsBalanced(){
    return isBalanced;
  }
  public Boolean getOnBeam(){
    return onBeam;
  }
  public double getAvgError(){
    double FLerror = motorEncoders[0].getVelocity() - PIDControllers[0].getSetpoint();
    double FRerror = motorEncoders[1].getVelocity() - PIDControllers[1].getSetpoint();
    double BLerror = motorEncoders[2].getVelocity() - PIDControllers[2].getSetpoint();
    double BRerror = motorEncoders[3].getVelocity() - PIDControllers[3].getSetpoint();
    return (FLerror + FRerror + BLerror + BRerror) / 4.0;
  }
  public int processTeleopSeconds(){
    return teleopSeconds - teleopSecondsPast;
  }
  public void setPastSeconds(int seconds){
    this.teleopSecondsPast = seconds;
  }
  @Override
  public void initSendable(SendableBuilder builder){
    super.initSendable(builder);
    builder.setSmartDashboardType("Mecanum Drivetrain");
    builder.addBooleanProperty("isPID", () ->this.getIsPID(), this::setPID);
    builder.addBooleanProperty("isBabyMode", ()->this.getIsBabyMode(), this::setBabyMode);
    builder.addBooleanProperty("isFieldOriented", ()->this.getIsFieldOriented(), this::setIsFieldOriented);
    builder.addBooleanProperty("isPIDAuton", () -> this.getIsPIDAuton(), this::setIsPIDAuton);
    builder.addBooleanProperty("isFieldOrientedAuton", ()->this.getIsFieldOrientedAuton(), this::setIsFieldOrientedAuton);
    // builder.addDoubleProperty("Front Left motor speed m/s", () -> motorEncoders[0].getVelocity(), null);
    // builder.addDoubleProperty("Front Right motor speed m/s", () -> motorEncoders[1].getVelocity(), null);
    // builder.addDoubleProperty("Back Left motor speed m/s", () -> motorEncoders[2].getVelocity(), null);
    // builder.addDoubleProperty("Back Right motor speed m/s", () -> motorEncoders[3].getVelocity(), null);
    builder.addDoubleProperty("Direction(Yaw) degrees", () -> (gyro.getYaw()) * -1, null);
    builder.addDoubleProperty("Turn speed degrees/s", () -> gyro.getRate(), null);
    
    // builder.addDoubleProperty("Speed in m/s", () -> this.getSpeed(), null);
    // builder.addDoubleProperty("XSpeed in m/s", () -> Math.abs(gyro.getVelocityX()), null);
    // // builder.addDoubleProperty("YSpeed in m/s", () -> Math.abs(gyro.getVelocityY()), null);
    // builder.addDoubleProperty("Front Left motor error m/s", () -> motorEncoders[0].getVelocity() - PIDControllers[0].getSetpoint(), null);
    // builder.addDoubleProperty("Front Right motor error m/s", () -> motorEncoders[1].getVelocity() - PIDControllers[1].getSetpoint(), null);
    // builder.addDoubleProperty("Back Left motor error m/s", () -> motorEncoders[2].getVelocity() - PIDControllers[2].getSetpoint(), null);
    // builder.addDoubleProperty("Back Right motor error m/s", () -> motorEncoders[3].getVelocity() - PIDControllers[3].getSetpoint(), null);
    // builder.addDoubleProperty("Average Error in m/s", () -> this.getAvgError(), null);
    builder.addIntegerProperty("Teleop time left", () -> this.processTeleopSeconds(), null);
  }
  // #endregion
  // #region other commands
  private double gyroErrorCounter = 0;
  private Elastic.Notification notification = new Elastic.Notification();
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    if (!gyro.isConnected()){
      if (Timer.getFPGATimestamp() - gyroErrorCounter > 5) {
        Elastic.sendNotification(notification.withLevel(Elastic.NotificationLevel.ERROR)
                                            .withDisplaySeconds(5)
                                            .withTitle("GYRO")
                                            .withDescription("The NavX Gyro is currently disconnected while driving in field oriented"));
        gyroErrorCounter = Timer.getFPGATimestamp();
      }
    }
  }
    /* public void oldMecanumDrive(double forward, double strafe, double rotation){
      double topLeftSpeed = forward + strafe + rotation;
      double topRightSpeed = forward - strafe - rotation;
      double bottomLeftSpeed = forward - strafe + rotation;
      double bottomRightSpeed = forward + strafe - rotation;
      motors[0].set(MathUtil.clamp(topLeftSpeed, -1.0, 1.0) * MOTOR_SLOWDOWN);
      motors[1].set(MathUtil.clamp(topRightSpeed, -1.0, 1.0) * MOTOR_SLOWDOWN);
      motors[2].set(MathUtil.clamp(bottomLeftSpeed, -1.0, 1.0) * MOTOR_SLOWDOWN);
      motors[3].set(MathUtil.clamp(bottomRightSpeed, -1.0, 1.0) * MOTOR_SLOWDOWN);
  } */
}