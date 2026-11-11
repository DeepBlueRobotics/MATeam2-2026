// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.commands;

import static org.carlmontrobotics.Constants.AutonC.*;
import static org.carlmontrobotics.Constants.ConveyorC.*;

import org.carlmontrobotics.subsystems.Conveyor;
import org.carlmontrobotics.subsystems.Drivetrain;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class DepositBlock extends Command {
  /** Creates a new DepositBlock. */
  Conveyor conveyor;
  Boolean stopFlag = false;
  public DepositBlock(Conveyor conveyor) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.conveyor = conveyor;
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    Timer conveyorRunTimer = new Timer();
    conveyorRunTimer.start();
    if (conveyorRunTimer.get() < CONVEYOR_RUN_TIME){
      conveyor.runConveyor(CONVEYOR_EJECT_SPEED);
    } else {
      stopFlag = true;
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return stopFlag;
  }
}
