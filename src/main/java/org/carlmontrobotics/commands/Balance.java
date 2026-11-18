// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.commands;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RepeatCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;

import org.carlmontrobotics.subsystems.Drivetrain;;

// NOTE:  Consider using this command inline, rather than writing a subclass.  For more
// information, see:
// https://docs.wpilib.org/en/stable/docs/software/commandbased/convenience-features.html
public class Balance extends SequentialCommandGroup {
  /** Creates a new Balance. */
  public Balance(Drivetrain drivetrain) {
    // Add your commands in the addCommands() call, e.g.
    // addCommands(new FooCommand(), new BarCommand());
    addCommands(
      new RepeatCommand(new InstantCommand(() -> drivetrain.drive(drivetrain.getBalanceSpeed(), 0.0, 0.0))),
      new SequentialCommandGroup(
        new WaitUntilCommand(() -> drivetrain.getIsBalanced()),
        new InstantCommand(() -> drivetrain.stop())
      )
    );
  }
}
