package first.robot.subsystems.claw;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

public class ClawSubsystem implements Mechanism {

  // change to get IDs from constants once ported into actual repo vvv
  private final ClawIO io;
  // private final ElevatorIOInputs inputs = new ElevatorIOInputs();
  private final ClawIOInputsAutoLogged inputs = new ClawIOInputsAutoLogged();

  public ClawSubsystem(ClawIO io) {
    this.io = io;
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Claw", inputs);
  }

  public Command runForward(ClawSubsystem claw) {
    return claw.runRepeatedly(
        () -> {
          io.setVelocity(1);
        }).named("clawRunForwardCommand");
  }

  public Command stop(ClawSubsystem claw) {
    return claw.runRepeatedly(
        () -> {
          io.setVelocity(0);
        }).named("clawStopCommand");
  }

  // TODO: ADJUST ONCE GEAR RATIOS ARE KNOWN!!!
  // also idk if requesting every loop even when not moving is best? but we shall find out
}
