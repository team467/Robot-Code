package first.robot.mechanisms.magiccarpet;

import first.robot.mechanisms.framework.StateMechanism;
import first.robot.mechanisms.magiccarpet.MagicCarpetIO.MagicCarpetRequest;

public class MagicCarpet extends StateMechanism<MagicCarpetIOInputsAutoLogged, MagicCarpetRequest> {
  public MagicCarpet(MagicCarpetIO io) {
    super("MagicCarpet", io, new MagicCarpetIOInputsAutoLogged(), MagicCarpetRequest.STOP);
  }

  public void runBelt() {
    write(MagicCarpetRequest.dutyCycle(MagicCarpetConstants.BELT_SPEED));
  }

  public void stop() {
    write(MagicCarpetRequest.STOP);
  }
}
