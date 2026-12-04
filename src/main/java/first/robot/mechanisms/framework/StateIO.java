package first.robot.mechanisms.framework;

public interface StateIO<I, R> {
  default void updateInputs(I inputs) {}

  default void applyOutputs(R request) {}
}
