package frc.robot.subsystems.IntakeShoulder;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeShoulderIO {

    @AutoLog
    public class IntakeShoulderIOInputs {
        public double gateSetpointRotations = 0;
        public double gatePositionRotations = 0;
        public double gateVelocityRPS = 0;
        public double gateVoltage = 0;
        public double gatePower = 0;
        public double gateAmps = 0;

        public boolean isGateMotorConnected = false;
    }

    public void setGatePercentageOutput(double power);

    public void setGatePosition(double position);

    public void gateRunVolts(double volts);

    public boolean isAtSetpoint();

    public void updateInputs(IntakeShoulderIOInputs inputs);

}
