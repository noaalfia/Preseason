package frc.robot.subsystems.IntakeShoulder;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.lib.utils.MotorUtils.UnitsConversion;
import frc.lib.utils.motorSim.GateMotorSim;
import frc.robot.Constants.IOConstants;
import frc.robot.Constants.IntakeConstants;

public class IntakeShoulderIOSim implements IntakeShoulderIO {
    private final GateMotorSim gateMotor;

    public IntakeShoulderIOSim() {
        gateMotor = new GateMotorSim(
            DCMotor.getFalcon500Foc(IntakeConstants.Sim.GATE_NUM_OF_MOTORS),
            IntakeConstants.Sim.GATE_GEARING,
            IntakeConstants.Sim.GATE_JKG,
            IntakeConstants.ARM_LENGTH,
            IntakeConstants.MIN_ANGLE,
            IntakeConstants.MAX_ANGLE,
            IntakeConstants.START_ANGLE,
            IntakeConstants.Sim.GATE_SIMULATE_GRAVITY,
            IntakeConstants.MIN_POSITION,
            IntakeConstants.MAX_POSITION
        );

        gateMotor.setPID(IntakeConstants.Sim.KP, IntakeConstants.Sim.KI, IntakeConstants.Sim.KD);
        gateMotor.setTolerance(IntakeConstants.Sim.TOLERANCE);
    }

    @Override
    public void gateRunVolts(double volts) {
        gateMotor.setVoltageOutput(volts);
    }

    @Override
    public void setGatePosition(double position) {
        gateMotor.setPosition(position);
    }

    @Override
    public void setGatePercentageOutput(double power) {
        gateMotor.setPercentageOutput(power);
    }

    @Override
    public boolean isAtSetpoint() {
        return gateMotor.isAtSetPoint();
    }

    @Override
    public void updateInputs(IntakeShoulderIOInputs inputs) {
        gateMotor.updateMotorOutputs(IOConstants.TIME_UPDATE);

        inputs.isGateMotorConnected = true;

        inputs.gatePower = UnitsConversion.voltsToPower(gateMotor.getAppliedVoltage());
        inputs.gateSetpointRotations = gateMotor.getSetPoint();
        inputs.gatePositionRotations = gateMotor.getPosition();
        inputs.gateVoltage = gateMotor.getAppliedVoltage();
        inputs.gateAmps = gateMotor.getSupplyCurrentAmps();
        inputs.gateVelocityRPS = gateMotor.getVelocity();
    }

}
