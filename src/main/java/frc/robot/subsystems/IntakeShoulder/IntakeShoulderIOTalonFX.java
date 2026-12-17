package frc.robot.subsystems.IntakeShoulder;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.PositionDutyCycle;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants.IntakeConstants;
import frc.lib.utils.MotorUtils.UnitsConversion;

public class IntakeShoulderIOTalonFX implements IntakeShoulderIO {
    private final TalonFX gateMotor;

    private final StatusSignal<AngularVelocity> gateVelocityRPS;
    private final StatusSignal<Angle> gatePositionRotations;
    private final StatusSignal<Voltage> gateVoltage;
    private final StatusSignal<Current> gateAmps;

    private final PositionDutyCycle gatePositionRequest;
    private final VoltageOut gateVoltsRequest;

    private double setpoint;

    public IntakeShoulderIOTalonFX() {
        gateMotor = new TalonFX(IntakeConstants.GATE_MOTOR_ID);
        

        Slot0Configs pidConfigs = new Slot0Configs()
            .withKP(IntakeConstants.KP)
            .withKD(IntakeConstants.KD);

        MotorOutputConfigs gateConfig = new MotorOutputConfigs();
        gateConfig.PeakForwardDutyCycle = IntakeConstants.MAX_POWER;
        gateConfig.PeakReverseDutyCycle = IntakeConstants.MIN_POWER;
        gateConfig.Inverted = InvertedValue.Clockwise_Positive;

        SoftwareLimitSwitchConfigs limitSwitchConfig = new SoftwareLimitSwitchConfigs();
        limitSwitchConfig.ForwardSoftLimitThreshold = IntakeConstants.MAX_POSITION;
        limitSwitchConfig.ReverseSoftLimitThreshold = IntakeConstants.MIN_POSITION;
        limitSwitchConfig.ForwardSoftLimitEnable = true;
        limitSwitchConfig.ReverseSoftLimitEnable = true;

        CurrentLimitsConfigs currentLimitsConfig = new CurrentLimitsConfigs();
        currentLimitsConfig.StatorCurrentLimit = IntakeConstants.STATOR_CURRENT_LIMIT_GATE;
        currentLimitsConfig.SupplyCurrentLimit = IntakeConstants.SUPPLY_CURRENT_LIMIT_GATE;
        currentLimitsConfig.SupplyCurrentLowerLimit = IntakeConstants.SUPPLY_CURRENT_LOWER_LIMIT_GATE;

        TalonFXConfiguration config = new TalonFXConfiguration()
            .withSlot0(pidConfigs)
            .withMotorOutput(gateConfig)
            .withSoftwareLimitSwitch(limitSwitchConfig)
            .withCurrentLimits(currentLimitsConfig);

        gatePositionRequest = new PositionDutyCycle(0);
        gateVoltsRequest = new VoltageOut(0);

        gatePositionRotations = gateMotor.getPosition();
        gateVelocityRPS = gateMotor.getVelocity();
        gateVoltage = gateMotor.getMotorVoltage();
        gateAmps = gateMotor.getSupplyCurrent();

        gateMotor.getConfigurator().apply(config);
        gateMotor.setPosition(0);
    }

    @Override
    public void setGatePosition(double position) {
        setpoint = position;
        gateMotor.setControl(gatePositionRequest.withPosition(position));
    }

    @Override
    public void gateRunVolts(double volts) {
        gateMotor.setControl(gateVoltsRequest.withOutput(volts));
    }

    @Override
    public void setGatePercentageOutput(double power) {
        gateMotor.setControl(new DutyCycleOut(power));
    }

    @Override
    public boolean isAtSetpoint() {
        return Math.abs(setpoint - gateMotor.getPosition().getValueAsDouble()) < IntakeConstants.TOLERANCE;
    }

    @Override
    public void updateInputs(IntakeShoulderIOInputs inputs) {
        inputs.isGateMotorConnected =
            BaseStatusSignal.refreshAll(
                gateAmps,
                gateVoltage,
                gateVelocityRPS,
                gatePositionRotations
            ).isOK();

        inputs.gatePower = UnitsConversion.voltsToPower(gateMotor.getMotorVoltage().getValueAsDouble());
        inputs.gatePositionRotations = gatePositionRotations.getValueAsDouble();
        inputs.gateVelocityRPS = gateVelocityRPS.getValueAsDouble();
        inputs.gateVoltage = gateVoltage.getValueAsDouble();
        inputs.gateAmps = gateAmps.getValueAsDouble();
        inputs.gateSetpointRotations = setpoint;
    }

}
