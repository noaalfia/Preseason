package frc.lib.utils.motorSim;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.lib.utils.MotorUtils.UnitsConversion;
import frc.lib.utils.motorSim.motorConstants.ControlMethod;

public class ArmMotorSim implements BaseMotor {
    
    private InterpolatingDoubleTreeMap angleToRotations;
    private InterpolatingDoubleTreeMap rotationsToAngle;
    private final PIDController pidController;
    private final SingleJointedArmSim motor;

    private ControlMethod controlMethod;
    private double appliedVolts;

    private double angle;

    public ArmMotorSim(DCMotor gearbox, double gearing, double JKG, double armLength, double minAngle, double maxAngle, double startingAngle, boolean useGravity, double minAnglePosition, double maxAnglePosition) {
        controlMethod = ControlMethod.VOLTAGE;

        motor = new SingleJointedArmSim(
            gearbox,
            gearing,
            JKG,
            armLength,
            Math.toRadians(minAngle),
            Math.toRadians(maxAngle),
            useGravity,
            startingAngle
        );

        pidController = new PIDController(0, 0, 0);
        
        angleToRotations = new InterpolatingDoubleTreeMap();
        rotationsToAngle = new InterpolatingDoubleTreeMap();

        angleToRotations.put(minAngle, minAnglePosition);
        angleToRotations.put(maxAngle, maxAnglePosition);

        rotationsToAngle.put(minAnglePosition, minAngle);
        rotationsToAngle.put(maxAnglePosition, maxAngle);

    }

    @Override
    public void setPercentageOutput(double power) {
        controlMethod = ControlMethod.PERCENTAGE_OUTPUT;
        appliedVolts = UnitsConversion.powerToVolts(power);
        motor.setInputVoltage(appliedVolts);
    }

    @Override
    public void setVoltageOutput(double volts) {
        controlMethod = ControlMethod.VOLTAGE;
        appliedVolts = volts;
        motor.setInputVoltage(volts);
    }

    public void setAngle(double angle) {
        controlMethod = ControlMethod.POSITION;
        pidController.setSetpoint(angle);
    }

    @Override
    public double getAppliedVoltage() {
        return appliedVolts;
    }

    @Override
    public double getPosition() {
        return angleToRotations.get(angle);
    }

    public double getAngle() {
        return angle;
    }

    @Override
    public double getSupplyCurrentAmps() {
        return motor.getCurrentDrawAmps();
    }

    @Override
    public double getVelocity() {
        double velocityRotationsPerSec = Units.radiansPerSecondToRotationsPerMinute(motor.getVelocityRadPerSec());
        return UnitsConversion.RPMToRPS(velocityRotationsPerSec);
    }

    public void setPID(double kp, double ki, double kd) {
        pidController.setP(kp);
        pidController.setI(ki);
        pidController.setD(kd);

    }

    public void setPosition(double position) {
        controlMethod = ControlMethod.POSITION;
        pidController.setSetpoint(rotationsToAngle.get(position));
    }

    public double getSetPoint() {
        return angleToRotations.get(pidController.getSetpoint());
    }

    public boolean isAtSetPoint() {
        return pidController.atSetpoint();
    }

    public void setTolerance(double tolerance) {
        pidController.setTolerance(tolerance);
    }

    @Override
    public void updateMotorOutputs(double updateTime) {
        motor.update(updateTime);
        angle = Math.toDegrees(motor.getAngleRads());

        if(controlMethod == ControlMethod.POSITION) {
            appliedVolts = pidController.calculate(angle);
            motor.setInputVoltage(appliedVolts);
        }
        
    } 
         
}