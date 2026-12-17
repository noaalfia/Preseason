package frc.robot.subsystems.SOTM;

import edu.wpi.first.math.geometry.Rotation2d;import lombok.RequiredArgsConstructor;

@RequiredArgsConstructor
public class ShooterState {
    public final Rotation2d targetHeading;
    public final double hoodAngleDeg;
    public final double flywheelVelMs;

    public ShooterState(double targetHeadingRad, double hoodAngleDeg, double flywheelVelMs) {
        this(new Rotation2d(targetHeadingRad), hoodAngleDeg, flywheelVelMs);
        
    }

}
