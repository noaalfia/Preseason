package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;

public class FieldConstants {

    // Field dimensions (Matches JSON "field" object)
    public static final double fieldLength = 16.541;
    public static final double fieldWidth = 8.069;

    /**
     * Officially defined and relevant vertical lines (X-axis offset)
     */
    public static class LinesVertical {
        public static final double center = fieldLength / 2.0;

        // Derived from Tag 26 (Blue Hub)
        public static final double starting = ReferenceTags.blueHubFace.getX();
        public static final double allianceZone = starting;
        public static final double hubCenter = ReferenceTags.blueHubFace.getX() + Hub.width / 2.0;

        public static final double neutralZoneNear = center - Units.inchesToMeters(120);
        public static final double neutralZoneFar = center + Units.inchesToMeters(120);

        // Derived from Tag 4 (Red Hub)
        public static final double oppHubCenter = ReferenceTags.redHubFace.getX() + Hub.width / 2.0;

        // Derived from Tag 10
        public static final double oppAllianceZone = ReferenceTags.redAllianceWall.getX();
    }

    /**
     * Officially defined and relevant horizontal lines (Y-axis offset)
     */
    public static class LinesHorizontal {
        public static final double center = fieldWidth / 2.0;

        // Right of hub
        public static final double rightBumpStart = Hub.nearRightCorner.getY();
        public static final double rightBumpEnd = rightBumpStart - RightBump.width;
        public static final double rightTrenchOpenStart = rightBumpEnd - Units.inchesToMeters(12.0);
        public static final double rightTrenchOpenEnd = 0;

        // Left of hub
        public static final double leftBumpEnd = Hub.nearLeftCorner.getY();
        public static final double leftBumpStart = leftBumpEnd + LeftBump.width;
        public static final double leftTrenchOpenEnd = leftBumpStart + Units.inchesToMeters(12.0);
        public static final double leftTrenchOpenStart = fieldWidth;
    }

    /** Hub related constants */
    public static class Hub {
        public static final double width = Units.inchesToMeters(47.0);
        public static final double height = Units.inchesToMeters(72.0);
        public static final double innerWidth = Units.inchesToMeters(41.7);
        public static final double innerHeight = Units.inchesToMeters(56.5);

        // Derived from Tag 26
        public static final Translation3d topCenterPoint = new Translation3d(
            ReferenceTags.blueHubFace.getX() + width / 2.0,
            fieldWidth / 2.0,
            height);

        public static final Translation3d innerCenterPoint = new Translation3d(
            ReferenceTags.blueHubFace.getX() + width / 2.0,
            fieldWidth / 2.0,
            innerHeight);

        public static final Translation2d nearLeftCorner = new Translation2d(topCenterPoint.getX() - width / 2.0, fieldWidth / 2.0 + width / 2.0);
        public static final Translation2d nearRightCorner = new Translation2d(topCenterPoint.getX() - width / 2.0, fieldWidth / 2.0 - width / 2.0);
        public static final Translation2d farLeftCorner = new Translation2d(topCenterPoint.getX() + width / 2.0, fieldWidth / 2.0 + width / 2.0);
        public static final Translation2d farRightCorner = new Translation2d(topCenterPoint.getX() + width / 2.0, fieldWidth / 2.0 - width / 2.0);

        // Derived from Tag 4
        public static final Translation3d oppTopCenterPoint = new Translation3d(
            ReferenceTags.redHubFace.getX() + width / 2.0,
            fieldWidth / 2.0,
            height);

        public static final Translation2d oppNearLeftCorner = new Translation2d(oppTopCenterPoint.getX() - width / 2.0, fieldWidth / 2.0 + width / 2.0);
        public static final Translation2d oppNearRightCorner = new Translation2d(oppTopCenterPoint.getX() - width / 2.0, fieldWidth / 2.0 - width / 2.0);
        public static final Translation2d oppFarLeftCorner = new Translation2d(oppTopCenterPoint.getX() + width / 2.0, fieldWidth / 2.0 + width / 2.0);
        public static final Translation2d oppFarRightCorner = new Translation2d(oppTopCenterPoint.getX() + width / 2.0, fieldWidth / 2.0 - width / 2.0);

        // Hardcoded Faces
        public static final Pose2d nearFace = ReferenceTags.blueHubFace;
        public static final Pose2d farFace = ReferenceTags.blueHubFar;
        public static final Pose2d rightFace = ReferenceTags.blueHubRight;
        public static final Pose2d leftFace = ReferenceTags.blueHubLeft;
    }

    /** Left Bump constants */
    public static class LeftBump {
        public static final double width = Units.inchesToMeters(73.0);
        public static final double height = Units.inchesToMeters(6.513);
        public static final double depth = Units.inchesToMeters(44.4);

        public static final Translation2d nearLeftCorner = new Translation2d(LinesVertical.hubCenter - width / 2, Units.inchesToMeters(255));
        public static final Translation2d nearRightCorner = Hub.nearLeftCorner;
        public static final Translation2d farLeftCorner = new Translation2d(LinesVertical.hubCenter + width / 2, Units.inchesToMeters(255));
        public static final Translation2d farRightCorner = Hub.farLeftCorner;

        public static final Translation2d oppNearLeftCorner = new Translation2d(LinesVertical.hubCenter - width / 2, Units.inchesToMeters(255));
        public static final Translation2d oppNearRightCorner = Hub.oppNearLeftCorner;
        public static final Translation2d oppFarLeftCorner = new Translation2d(LinesVertical.hubCenter + width / 2, Units.inchesToMeters(255));
        public static final Translation2d oppFarRightCorner = Hub.oppFarLeftCorner;
    }

    /** Right Bump constants */
    public static class RightBump {
        public static final double width = Units.inchesToMeters(73.0);
        public static final double height = Units.inchesToMeters(6.513);
        public static final double depth = Units.inchesToMeters(44.4);

        public static final Translation2d nearLeftCorner = new Translation2d(LinesVertical.hubCenter + width / 2, Units.inchesToMeters(255));
        public static final Translation2d nearRightCorner = Hub.nearLeftCorner;
        public static final Translation2d farLeftCorner = new Translation2d(LinesVertical.hubCenter - width / 2, Units.inchesToMeters(255));
        public static final Translation2d farRightCorner = Hub.farLeftCorner;

        public static final Translation2d oppNearLeftCorner = new Translation2d(LinesVertical.hubCenter + width / 2, Units.inchesToMeters(255));
        public static final Translation2d oppNearRightCorner = Hub.oppNearLeftCorner;
        public static final Translation2d oppFarLeftCorner = new Translation2d(LinesVertical.hubCenter - width / 2, Units.inchesToMeters(255));
        public static final Translation2d oppFarRightCorner = Hub.oppFarLeftCorner;
    }

    /** Left Trench constants */
    public static class LeftTrench {
        public static final double width = Units.inchesToMeters(65.65);
        public static final double depth = Units.inchesToMeters(47.0);
        public static final double height = Units.inchesToMeters(40.25);
        public static final double openingWidth = Units.inchesToMeters(50.34);
        public static final double openingHeight = Units.inchesToMeters(22.25);

        public static final Translation3d openingTopLeft = new Translation3d(LinesVertical.hubCenter, fieldWidth, openingHeight);
        public static final Translation3d openingTopRight = new Translation3d(LinesVertical.hubCenter, fieldWidth - openingWidth, openingHeight);
        public static final Translation3d middle = new Translation3d(LinesVertical.hubCenter, (openingTopLeft.getY() + openingTopRight.getY()) / 2, openingHeight);
        public static final Translation3d oppOpeningTopLeft = new Translation3d(LinesVertical.oppHubCenter, fieldWidth, openingHeight);
        public static final Translation3d oppOpeningTopRight = new Translation3d(LinesVertical.oppHubCenter, fieldWidth - openingWidth, openingHeight);
    }

    /** Right Trench constants */
    public static class RightTrench {
        public static final double width = Units.inchesToMeters(65.65);
        public static final double depth = Units.inchesToMeters(47.0);
        public static final double height = Units.inchesToMeters(40.25);
        public static final double openingWidth = Units.inchesToMeters(50.34);
        public static final double openingHeight = Units.inchesToMeters(22.25);

        public static final Translation3d openingTopLeft = new Translation3d(LinesVertical.hubCenter, openingWidth, openingHeight);
        public static final Translation3d openingTopRight = new Translation3d(LinesVertical.hubCenter, 0, openingHeight);
        public static final Translation3d middle = new Translation3d(LinesVertical.hubCenter, (openingTopLeft.getY() + openingTopRight.getY()) / 2, openingHeight);
        public static final Translation3d oppOpeningTopLeft = new Translation3d(LinesVertical.oppHubCenter, openingWidth, openingHeight);
        public static final Translation3d oppOpeningTopRight = new Translation3d(LinesVertical.oppHubCenter, 0, openingHeight);
    }

    /** Tower constants */
    public static class Tower {
        public static final double width = Units.inchesToMeters(49.25);
        public static final double depth = Units.inchesToMeters(45.0);
        public static final double height = Units.inchesToMeters(78.25);
        public static final double innerOpeningWidth = Units.inchesToMeters(32.250);
        public static final double frontFaceX = Units.inchesToMeters(43.51);
        public static final double uprightHeight = Units.inchesToMeters(72.1);
        public static final double lowRungHeight = Units.inchesToMeters(27.0);
        public static final double midRungHeight = Units.inchesToMeters(45.0);
        public static final double highRungHeight = Units.inchesToMeters(63.0);

        // Derived from Tag 31 (Blue Tower)
        public static final Translation2d centerPoint = new Translation2d(
            frontFaceX, ReferenceTags.blueTower.getY());

        public static final Translation2d leftUpright = new Translation2d(
            frontFaceX, ReferenceTags.blueTower.getY() + innerOpeningWidth / 2 + Units.inchesToMeters(0.75));

        public static final Translation2d rightUpright = new Translation2d(
            frontFaceX, ReferenceTags.blueTower.getY() - innerOpeningWidth / 2 - Units.inchesToMeters(0.75));

        // Derived from Tag 15 (Red Tower)
        public static final Translation2d oppCenterPoint = new Translation2d(
            fieldLength - frontFaceX, ReferenceTags.redTower.getY());

        public static final Translation2d oppLeftUpright = new Translation2d(
            fieldLength - frontFaceX, ReferenceTags.redTower.getY() + innerOpeningWidth / 2 + Units.inchesToMeters(0.75));

        public static final Translation2d oppRightUpright = new Translation2d(
            fieldLength - frontFaceX, ReferenceTags.redTower.getY() - innerOpeningWidth / 2 - Units.inchesToMeters(0.75));
    }

    public static class Depot {
        public static final double width = Units.inchesToMeters(42.0);
        public static final double depth = Units.inchesToMeters(27.0);
        public static final double height = Units.inchesToMeters(1.125);
        public static final double distanceFromCenterY = Units.inchesToMeters(75.93);

        public static final Translation3d depotCenter = new Translation3d(depth, (fieldWidth / 2) + distanceFromCenterY, height);
        public static final Translation3d leftCorner = new Translation3d(depth, (fieldWidth / 2) + distanceFromCenterY + (width / 2), height);
        public static final Translation3d rightCorner = new Translation3d(depth, (fieldWidth / 2) + distanceFromCenterY - (width / 2), height);
    }

    public static class Outpost {
        public static final double width = Units.inchesToMeters(31.8);
        public static final double openingDistanceFromFloor = Units.inchesToMeters(28.1);
        public static final double height = Units.inchesToMeters(7.0);

        // Derived from Tag 29
        public static final Translation2d centerPoint = new Translation2d(0, ReferenceTags.blueOutpost.getY());
    }

    /**
     * Extracted directly from 2026-rebuilt-welded.json
     */
    private static class ReferenceTags {
        // Tag 26: Blue Hub Center Face (ID: 26)
        // JSON: x: 4.0218614, y: 4.0346376, z: 1.12395, W: 6.12e-17, Z: 1.0 (180 deg)
        public static final Pose2d blueHubFace = new Pose2d(
            4.0218614, 4.0346376, Rotation2d.fromDegrees(180));

        // Tag 4: Red Hub Center Face (ID: 4)
        // JSON: x: 11.3118646, y: 4.0346376, z: 1.12395, W: 6.12e-17, Z: 1.0 (180 deg)
        public static final Pose2d redHubFace = new Pose2d(
            11.3118646, 4.0346376, Rotation2d.fromDegrees(180));

        // Tag 20: Blue Hub Far (ID: 20)
        // JSON: x: 5.2291742, y: 4.0346376, z: 1.12395, W: 1.0, Z: 0.0 (0 deg)
        public static final Pose2d blueHubFar = new Pose2d(
            5.2291742, 4.0346376, Rotation2d.fromDegrees(0));

        // Tag 18: Blue Hub Right (ID: 18)
        // JSON: x: 4.6256194, y: 3.4312352, z: 1.12395, W: -0.70710678, Z: 0.70710678 (270 deg)
        public static final Pose2d blueHubRight = new Pose2d(
            4.6256194, 3.4312352, Rotation2d.fromDegrees(270));

        // Tag 21: Blue Hub Left (ID: 21)
        // JSON: x: 4.6256194, y: 4.63804, z: 1.12395, W: 0.70710678, Z: 0.70710678 (90 deg)
        public static final Pose2d blueHubLeft = new Pose2d(
            4.6256194, 4.63804, Rotation2d.fromDegrees(90));

        // Tag 10: Red Alliance Wall (ID: 10)
        // JSON: x: 12.5191774, y: 4.0346376, z: 1.12395, W: 1.0, Z: 0.0 (0 deg)
        public static final Pose2d redAllianceWall = new Pose2d(
            12.5191774, 4.0346376, Rotation2d.fromDegrees(0));

        // Tag 31: Blue Tower (ID: 31)
        // JSON: x: 0.0080772, y: 3.7457126, z: 0.55245, W: 1.0, Z: 0.0 (0 deg)
        public static final Pose2d blueTower = new Pose2d(
            0.0080772, 3.7457126, Rotation2d.fromDegrees(0));

        // Tag 15: Red Tower (ID: 15)
        // JSON: x: 16.5329616, y: 4.3235626, z: 0.55245, W: 6.12e-17, Z: 1.0 (180 deg)
        public static final Pose2d redTower = new Pose2d(
            16.5329616, 4.3235626, Rotation2d.fromDegrees(180));

        // Tag 29: Blue Outpost (ID: 29)
        // JSON: x: 0.007747, y: 0.6659626, z: 0.55245, W: 1.0, Z: 0.0 (0 deg)
        public static final Pose2d blueOutpost = new Pose2d(
            0.007747, 0.6659626, Rotation2d.fromDegrees(0));
    }
}