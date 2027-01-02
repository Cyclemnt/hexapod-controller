#pragma once
#include <array>

namespace hexapod::core {

/// Every tunable of the locomotion stack. See locomotion_controller.yaml for units and meaning.
struct Config {
    // Postures and body
    double sittingHeight{0.010};
    double standingHeight{-0.102454};
    double stanceRadius{0.135};
    double standingTransitionTimeSec{2.5};
    double bodyPoseFilterTauSec{0.12};
    double minFootSeparation{0.080};
    // Gait (default phases = tripod)
    std::array<double, 6> phaseOffsets{0.0, 0.5, 0.0, 0.5, 0.0, 0.5};
    double cyclePeriodSec{4.0};
    double dutyFactor{0.60};
    double maxStepRadius{0.035};
    // Swing
    double stepHeight{0.030};
    double swingVerticalMarginRatio{0.15};
    double probeVelocity{0.0};
    double maxProbingDistance{0.0};
    double stepHeightBoost{0.0};
    // Contact detection: residual = effort - model(measured velocity), see contact_estimator.hpp
    bool enableContactDetection{false};
    std::array<double, 6> coxaOffsets{-0.0158, 0.0015, -0.0373, 0.0148, 0.0185, -0.0016};   // Nm, per leg
    std::array<double, 6> femurOffsets{-0.0531, -0.0161, -0.0614, -0.0449, -0.0150, -0.0499};
    std::array<double, 4> coxaSlopes{-0.2914, -0.0311, -0.2339, -0.0842};                   // a1..a4
    std::array<double, 4> femurSlopes{-0.4029, 0.0370, -0.1562, -0.1187};
    double frictionWidth{0.15};           // rad/s
    double femurContactThreshold{0.15};   // Nm
    double coxaObstacleThreshold{0.24};   // Nm
    double femurFreeThreshold{0.12};      // Nm, no obstacle detection while the leg carries load
    int contactDebounceSamples{3};
    double trackingDelaySec{0.09};        // command -> measured position
    std::array<double, 2> touchdownWindow{0.5, 1.6};  // swing phase, 1 = planned touchdown
    std::array<double, 2> obstacleWindow{0.1, 0.7};
    // Terrain adaptation
    bool enableTerrainAdaptation{false};
    double terrainAttitudeDecayTauSec{2.0};
    double imuWeight{1.00};
    double maxTiltAngleRad{0.35};
    double maxComShiftM{0.035};

    bool probingEnabled() const { return maxProbingDistance > 1e-6 && probeVelocity > 1e-6; }
    /// A swing does not end at the planned touchdown if a later contact is still awaited.
    bool waitsForContact() const { return enableContactDetection || probingEnabled(); }
};

}  // namespace hexapod::core
