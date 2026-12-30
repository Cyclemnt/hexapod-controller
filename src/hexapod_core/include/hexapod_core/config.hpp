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
    // Contact detection
    bool enableContactDetection{false};
    double effortThreshold{0.55};
    double criticalEffortThreshold{0.95};
    double trackingErrorThresholdRad{0.06};
    double obstacleEffortThreshold{1.20};
    // Terrain adaptation
    bool enableTerrainAdaptation{false};
    double terrainAttitudeDecayTauSec{2.0};
    double imuWeight{1.00};
    double maxTiltAngleRad{0.35};
    double maxComShiftM{0.035};

    bool probingEnabled() const { return maxProbingDistance > 1e-6 && probeVelocity > 1e-6; }
};

}  // namespace hexapod::core
