// Conflict-safe TPS bypass for Geometry Dash 2.2091 (Windows x64).
// Overrides GJBaseGameLayer::update's hardcoded 240 Hz step count only when enabled,
// when target TPS differs from 240, and when vanilla bytes are intact.

#pragma once

#include <cstdint>
#include <string>

namespace ap::tps_bypass {

    // Probes GD bytes and external mods once the game has loaded, then syncs state.
    void init(double targetTps, bool enabled);

    // Applies or disables the TPS bypass patch to match the requested settings.
    void sync(double targetTps, bool enabled);

    // True once init() has run ($on_game(Loaded)).
    bool isInitialized();

    // True while the binary patch is enabled and custom TPS (!= 240) is active.
    bool isActive();

    // Active target TPS (240.0 whenever inactive).
    double activeTps();

    // True if patching was deferred due to modified bytes or an overlapping patch.
    bool conflictDetected();

    // Human-readable conflict reason, empty if no conflict.
    std::string conflictReason();

    // Stores the step count read by the patched GJBaseGameLayer::update loop (clamped >= 1).
    void setExpectedSteps(int steps);

    // Consumes a thread-local driven-step override (set by DrivenStepScope).
    bool consumeDrivenStep(int& outSteps, double& outTps);

    // Tells getModifiedDelta that the next call comes from APT driving an exact step count.
    class DrivenStepScope {
    public:
        DrivenStepScope(int steps, double tps);
        ~DrivenStepScope();

        DrivenStepScope(DrivenStepScope const&) = delete;
        DrivenStepScope& operator=(DrivenStepScope const&) = delete;

    private:
        bool m_engaged = false;
        bool m_prevActive = false;
        int m_prevSteps = 1;
        double m_prevTps = 240.0;
    };

}
