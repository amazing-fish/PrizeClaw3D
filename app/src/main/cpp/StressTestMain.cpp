#include "ClawWorld.h"

#include <array>
#include <cstdio>
#include <random>

using namespace prizeclaw;

int main() {
    ClawWorld world;
    world.init(2026u);

    constexpr int kTotalCycles = 100;
    constexpr const char* kPlushNames[4] = {
        "plush_mochi (Round Ball)",
        "plush_bunny (Long-Ear Neck)",
        "plush_bear  (Heavy Limbed)",
        "plush_whale (Flat Cushion)"
    };

    std::mt19937 rng(20261206u);
    // Realistic human aim error around target center (±2.8 cm)
    std::normal_distribution<float> aimError(0.0f, 0.022f);

    std::array<int, 4> attemptsPerPlush{};
    std::array<int, 4> winsPerPlush{};
    RenderSnapshot snap{};

    std::printf("Running 100 continuous Jolt Physics grab cycles (120Hz fixed timestep + LinearCast CCD)...\n");

    for (int cycle = 0; cycle < kTotalCycles; ++cycle) {
        // Reset plush pile every 20 cycles to test both undisturbed and disturbed pile physics
        if (cycle > 0 && cycle % 20 == 0) {
            world.resetAllPlushies(2026u + static_cast<uint32_t>(cycle));
            for (int s = 0; s < 60; ++s) world.stepFixed();
        }

        const int targetPlush = cycle % 4;
        attemptsPerPlush[targetPlush]++;

        const Vec3f targetPos = world.getPlushPosition(targetPlush);
        const float aimX = targetPos.x + aimError(rng);
        const float aimZ = targetPos.z + aimError(rng);

        // 1. Move gantry to target
        world.setGantryTarget(aimX, aimZ);
        for (int step = 0; step < 360; ++step) {
            world.stepFixed();
            if (world.getPhase() == GamePhase::IDLE_OBSERVE) break;
        }

        // 2. Trigger full drop -> close -> lift -> return -> release -> result cycle
        const int winsBefore = snap.totalWins;
        world.triggerDrop();
        int safetySteps = 0;
        bool finishedCycle = false;
        while (safetySteps < 1800) { // Max 15s sim time per cycle
            world.stepFixed();
            safetySteps++;
            if (world.getPhase() == GamePhase::IDLE_OBSERVE) {
                finishedCycle = true;
                break;
            }
        }
        world.fillInterpolatedSnapshot(1.0f, snap);

        if (!finishedCycle) {
            std::printf("ERROR: Cycle %d failed to return to IDLE (stuck in phase %d)!\n",
                        cycle, static_cast<int>(world.getPhase()));
            return 2;
        }

        if (snap.totalWins > winsBefore && snap.lastWonPlushIndex >= 0 && snap.lastWonPlushIndex < 4) {
            winsPerPlush[snap.lastWonPlushIndex]++;
        }
    }

    const auto& h = world.getHealthMetrics();
    const double avgStepUs = h.totalSteps > 0 ? (h.totalStepTimeMicros / static_cast<double>(h.totalSteps)) : 0.0;

    std::printf("\n=== 100-Cycle Jolt Physics Stress Test Report ===\n");
    std::printf("Total cycles completed : %d / %d\n", kTotalCycles, kTotalCycles);
    std::printf("Total 120Hz steps      : %lld (avg %.1f us/step)\n", static_cast<long long>(h.totalSteps), avgStepUs);
    std::printf("Tunneling violations   : %d (requirement: 0)\n", h.tunnelingViolations);
    std::printf("Blowup violations      : %d (requirement: 0)\n", h.blowupViolations);
    std::printf("NaN violations         : %d (requirement: 0)\n", h.nanViolations);
    std::printf("Peak rigid-body speed  : %.2f m/s\n", h.maxBodySpeed);
    std::printf("\nPer-Plush Grab Distribution (pure physics emergence, grip torque = %.2f N*m):\n",
                world.getGripTorqueLimit());
    for (int i = 0; i < 4; ++i) {
        const float pct = attemptsPerPlush[i] > 0
            ? (100.0f * static_cast<float>(winsPerPlush[i]) / static_cast<float>(attemptsPerPlush[i]))
            : 0.0f;
        std::printf("  %-28s : %2d / %2d wins (%5.1f%%)\n",
                    kPlushNames[i], winsPerPlush[i], attemptsPerPlush[i], pct);
    }

    if (h.tunnelingViolations > 0 || h.blowupViolations > 0 || h.nanViolations > 0) {
        std::printf("RESULT: FAILED stability checks!\n");
        return 1;
    }

    std::printf("RESULT: PASSED (Zero tunneling, zero blowups, zero NaNs)\n");
    return 0;
}
