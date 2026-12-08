#include "ClawWorld.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <random>

using namespace prizeclaw;

namespace {

constexpr const char* kPlushNames[SnapshotLayout::PLUSH_COUNT] = {
    "0: Mochi Cat     (Round Smooth)",
    "1: Lop Bunny     (Velvet Ears) ",
    "2: Chubby Bear   (Heavy Limbed)",
    "3: Flat Whale    (Flat Cushion)",
    "4: Shiba Capsule (Top-Heavy)   ",
    "5: Octo Star     (Splayed Lobe)"
};

struct SweepMetrics {
    int totalCycles = 0;
    int totalLifted = 0;
    int totalSlippedAfterLift = 0;
    int totalWins = 0;
    int targetWins = 0;
    std::array<int, SnapshotLayout::PLUSH_COUNT> attempts{};
    std::array<int, SnapshotLayout::PLUSH_COUNT> lifted{};
    std::array<int, SnapshotLayout::PLUSH_COUNT> wins{};
    std::array<int, SnapshotLayout::PLUSH_COUNT> targetPlushWins{};
    float maxContactImpulseSeen = 0.0f;
    bool sawAcrylicHit = false;
    double sumHubErrAtDrop = 0.0;
};

// Portable cross-stdlib deterministic Gaussian pair (Box-Muller over raw mt19937 uint32 bits).
// Avoids libstdc++/libc++ std::normal_distribution implementation drift across GCC 13 vs GCC 15.
inline void sampleDeterministicGaussianPair(std::mt19937& rng, float sigma, float& outX, float& outZ) {
    constexpr double kInv2Pow32 = 1.0 / 4294967296.0;
    constexpr double kTwoPi = 6.28318530717958647692;
    const double u1 = (static_cast<double>(rng()) + 0.5) * kInv2Pow32;
    const double u2 = (static_cast<double>(rng()) + 0.5) * kInv2Pow32;
    const double r = std::sqrt(-2.0 * std::log(u1)) * static_cast<double>(sigma);
    const double theta = kTwoPi * u2;
    outX = static_cast<float>(r * std::cos(theta));
    outZ = static_cast<float>(r * std::sin(theta));
}

bool runSkillSweep(
    ClawWorld& world,
    int cycles,
    float aimSigmaMeters,
    uint32_t rngSeed,
    SweepMetrics& out
) {
    std::mt19937 rng(rngSeed);
    RenderSnapshot snap{};

    world.resetAllPlushies(rngSeed ^ 0x55AA1234u);
    for (int s = 0; s < 60; ++s) world.stepFixed();
    world.fillInterpolatedSnapshot(1.0f, snap); // drain init events

    for (int cycle = 0; cycle < cycles; ++cycle) {
        if (cycle > 0 && cycle % 24 == 0) {
            world.resetAllPlushies(rngSeed + static_cast<uint32_t>(cycle * 17));
            for (int s = 0; s < 60; ++s) world.stepFixed();
            world.fillInterpolatedSnapshot(1.0f, snap);
        }

        // Pick next target plush; restock won plushies if target was already captured into tray.
        const int targetPlush = cycle % SnapshotLayout::PLUSH_COUNT;
        if (!world.isPlushOnPlayfield(targetPlush)) {
            world.restockWonPlushies(rngSeed + static_cast<uint32_t>(cycle * 31));
            for (int s = 0; s < 48; ++s) world.stepFixed();
            world.fillInterpolatedSnapshot(1.0f, snap);
        }

        out.totalCycles++;
        out.attempts[targetPlush]++;

        const Vec3f targetPos = world.getPlushPosition(targetPlush);
        const float startY = targetPos.y;
        float errX = 0.0f;
        float errZ = 0.0f;
        sampleDeterministicGaussianPair(rng, aimSigmaMeters, errX, errZ);
        const float aimX = targetPos.x + errX;
        const float aimZ = targetPos.z + errZ;

        world.setGantryTarget(aimX, aimZ);
        for (int step = 0; step < 360; ++step) {
            world.stepFixed();
            if (world.getPhase() == GamePhase::IDLE_OBSERVE) break;
        }
        // Realistic 0.45s human aim pause after releasing joystick before pressing DROP
        for (int settle = 0; settle < 54; ++settle) {
            world.stepFixed();
        }

        world.fillInterpolatedSnapshot(1.0f, snap);
        const auto& hubPose = snap.poses[1];
        out.sumHubErrAtDrop += std::hypot(hubPose.px - targetPos.x, hubPose.pz - targetPos.z);

        world.triggerDrop();
        int safetySteps = 0;
        bool finishedCycle = false;
        bool liftedThisCycle = false;
        uint32_t cycleWonMask = 0u;

        while (safetySteps < 1800) {
            world.stepFixed();
            safetySteps++;
            // Drain snapshot every 2 steps (60Hz render cadence) just like Android runtime.
            if ((safetySteps & 1) == 0) {
                world.fillInterpolatedSnapshot(1.0f, snap);
                cycleWonMask |= snap.newlyWonPlushMask;
                if (snap.haptics.contactImpulseNorm > out.maxContactImpulseSeen) {
                    out.maxContactImpulseSeen = snap.haptics.contactImpulseNorm;
                }
                if (snap.haptics.clawTouchedAcrylic) {
                    out.sawAcrylicHit = true;
                }
            }
            const GamePhase ph = world.getPhase();
            if (ph == GamePhase::LIFTING_CLAW || ph == GamePhase::RETURNING_TO_CHUTE) {
                const Vec3f curPos = world.getPlushPosition(targetPlush);
                if (curPos.y > startY + 0.10f) {
                    liftedThisCycle = true;
                }
            }
            if (ph == GamePhase::IDLE_OBSERVE) {
                finishedCycle = true;
                break;
            }
        }
        world.fillInterpolatedSnapshot(1.0f, snap);
        cycleWonMask |= snap.newlyWonPlushMask;

        if (!finishedCycle) {
            std::printf("ERROR: Cycle %d (sigma=%.3f) failed to return to IDLE (phase=%d)!\n",
                        cycle, aimSigmaMeters, static_cast<int>(world.getPhase()));
            return false;
        }

        const bool targetWon = (cycleWonMask & (1u << targetPlush)) != 0u;
        if (targetWon) {
            out.targetWins++;
            out.targetPlushWins[targetPlush]++;
        }
        if (liftedThisCycle) {
            out.totalLifted++;
            out.lifted[targetPlush]++;
            if (!targetWon) {
                out.totalSlippedAfterLift++;
            }
        }
        if (cycleWonMask != 0u) {
            for (int p = 0; p < SnapshotLayout::PLUSH_COUNT; ++p) {
                if ((cycleWonMask & (1u << p)) != 0u) {
                    out.totalWins++;
                    out.wins[p]++;
                }
            }
        }
    }
    return true;
}

bool verifyMidDescentStopPrecision(ClawWorld& world) {
    world.resetAllPlushies(9901u);
    for (int s = 0; s < 60; ++s) world.stepFixed();
    RenderSnapshot snap{};
    world.fillInterpolatedSnapshot(1.0f, snap);

    // Move gantry over clear zone (front-left chute center) so stop height is tested cleanly.
    const float targetCables[3] = {0.16f, 0.25f, 0.34f};
    for (int i = 0; i < 3; ++i) {
        world.setGantryTarget(CabinetDims::HOME_X, CabinetDims::HOME_Z);
        for (int s = 0; s < 240; ++s) {
            world.stepFixed();
            if (world.getPhase() == GamePhase::IDLE_OBSERVE) break;
        }
        world.triggerDrop();
        // Immediate stop within 80ms anti-bounce guard must be rejected.
        for (int s = 0; s < 4; ++s) world.stepFixed();
        if (world.triggerStopDescent()) {
            std::printf("ERROR: Anti-bounce guard failed to reject instant stop!\n");
            return false;
        }

        bool stopped = false;
        float stoppedCable = 0.0f;
        for (int s = 0; s < 400; ++s) {
            world.stepFixed();
            if (world.getPhase() == GamePhase::DROPPING_CLAW && world.getCableLength() >= targetCables[i]) {
                stopped = world.triggerStopDescent();
                stoppedCable = world.getCableLength();
                break;
            }
        }
        if (!stopped) {
            std::printf("ERROR: Mid-descent stop failed at target cable %.2fm\n", targetCables[i]);
            return false;
        }
        if (world.getPhase() != GamePhase::CLOSING_GRIP) {
            std::printf("ERROR: Phase after stop must be CLOSING_GRIP, got %d\n", static_cast<int>(world.getPhase()));
            return false;
        }
        const float err = std::fabs(stoppedCable - targetCables[i]);
        if (err > 0.02f) {
            std::printf("ERROR: Mid-descent stop height error %.4fm > 0.02m (target=%.2f, actual=%.3f)\n",
                        err, targetCables[i], stoppedCable);
            return false;
        }
        // Second stop press during CLOSING_GRIP must be rejected cleanly.
        if (world.triggerStopDescent()) {
            std::printf("ERROR: Duplicate stop accepted during CLOSING_GRIP\n");
            return false;
        }
        world.fillInterpolatedSnapshot(1.0f, snap);
        if (!snap.haptics.stopDescentTriggered) {
            std::printf("ERROR: stopDescentTriggered haptic flag missing after stop!\n");
            return false;
        }
        // Wait for clean return to IDLE_OBSERVE.
        bool returned = false;
        for (int s = 0; s < 1800; ++s) {
            world.stepFixed();
            if (world.getPhase() == GamePhase::IDLE_OBSERVE) {
                returned = true;
                break;
            }
        }
        if (!returned) {
            std::printf("ERROR: Cycle after mid-descent stop did not return to IDLE_OBSERVE!\n");
            return false;
        }
    }
    return true;
}

bool verifyTorqueClampFixAndPersistence(ClawWorld& world) {
    world.setGripTorqueLimit(0.072f);
    if (std::fabs(world.getGripTorqueLimit() - 0.072f) > 1e-4f) {
        std::printf("ERROR: setGripTorqueLimit(0.072f) clamped wrongly to %.4f!\n", world.getGripTorqueLimit());
        return false;
    }
    world.setGripTorqueProfile(ClawWorld::DEFAULT_PICKUP_TORQUE_NM, ClawWorld::DEFAULT_CARRY_TORQUE_NM);

    world.resetAllPlushies(4242u);
    if (world.remainingPlayfieldPlushCount() != SnapshotLayout::PLUSH_COUNT) {
        std::printf("ERROR: Expected %d plushies on playfield after reset\n", SnapshotLayout::PLUSH_COUNT);
        return false;
    }
    return true;
}

} // namespace

int main() {
    ClawWorld world;
    world.init(2026u);
    world.setAutoRestockMinPlayfieldCount(2);

    if (!verifyTorqueClampFixAndPersistence(world)) {
        return 3;
    }
    if (!verifyMidDescentStopPrecision(world)) {
        return 4;
    }

    SweepMetrics sharp{}, realistic{}, sloppy{};
    std::printf("Running 288-cycle deterministic Jolt Physics skill-monotonicity & funnel sweep (6 plushies)...\n");

    if (!runSkillSweep(world, 96, 0.008f, 202601u, sharp)) return 2;
    if (!runSkillSweep(world, 96, 0.022f, 202602u, realistic)) return 2;
    if (!runSkillSweep(world, 96, 0.045f, 202603u, sloppy)) return 2;

    const auto& h = world.getHealthMetrics();
    const double avgStepUs = h.totalSteps > 0 ? (h.totalStepTimeMicros / static_cast<double>(h.totalSteps)) : 0.0;

    const float sharpWinPct = 100.0f * static_cast<float>(sharp.totalWins) / static_cast<float>(sharp.totalCycles);
    const float realWinPct = 100.0f * static_cast<float>(realistic.totalWins) / static_cast<float>(realistic.totalCycles);
    const float sloppyWinPct = 100.0f * static_cast<float>(sloppy.totalWins) / static_cast<float>(sloppy.totalCycles);
    const float combinedLifted = static_cast<float>(sharp.totalLifted + realistic.totalLifted + sloppy.totalLifted);
    const float combinedSlipped = static_cast<float>(sharp.totalSlippedAfterLift + realistic.totalSlippedAfterLift + sloppy.totalSlippedAfterLift);
    const float slipAfterLiftPct = combinedLifted > 0.0f ? (100.0f * combinedSlipped / combinedLifted) : 0.0f;

    std::printf("\n=== v1.0 Jolt Physics 288-Cycle Deterministic Stress & Skill Report ===\n");
    std::printf("Torque profile         : pickup=%.3f N*m -> carry=%.3f N*m\n",
                world.getGripTorqueLimit(), world.getCarryTorqueLimit());
    std::printf("Total 120Hz steps      : %lld (avg %.1f us/step, limit <= 120 us)\n",
                static_cast<long long>(h.totalSteps), avgStepUs);
    std::printf("Stability violations   : tunnel=%d blowup=%d nan=%d | peakSpeed=%.2f m/s\n",
                h.tunnelingViolations, h.blowupViolations, h.nanViolations, h.maxBodySpeed);
    std::printf("Skill Monotonicity     : sharp(0.8cm)=%.1f%% (tgt %.1f%%, hubErr=%.1fcm) | realistic(2.2cm)=%.1f%% (tgt %.1f%%, hubErr=%.1fcm) | sloppy(4.5cm)=%.1f%% (tgt %.1f%%, hubErr=%.1fcm)\n",
                sharpWinPct, 100.0f * sharp.targetWins / sharp.totalCycles, 100.0 * sharp.sumHubErrAtDrop / sharp.totalCycles,
                realWinPct, 100.0f * realistic.targetWins / realistic.totalCycles, 100.0 * realistic.sumHubErrAtDrop / realistic.totalCycles,
                sloppyWinPct, 100.0f * sloppy.targetWins / sloppy.totalCycles, 100.0 * sloppy.sumHubErrAtDrop / sloppy.totalCycles);
    std::printf("Lift->Slip Funnel      : lifted=%.0f, slipped=%.0f (%.1f%% slip-after-lift)\n",
                combinedLifted, combinedSlipped, slipAfterLiftPct);
    std::printf("Contact telemetry      : maxImpulseNorm=%.3f, sawAcrylic=%s\n",
                std::max({sharp.maxContactImpulseSeen, realistic.maxContactImpulseSeen, sloppy.maxContactImpulseSeen}),
                (sharp.sawAcrylicHit || realistic.sawAcrylicHit || sloppy.sawAcrylicHit) ? "YES" : "NO");

    std::printf("\nPer-Plush Funnel (sharp 0.8cm / realistic 2.2cm / sloppy 4.5cm, 16 att each tier):\n");
    float minPct = 100.0f;
    float maxPct = 0.0f;
    for (int i = 0; i < SnapshotLayout::PLUSH_COUNT; ++i) {
        const int att = sharp.attempts[i] + realistic.attempts[i];
        const int lift = sharp.lifted[i] + realistic.lifted[i];
        const int win = sharp.wins[i] + realistic.wins[i];
        const float pct = att > 0 ? (100.0f * static_cast<float>(win) / static_cast<float>(att)) : 0.0f;
        const float liftPct = att > 0 ? (100.0f * static_cast<float>(lift) / static_cast<float>(att)) : 0.0f;
        if (pct < minPct) minPct = pct;
        if (pct > maxPct) maxPct = pct;
        std::printf("  %-32s : lifted %2d/%2d (%5.1f%%) | wins %2d/%2d (%5.1f%%) [S:%2d R:%2d L:%2d]\n",
                    kPlushNames[i], lift, att, liftPct, win, att, pct,
                    sharp.targetPlushWins[i], realistic.targetPlushWins[i], sloppy.targetPlushWins[i]);
    }

    bool ok = true;
    if (h.tunnelingViolations > 0 || h.blowupViolations > 0 || h.nanViolations > 0) {
        std::printf("FAIL: Stability violations detected!\n");
        ok = false;
    }
    if (avgStepUs > 120.0) {
        std::printf("FAIL: Average step time %.1f us exceeds 120 us budget!\n", avgStepUs);
        ok = false;
    }
    if (!(sharpWinPct > realWinPct && realWinPct > sloppyWinPct && sharpWinPct >= sloppyWinPct * 1.5f)) {
        std::printf("FAIL: Skill monotonicity violated (sharp=%.1f%%, real=%.1f%%, sloppy=%.1f%%)!\n",
                    sharpWinPct, realWinPct, sloppyWinPct);
        ok = false;
    }
    if (minPct < 12.0f || maxPct > 85.0f || (maxPct - minPct) < 20.0f) {
        std::printf("FAIL: Per-plush difficulty spread out of target bounds (min=%.1f%%, max=%.1f%%)!\n",
                    minPct, maxPct);
        ok = false;
    }
    if (slipAfterLiftPct < 8.0f || slipAfterLiftPct > 55.0f) {
        std::printf("FAIL: Slip-after-lift tension funnel %.1f%% outside [8%%, 55%%]!\n", slipAfterLiftPct);
        ok = false;
    }

    if (!ok) {
        std::printf("RESULT: FAILED v1.0 physics gates!\n");
        return 1;
    }

    std::printf("RESULT: PASSED all v1.0 deterministic physics, skill-monotonicity, funnel & drop-stop gates!\n");
    return 0;
}
