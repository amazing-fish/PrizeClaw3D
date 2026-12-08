#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>

namespace prizeclaw {

enum class GamePhase : int32_t {
    IDLE_OBSERVE = 0,
    MOVING_GANTRY = 1,
    DROPPING_CLAW = 2,
    CLOSING_GRIP = 3,
    LIFTING_CLAW = 4,
    RETURNING_TO_CHUTE = 5,
    RELEASING = 6,
    RESULT_COOLDOWN = 7
};

enum class PlushType : int32_t {
    MOCHI_CAT = 0,    // Oblate ball + tiny nub ears
    LOP_BUNNY = 1,    // Narrow neck + long drooping ears (high hookability)
    CHUBBY_BEAR = 2,  // Heavy torso + 4 stubby limbs (armpit crevices)
    FLAT_WHALE = 3    // Wide flat pillow + tail fin (hardest flat pickup)
};

enum class MaterialKind : uint64_t {
    DEFAULT = 0,
    CLAW_RUBBER_TIP = 1,
    CLAW_METAL_SHAFT = 2,
    PLUSH_SOFT = 3,
    PLUSH_VELVET = 4,
    PLUSH_SMOOTH = 5,
    ACRYLIC = 6,
    FLOOR_FELT = 7
};

struct BodyPose {
    float px = 0.0f;
    float py = 0.0f;
    float pz = 0.0f;
    float qx = 0.0f;
    float qy = 0.0f;
    float qz = 0.0f;
    float qw = 1.0f;
};

struct Vec3f {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct HapticEvents {
    bool clawTouchedPlush = false;
    bool clawTouchedFloor = false;
    bool gripClosedClick = false;
    bool gripReleasedClick = false;
    bool prizeWonChime = false;
    float motorSpeedNorm = 0.0f;
};

struct RenderSnapshot {
    // 0: Gantry, 1: ClawHub, 2..4: Prongs 0..2, 5..8: Plush 0..3
    static constexpr int BODY_COUNT = 9;
    static constexpr int PLUSH_COUNT = 4;

    std::array<BodyPose, BODY_COUNT> poses{};
    std::array<Vec3f, PLUSH_COUNT> plushAccel{};
    GamePhase phase = GamePhase::IDLE_OBSERVE;
    float cableLength = 0.12f;
    float prongTargetAngleRad = 0.65f;
    int32_t totalAttempts = 0;
    int32_t totalWins = 0;
    int32_t lastWonPlushIndex = -1;
    std::array<int32_t, PLUSH_COUNT> plushWins{};
    HapticEvents haptics{};
};

struct PhysicsHealthMetrics {
    int32_t tunnelingViolations = 0;
    int32_t blowupViolations = 0;
    int32_t nanViolations = 0;
    float maxBodySpeed = 0.0f;
    double totalStepTimeMicros = 0.0;
    int64_t totalSteps = 0;
};

struct CabinetDims {
    static constexpr float WIDTH = 0.68f;        // Inner X: [-0.34, +0.34] (exterior [-0.37, +0.37], W=0.74)
    static constexpr float DEPTH = 0.68f;        // Inner Z: [-0.91, -0.23] (exterior [-0.94, -0.20], D=0.74)
    static constexpr float MIN_Z = -0.91f;
    static constexpr float MAX_Z = -0.23f;
    static constexpr float FLOOR_Y = -0.06f;     // Waist-high playfield deck (0.82m above -0.88m studio floor)
    static constexpr float TRAY_Y = -0.56f;      // Lower prize retrieval bin floor
    static constexpr float RAIL_Y = 0.55f;       // Overhead gantry rail height (0.61m above FLOOR_Y)
    static constexpr float CEIL_Y = 0.62f;       // Inner showcase ceiling below marquee lightbox
    static constexpr float CHUTE_MAX_X = -0.10f; // Square 0.24m x 0.24m chute hole
    static constexpr float CHUTE_MIN_Z = -0.47f;
    static constexpr float GANTRY_MIN_X = -0.24f;
    static constexpr float GANTRY_MAX_X = 0.25f;
    static constexpr float GANTRY_MIN_Z = -0.81f;
    static constexpr float GANTRY_MAX_Z = -0.33f;
    static constexpr float HOME_X = -0.22f;
    static constexpr float HOME_Z = -0.35f;
};

class ClawWorld {
public:
    static constexpr float FIXED_DT = 1.0f / 120.0f;

    ClawWorld();
    ~ClawWorld();

    ClawWorld(const ClawWorld&) = delete;
    ClawWorld& operator=(const ClawWorld&) = delete;

    void init(uint32_t seed = 1337u);
    void resetAllPlushies(uint32_t seed = 1337u);

    // User / automated control inputs
    void setJoystickInput(float moveX, float moveZ);
    void setGantryTarget(float targetX, float targetZ);
    void triggerDrop();
    bool isIdle() const;

    // Advance physics with fixed 120Hz timestep + accumulator clamping; fills interpolated render snapshot
    void update(float frameDtSeconds, RenderSnapshot& outSnapshot);

    // Direct single fixed step (used by headless stress harness)
    void stepFixed();
    void fillInterpolatedSnapshot(float alpha, RenderSnapshot& outSnapshot);

    // Query exact current world position of a plush (for automated stress-test targeting)
    Vec3f getPlushPosition(int32_t plushIndex) const;
    GamePhase getPhase() const;
    const PhysicsHealthMetrics& getHealthMetrics() const { return mHealth; }
    void setGripTorqueLimit(float torqueNm);
    float getGripTorqueLimit() const { return mGripTorqueLimit; }

private:
    struct Impl;
    std::unique_ptr<Impl> mImpl;

    float mAccumulator = 0.0f;
    float mGripTorqueLimit = 0.072f;
    PhysicsHealthMetrics mHealth{};
};

} // namespace prizeclaw
