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
    MOCHI_CAT = 0,     // Oblate smooth ball + tiny nub ears (rolls easily)
    LOP_BUNNY = 1,     // Narrow neck + long drooping velvet ears (high hookability)
    CHUBBY_BEAR = 2,   // Heavy balanced torso + 4 stubby limbs (armpit crevices)
    FLAT_WHALE = 3,    // Wide flat pillow + tail fin (hard flat pickup / edge flipper)
    SHIBA_CAPSULE = 4, // Tall sitting bolster + curled tail + high COM (tips & wedges)
    OCTO_STAR = 5      // Domed velvet head + 4 splayed tentacles (center grab vs tentacle slip)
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

/**
 * Frozen JniBridge v2 flat float-buffer layout contract.
 * Derived strictly from FIXED_CLAW_BODY_COUNT and PLUSH_COUNT (zero magic offsets).
 * Mirrors ClawSnapshotLayout in NativeClawPhysics.kt.
 */
struct SnapshotLayout {
    static constexpr int LAYOUT_VERSION = 2;
    static constexpr int FIXED_CLAW_BODY_COUNT = 5; // 0: Gantry, 1: ClawHub, 2..4: Prongs 0..2
    static constexpr int PLUSH_COUNT = 6;
    static constexpr int BODY_COUNT = FIXED_CLAW_BODY_COUNT + PLUSH_COUNT; // 11
    static constexpr int FLOATS_PER_POSE = 7;
    static constexpr int FLOATS_PER_ACCEL = 3;

    static constexpr int POSES_OFFSET = 0;
    static constexpr int POSES_FLOATS = BODY_COUNT * FLOATS_PER_POSE;      // 77
    static constexpr int ACCEL_OFFSET = POSES_OFFSET + POSES_FLOATS;       // 77
    static constexpr int ACCEL_FLOATS = PLUSH_COUNT * FLOATS_PER_ACCEL;    // 18
    static constexpr int META_OFFSET = ACCEL_OFFSET + ACCEL_FLOATS;        // 95

    static constexpr int IDX_PHASE = META_OFFSET + 0;
    static constexpr int IDX_CABLE_LENGTH = META_OFFSET + 1;
    static constexpr int IDX_TOTAL_ATTEMPTS = META_OFFSET + 2;
    static constexpr int IDX_TOTAL_WINS = META_OFFSET + 3;
    static constexpr int IDX_LAST_WON_PLUSH = META_OFFSET + 4;
    static constexpr int IDX_HAPTIC_BITS = META_OFFSET + 5;
    static constexpr int IDX_MOTOR_SPEED_NORM = META_OFFSET + 6;
    static constexpr int IDX_CONTACT_IMPULSE_NORM = META_OFFSET + 7;
    static constexpr int IDX_NEWLY_WON_MASK = META_OFFSET + 8;
    static constexpr int IDX_PLAYFIELD_MASK = META_OFFSET + 9;
    static constexpr int IDX_GRIP_TORQUE_NORM = META_OFFSET + 10;
    static constexpr int META_FLOATS = 11;

    static constexpr int PLUSH_WINS_OFFSET = META_OFFSET + META_FLOATS;    // 106
    static constexpr int PLUSH_WINS_FLOATS = PLUSH_COUNT;                  // 6
    static constexpr int OUTPUT_FLOAT_COUNT = PLUSH_WINS_OFFSET + PLUSH_WINS_FLOATS; // 112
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
    bool clawTouchedAcrylic = false;
    bool stopDescentTriggered = false;
    float motorSpeedNorm = 0.0f;
    float contactImpulseNorm = 0.0f;
};

struct RenderSnapshot {
    static constexpr int BODY_COUNT = SnapshotLayout::BODY_COUNT;
    static constexpr int PLUSH_COUNT = SnapshotLayout::PLUSH_COUNT;

    std::array<BodyPose, BODY_COUNT> poses{};
    std::array<Vec3f, PLUSH_COUNT> plushAccel{};
    GamePhase phase = GamePhase::IDLE_OBSERVE;
    float cableLength = 0.08f;
    float prongTargetAngleRad = 0.70f;
    int32_t totalAttempts = 0;
    int32_t totalWins = 0;
    int32_t lastWonPlushIndex = -1;
    uint32_t newlyWonPlushMask = 0u;
    uint32_t playfieldPlushMask = (1u << PLUSH_COUNT) - 1u;
    float activeGripTorqueNorm = 1.0f;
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
    static constexpr float WIDTH = 0.80f;        // Inner X: [-0.40, +0.40] (exterior [-0.43, +0.43], W=0.86)
    static constexpr float DEPTH = 0.46f;        // Inner Z: [-0.67, -0.21] (exterior [-0.70, -0.18], D=0.52)
    static constexpr float MIN_Z = -0.67f;
    static constexpr float MAX_Z = -0.21f;
    static constexpr float FLOOR_Y = -0.06f;     // Waist-high playfield deck (0.82m above -0.88m studio floor)
    static constexpr float TRAY_Y = -0.56f;      // Lower prize retrieval bin floor
    static constexpr float RAIL_Y = 0.55f;       // Overhead gantry rail height (0.61m above FLOOR_Y)
    static constexpr float CEIL_Y = 0.62f;       // Inner showcase ceiling below marquee lightbox
    static constexpr float CHUTE_MAX_X = -0.16f; // Square 0.24m x 0.24m chute hole: x in [-0.40, -0.16]
    static constexpr float CHUTE_MIN_Z = -0.45f; // z in [-0.45, -0.21]
    static constexpr float GANTRY_MIN_X = -0.32f;
    static constexpr float GANTRY_MAX_X = 0.32f;
    static constexpr float GANTRY_MIN_Z = -0.59f;
    static constexpr float GANTRY_MAX_Z = -0.29f;
    static constexpr float HOME_X = -0.28f;
    static constexpr float HOME_Z = -0.33f;
};

class ClawWorld {
public:
    static constexpr float FIXED_DT = 1.0f / 120.0f;
    static constexpr float MIN_TORQUE_NM = 0.025f;
    static constexpr float MAX_TORQUE_NM = 1.50f;
    static constexpr float DEFAULT_PICKUP_TORQUE_NM = 0.132f;
    static constexpr float DEFAULT_CARRY_TORQUE_NM = 0.064f;

    ClawWorld();
    ~ClawWorld();

    ClawWorld(const ClawWorld&) = delete;
    ClawWorld& operator=(const ClawWorld&) = delete;

    void init(uint32_t seed = 1337u);
    void resetAllPlushies(uint32_t seed = 1337u);
    int32_t restockWonPlushies(uint32_t seed = 1337u);

    // User / automated control inputs
    void setJoystickInput(float moveX, float moveZ);
    void setGantryTarget(float targetX, float targetZ);
    void triggerDrop();
    bool triggerStopDescent();
    bool isIdle() const;

    // Advance physics with fixed 120Hz timestep + accumulator clamping; fills interpolated render snapshot
    void update(float frameDtSeconds, RenderSnapshot& outSnapshot);

    // Direct single fixed step (used by headless stress harness)
    void stepFixed();
    void fillInterpolatedSnapshot(float alpha, RenderSnapshot& outSnapshot);

    // Query exact current world position and playfield membership of a plush
    Vec3f getPlushPosition(int32_t plushIndex) const;
    bool isPlushOnPlayfield(int32_t plushIndex) const;
    int32_t remainingPlayfieldPlushCount() const;
    uint32_t getPlayfieldPlushMask() const;
    float getCableLength() const;
    GamePhase getPhase() const;
    const PhysicsHealthMetrics& getHealthMetrics() const { return mHealth; }

    void setGripTorqueProfile(float pickupTorqueNm, float carryTorqueNm);
    void setGripTorqueLimit(float torqueNm);
    float getGripTorqueLimit() const { return mPickupTorqueNm; }
    float getCarryTorqueLimit() const { return mCarryTorqueNm; }
    void setAutoRestockMinPlayfieldCount(int32_t minCount);

private:
    struct Impl;
    std::unique_ptr<Impl> mImpl;

    float mAccumulator = 0.0f;
    float mPickupTorqueNm = DEFAULT_PICKUP_TORQUE_NM;
    float mCarryTorqueNm = DEFAULT_CARRY_TORQUE_NM;
    int32_t mAutoRestockMinPlayfield = 2;
    PhysicsHealthMetrics mHealth{};
};

} // namespace prizeclaw
