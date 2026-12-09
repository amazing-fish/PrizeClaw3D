#include "ClawWorld.h"

#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyActivationListener.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <random>
#include <vector>

namespace prizeclaw {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegToRad = kPi / 180.0f;

std::once_flag gJoltInitOnce;

void ensureJoltInitialized() {
    std::call_once(gJoltInitOnce, []() {
        JPH::RegisterDefaultAllocator();
        JPH::Factory::sInstance = new JPH::Factory();
        JPH::RegisterTypes();
    });
}

namespace Layers {
static constexpr JPH::ObjectLayer NON_MOVING = 0;
static constexpr JPH::ObjectLayer MOVING = 1;
static constexpr JPH::ObjectLayer NUM_LAYERS = 2;
} // namespace Layers

namespace BroadPhaseLayers {
static constexpr JPH::BroadPhaseLayer NON_MOVING(0);
static constexpr JPH::BroadPhaseLayer MOVING(1);
static constexpr JPH::uint NUM_LAYERS = 2;
} // namespace BroadPhaseLayers

class BPLayerInterfaceImpl final : public JPH::BroadPhaseLayerInterface {
public:
    BPLayerInterfaceImpl() {
        mMap[Layers::NON_MOVING] = BroadPhaseLayers::NON_MOVING;
        mMap[Layers::MOVING] = BroadPhaseLayers::MOVING;
    }
    JPH::uint GetNumBroadPhaseLayers() const override { return BroadPhaseLayers::NUM_LAYERS; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer inLayer) const override {
        return mMap[inLayer];
    }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer inLayer) const override {
        return inLayer == BroadPhaseLayers::NON_MOVING ? "NON_MOVING" : "MOVING";
    }
#endif
private:
    JPH::BroadPhaseLayer mMap[Layers::NUM_LAYERS];
};

class ObjectVsBroadPhaseLayerFilterImpl final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer inLayer1, JPH::BroadPhaseLayer inLayer2) const override {
        if (inLayer1 == Layers::NON_MOVING) return inLayer2 == BroadPhaseLayers::MOVING;
        return true;
    }
};

class ObjectLayerPairFilterImpl final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer inLayer1, JPH::ObjectLayer inLayer2) const override {
        if (inLayer1 == Layers::NON_MOVING) return inLayer2 == Layers::MOVING;
        return true;
    }
};

struct PairFrictionSpec {
    float muStatic;
    float muDynamic;
    float restitution;
};

bool isPlushMat(MaterialKind k) {
    return k == MaterialKind::PLUSH_SOFT || k == MaterialKind::PLUSH_VELVET || k == MaterialKind::PLUSH_SMOOTH;
}

PairFrictionSpec lookupPairFriction(MaterialKind a, MaterialKind b) {
    if (static_cast<uint64_t>(a) > static_cast<uint64_t>(b)) std::swap(a, b);

    // Rubber claw tip x Plush fabric (high static stick, lower dynamic slip)
    if (a == MaterialKind::CLAW_RUBBER_TIP && isPlushMat(b)) {
        if (b == MaterialKind::PLUSH_VELVET) return {0.98f, 0.76f, 0.04f};
        if (b == MaterialKind::PLUSH_SMOOTH) return {0.54f, 0.36f, 0.05f};
        return {0.90f, 0.68f, 0.04f}; // PLUSH_SOFT
    }
    // Metal shaft x Plush fabric (slicker than rubber tips)
    if (a == MaterialKind::CLAW_METAL_SHAFT && isPlushMat(b)) {
        return {0.34f, 0.24f, 0.08f};
    }
    // Plush x Plush
    if (isPlushMat(a) && isPlushMat(b)) {
        return {0.72f, 0.55f, 0.10f};
    }
    // Plush x Acrylic walls / chute divider
    if (isPlushMat(a) && b == MaterialKind::ACRYLIC) {
        return {0.26f, 0.20f, 0.08f};
    }
    // Plush x Felt play floor
    if (isPlushMat(a) && b == MaterialKind::FLOOR_FELT) {
        if (a == MaterialKind::PLUSH_SMOOTH) return {0.58f, 0.45f, 0.08f};
        return {0.72f, 0.58f, 0.08f};
    }
    return {0.45f, 0.35f, 0.08f};
}

class ClawContactListener final : public JPH::ContactListener {
public:
    std::atomic<bool> clawHitPlush{false};
    std::atomic<bool> clawHitFloor{false};
    std::atomic<bool> clawHitAcrylic{false};
    std::atomic<int32_t> maxImpulseMilli{0};

    void clearStepFlags() {
        clawHitPlush.store(false, std::memory_order_relaxed);
        clawHitFloor.store(false, std::memory_order_relaxed);
        clawHitAcrylic.store(false, std::memory_order_relaxed);
        maxImpulseMilli.store(0, std::memory_order_relaxed);
    }

    float maxContactImpulseNorm() const {
        return std::clamp(static_cast<float>(maxImpulseMilli.load(std::memory_order_relaxed)) * 0.001f, 0.0f, 1.0f);
    }

    void OnContactAdded(
        const JPH::Body& inBody1,
        const JPH::Body& inBody2,
        const JPH::ContactManifold& inManifold,
        JPH::ContactSettings& ioSettings
    ) override {
        applyStickSlip(inBody1, inBody2, inManifold, ioSettings, true);
    }

    void OnContactPersisted(
        const JPH::Body& inBody1,
        const JPH::Body& inBody2,
        const JPH::ContactManifold& inManifold,
        JPH::ContactSettings& ioSettings
    ) override {
        applyStickSlip(inBody1, inBody2, inManifold, ioSettings, false);
    }

private:
    void recordImpulseNorm(float norm) {
        const int32_t milli = static_cast<int32_t>(std::clamp(norm, 0.0f, 1.0f) * 1000.0f);
        int32_t prev = maxImpulseMilli.load(std::memory_order_relaxed);
        while (milli > prev && !maxImpulseMilli.compare_exchange_weak(prev, milli, std::memory_order_relaxed)) {
        }
    }

    void applyStickSlip(
        const JPH::Body& b1,
        const JPH::Body& b2,
        const JPH::ContactManifold& manifold,
        JPH::ContactSettings& ioSettings,
        bool isAdded
    ) {
        const auto m1 = static_cast<MaterialKind>(b1.GetShape()->GetSubShapeUserData(manifold.mSubShapeID1));
        const auto m2 = static_cast<MaterialKind>(b2.GetShape()->GetSubShapeUserData(manifold.mSubShapeID2));

        const PairFrictionSpec spec = lookupPairFriction(m1, m2);

        float vTan = 0.0f;
        float vNormalAbs = 0.0f;
        if (!manifold.mRelativeContactPointsOn1.empty()) {
            const JPH::RVec3 p = manifold.GetWorldSpaceContactPointOn1(0);
            const JPH::Vec3 vRel = b1.GetPointVelocity(p) - b2.GetPointVelocity(p);
            const JPH::Vec3 n = manifold.mWorldSpaceNormal;
            const float vn = vRel.Dot(n);
            vNormalAbs = std::fabs(vn);
            const JPH::Vec3 vT = vRel - n * vn;
            vTan = vT.Length();
        }

        const float slipFrac = std::clamp((vTan - 0.03f) / 0.11f, 0.0f, 1.0f);
        ioSettings.mCombinedFriction = spec.muStatic + (spec.muDynamic - spec.muStatic) * slipFrac;
        ioSettings.mCombinedRestitution = spec.restitution;

        if (isAdded) {
            const bool isClaw1 = (m1 == MaterialKind::CLAW_RUBBER_TIP || m1 == MaterialKind::CLAW_METAL_SHAFT);
            const bool isClaw2 = (m2 == MaterialKind::CLAW_RUBBER_TIP || m2 == MaterialKind::CLAW_METAL_SHAFT);
            if ((isClaw1 && isPlushMat(m2)) || (isClaw2 && isPlushMat(m1))) {
                clawHitPlush.store(true, std::memory_order_relaxed);
                recordImpulseNorm(vNormalAbs / 1.4f);
            }
            if ((isClaw1 && m2 == MaterialKind::FLOOR_FELT) || (isClaw2 && m1 == MaterialKind::FLOOR_FELT)) {
                clawHitFloor.store(true, std::memory_order_relaxed);
                recordImpulseNorm(vNormalAbs / 1.6f);
            }
            if ((isClaw1 && m2 == MaterialKind::ACRYLIC) || (isClaw2 && m1 == MaterialKind::ACRYLIC) ||
                (isPlushMat(m1) && m2 == MaterialKind::ACRYLIC) || (isPlushMat(m2) && m1 == MaterialKind::ACRYLIC)) {
                if (vNormalAbs > 0.14f) {
                    clawHitAcrylic.store(true, std::memory_order_relaxed);
                    recordImpulseNorm(vNormalAbs / 1.8f);
                }
            }
        }
    }
};

BodyPose toBodyPose(const JPH::RVec3& pos, const JPH::Quat& rot) {
    BodyPose p;
    p.px = static_cast<float>(pos.GetX());
    p.py = static_cast<float>(pos.GetY());
    p.pz = static_cast<float>(pos.GetZ());
    p.qx = rot.GetX();
    p.qy = rot.GetY();
    p.qz = rot.GetZ();
    p.qw = rot.GetW();
    return p;
}

BodyPose lerpPose(const BodyPose& a, const BodyPose& b, float t) {
    BodyPose out;
    out.px = a.px + (b.px - a.px) * t;
    out.py = a.py + (b.py - a.py) * t;
    out.pz = a.pz + (b.pz - a.pz) * t;

    JPH::Quat qa(a.qx, a.qy, a.qz, a.qw);
    JPH::Quat qb(b.qx, b.qy, b.qz, b.qw);
    if (qa.Dot(qb) < 0.0f) qb = -qb;
    JPH::Quat qr = qa.SLERP(qb, t).Normalized();
    out.qx = qr.GetX();
    out.qy = qr.GetY();
    out.qz = qr.GetZ();
    out.qw = qr.GetW();
    return out;
}

JPH::RefConst<JPH::Shape> buildEllipsoidHull(float rx, float ry, float rz, MaterialKind mat) {
    JPH::Array<JPH::Vec3> pts;
    pts.reserve(42);
    pts.push_back(JPH::Vec3(0.0f, ry, 0.0f));
    pts.push_back(JPH::Vec3(0.0f, -ry, 0.0f));
    const int rings = 4;
    const int segs = 10;
    for (int r = 1; r <= rings; ++r) {
        const float phi = kPi * static_cast<float>(r) / static_cast<float>(rings + 1);
        const float sp = std::sin(phi);
        const float cp = std::cos(phi);
        for (int s = 0; s < segs; ++s) {
            const float theta = 2.0f * kPi * static_cast<float>(s) / static_cast<float>(segs);
            pts.push_back(JPH::Vec3(rx * sp * std::cos(theta), ry * cp, rz * sp * std::sin(theta)));
        }
    }
    JPH::ConvexHullShapeSettings hull(pts, 0.012f);
    hull.mUserData = static_cast<JPH::uint64>(mat);
    return hull.Create().Get();
}

JPH::RefConst<JPH::Shape> makeCapsule(float halfHeight, float radius, MaterialKind mat) {
    JPH::CapsuleShapeSettings cs(halfHeight, radius);
    cs.mUserData = static_cast<JPH::uint64>(mat);
    return cs.Create().Get();
}

JPH::RefConst<JPH::Shape> makeSphere(float radius, MaterialKind mat) {
    JPH::SphereShapeSettings ss(radius);
    ss.mUserData = static_cast<JPH::uint64>(mat);
    return ss.Create().Get();
}

JPH::RefConst<JPH::Shape> makeBox(float hx, float hy, float hz, MaterialKind mat) {
    JPH::BoxShapeSettings bs(JPH::Vec3(hx, hy, hz), 0.004f);
    bs.mUserData = static_cast<JPH::uint64>(mat);
    return bs.Create().Get();
}

} // namespace

struct ClawWorld::Impl {
    std::unique_ptr<JPH::TempAllocatorImpl> tempAllocator;
    std::unique_ptr<JPH::JobSystemSingleThreaded> jobSystem;
    BPLayerInterfaceImpl bpLayerInterface;
    ObjectVsBroadPhaseLayerFilterImpl objVsBpFilter;
    ObjectLayerPairFilterImpl objPairFilter;
    ClawContactListener contactListener;
    std::unique_ptr<JPH::PhysicsSystem> physics;

    JPH::BodyID gantryId;
    JPH::BodyID hubId;
    std::array<JPH::BodyID, 3> prongIds{};
    std::array<JPH::BodyID, RenderSnapshot::PLUSH_COUNT> plushIds{};
    std::vector<JPH::BodyID> staticIds;

    JPH::Ref<JPH::DistanceConstraint> cableConstraint;
    std::array<JPH::Ref<JPH::HingeConstraint>, 3> prongHinges{};

    // State machine & motion controls
    GamePhase phase = GamePhase::IDLE_OBSERVE;
    float phaseTimer = 0.0f;

    float gantryX = CabinetDims::HOME_X;
    float gantryZ = CabinetDims::HOME_Z;
    float gantryVx = 0.0f;
    float gantryVz = 0.0f;
    float joyX = 0.0f;
    float joyZ = 0.0f;
    bool hasDirectTarget = false;
    float directTargetX = CabinetDims::HOME_X;
    float directTargetZ = CabinetDims::HOME_Z;

    static constexpr float kMinCableLen = 0.08f;
    static constexpr float kMaxCableLen = 0.45f;
    static constexpr float kOpenAngleRad = 0.44f;    // ~25 deg open (~23.5cm tip diameter: crisp skill gradient!)
    static constexpr float kClosedAngleRad = -0.24f; // -13.8 deg firm grip closure

    float cableLength = kMinCableLen;
    float prongTargetAngle = kOpenAngleRad;
    bool touchedDuringDrop = false;
    bool stopDescentRequested = false;
    float dropPostTouchDelay = 0.0f;
    float activeGripTorqueNm = DEFAULT_PICKUP_TORQUE_NM;
    float carryTransitionProgress = 0.0f;

    int32_t totalAttempts = 0;
    int32_t totalWins = 0;
    int32_t lastWonPlush = -1;
    uint32_t pendingNewlyWonMask = 0u;
    std::array<int32_t, RenderSnapshot::PLUSH_COUNT> plushWins{};
    std::array<bool, RenderSnapshot::PLUSH_COUNT> plushInTray{};

    // Render interpolation buffers
    std::array<BodyPose, RenderSnapshot::BODY_COUNT> prevPoses{};
    std::array<BodyPose, RenderSnapshot::BODY_COUNT> currPoses{};
    std::array<JPH::Vec3, RenderSnapshot::PLUSH_COUNT> prevPlushVel{};
    std::array<Vec3f, RenderSnapshot::PLUSH_COUNT> plushAccel{};

    // Pending haptic impulses drained on each render update
    HapticEvents pendingHaptics{};

    JPH::BodyID trackedBodyId(int idx) const {
        if (idx == 0) return gantryId;
        if (idx == 1) return hubId;
        if (idx >= 2 && idx <= 4) return prongIds[idx - 2];
        return plushIds[idx - SnapshotLayout::FIXED_CLAW_BODY_COUNT];
    }

    uint32_t computePlayfieldMask() const {
        uint32_t mask = 0u;
        for (int i = 0; i < RenderSnapshot::PLUSH_COUNT; ++i) {
            if (!plushInTray[i]) mask |= (1u << i);
        }
        return mask;
    }

    int32_t countOnPlayfield() const {
        int32_t c = 0;
        for (int i = 0; i < RenderSnapshot::PLUSH_COUNT; ++i) {
            if (!plushInTray[i]) ++c;
        }
        return c;
    }

    void applyActiveProngTorque(float torqueNm) {
        activeGripTorqueNm = torqueNm;
        for (auto& hinge : prongHinges) {
            if (hinge) {
                hinge->GetMotorSettings().SetTorqueLimit(torqueNm);
            }
        }
    }

    void snapshotCurrentPoses(std::array<BodyPose, RenderSnapshot::BODY_COUNT>& dst) {
        const auto& bi = physics->GetBodyInterfaceNoLock();
        for (int i = 0; i < RenderSnapshot::BODY_COUNT; ++i) {
            const auto id = trackedBodyId(i);
            dst[i] = toBodyPose(bi.GetPosition(id), bi.GetRotation(id));
        }
    }

    void addStaticBox(
        float cx, float cy, float cz,
        float sx, float sy, float sz,
        MaterialKind mat
    ) {
        auto& bi = physics->GetBodyInterface();
        JPH::BodyCreationSettings bcs(
            makeBox(sx * 0.5f, sy * 0.5f, sz * 0.5f, mat),
            JPH::RVec3(cx, cy, cz),
            JPH::Quat::sIdentity(),
            JPH::EMotionType::Static,
            Layers::NON_MOVING
        );
        bcs.mFriction = 0.5f;
        bcs.mRestitution = 0.08f;
        JPH::BodyID id = bi.CreateAndAddBody(bcs, JPH::EActivation::DontActivate);
        staticIds.push_back(id);
    }

    void buildCabinetStatics() {
        const float wallT = 0.08f;
        const float minX = -CabinetDims::WIDTH * 0.5f; // -0.34
        const float maxX = +CabinetDims::WIDTH * 0.5f; // +0.34
        const float minZ = CabinetDims::MIN_Z;         // -0.91
        const float maxZ = CabinetDims::MAX_Z;         // -0.23
        const float floorY = CabinetDims::FLOOR_Y;     // -0.06
        const float trayY = CabinetDims::TRAY_Y;       // -0.56
        const float ceilY = CabinetDims::CEIL_Y;       // +0.62
        const float wallH = ceilY - trayY;
        const float wallMidY = 0.5f * (ceilY + trayY);
        const float midZ = 0.5f * (minZ + maxZ);

        // Outer containment walls (thick static boxes prevent any CCD tunneling)
        addStaticBox(minX - wallT * 0.5f, wallMidY, midZ, wallT, wallH, CabinetDims::DEPTH + 2.0f * wallT, MaterialKind::ACRYLIC);
        addStaticBox(maxX + wallT * 0.5f, wallMidY, midZ, wallT, wallH, CabinetDims::DEPTH + 2.0f * wallT, MaterialKind::ACRYLIC);
        addStaticBox(0.0f, wallMidY, minZ - wallT * 0.5f, CabinetDims::WIDTH + 2.0f * wallT, wallH, wallT, MaterialKind::ACRYLIC);
        addStaticBox(0.0f, wallMidY, maxZ + wallT * 0.5f, CabinetDims::WIDTH + 2.0f * wallT, wallH, wallT, MaterialKind::ACRYLIC);
        addStaticBox(0.0f, ceilY + wallT * 0.5f, midZ, CabinetDims::WIDTH + 2.0f * wallT, wallT, CabinetDims::DEPTH + 2.0f * wallT, MaterialKind::ACRYLIC);

        // Raised play stage floor built from 2 slabs leaving the front-left chute hole OPEN:
        // Chute hole footprint: x in [-0.34, -0.10], z in [-0.47, -0.23] (0.24m x 0.24m)
        const float slabT = 0.045f;
        const float rightW = maxX - CabinetDims::CHUTE_MAX_X;
        addStaticBox(
            CabinetDims::CHUTE_MAX_X + rightW * 0.5f,
            floorY - slabT * 0.5f,
            midZ,
            rightW,
            slabT,
            CabinetDims::DEPTH,
            MaterialKind::FLOOR_FELT
        );
        const float leftW = CabinetDims::CHUTE_MAX_X - minX;
        const float backD = CabinetDims::CHUTE_MIN_Z - minZ;
        addStaticBox(
            minX + leftW * 0.5f,
            floorY - slabT * 0.5f,
            minZ + backD * 0.5f,
            leftW,
            slabT,
            backD,
            MaterialKind::FLOOR_FELT
        );

        // Acrylic chute divider walls around the open prize chute hole (height 0.11m)
        const float divH = 0.11f;
        const float divT = 0.014f;
        const float chuteD = maxZ - CabinetDims::CHUTE_MIN_Z; // 0.24m
        addStaticBox(
            CabinetDims::CHUTE_MAX_X,
            floorY + divH * 0.5f,
            CabinetDims::CHUTE_MIN_Z + chuteD * 0.5f,
            divT,
            divH,
            chuteD,
            MaterialKind::ACRYLIC
        );
        addStaticBox(
            minX + leftW * 0.5f,
            floorY + divH * 0.5f,
            CabinetDims::CHUTE_MIN_Z,
            leftW,
            divH,
            divT,
            MaterialKind::ACRYLIC
        );

        // Lower prize collection tray floor below the chute hole
        addStaticBox(0.0f, trayY - slabT * 0.5f, midZ, CabinetDims::WIDTH, slabT, CabinetDims::DEPTH, MaterialKind::FLOOR_FELT);
    }

    void buildClawMechanism(float initialTorqueLimit) {
        auto& bi = physics->GetBodyInterface();

        // GroupFilterTable prevents Hub <-> Prong and Prong <-> Prong self-jamming
        JPH::Ref<JPH::GroupFilterTable> groupFilter = new JPH::GroupFilterTable(4);
        for (int i = 0; i < 4; ++i) {
            for (int j = i + 1; j < 4; ++j) {
                groupFilter->DisableCollision(i, j);
            }
        }

        // 1. Gantry carriage (Kinematic)
        const JPH::RVec3 gantryPos(gantryX, CabinetDims::RAIL_Y, gantryZ);
        JPH::BodyCreationSettings gantryBcs(
            makeBox(0.048f, 0.018f, 0.042f, MaterialKind::CLAW_METAL_SHAFT),
            gantryPos,
            JPH::Quat::sIdentity(),
            JPH::EMotionType::Kinematic,
            Layers::MOVING
        );
        gantryBcs.mCollisionGroup = JPH::CollisionGroup(groupFilter, 1, 0);
        gantryId = bi.CreateAndAddBody(gantryBcs, JPH::EActivation::Activate);

        // 2. Suspended Claw Hub (Dynamic + LinearCast CCD)
        const JPH::RVec3 hubPos(gantryX, CabinetDims::RAIL_Y - 0.022f - cableLength - 0.030f, gantryZ);
        JPH::CylinderShapeSettings hubShape(0.022f, 0.033f, 0.004f);
        hubShape.mUserData = static_cast<JPH::uint64>(MaterialKind::CLAW_METAL_SHAFT);
        JPH::BodyCreationSettings hubBcs(
            hubShape.Create().Get(),
            hubPos,
            JPH::Quat::sIdentity(),
            JPH::EMotionType::Dynamic,
            Layers::MOVING
        );
        hubBcs.mMotionQuality = JPH::EMotionQuality::LinearCast;
        hubBcs.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        hubBcs.mMassPropertiesOverride.mMass = 0.36f;
        hubBcs.mLinearDamping = 0.62f;
        hubBcs.mAngularDamping = 0.95f;
        hubBcs.mCollisionGroup = JPH::CollisionGroup(groupFilter, 1, 0);
        hubBcs.mAllowSleeping = false;
        hubId = bi.CreateAndAddBody(hubBcs, JPH::EActivation::Activate);

        // 3. Steel Winch Cable (DistanceConstraint allowing natural slack on impact!)
        JPH::DistanceConstraintSettings cableSettings;
        cableSettings.mSpace = JPH::EConstraintSpace::WorldSpace;
        cableSettings.mPoint1 = gantryPos + JPH::RVec3(0.0, -0.022, 0.0);
        cableSettings.mPoint2 = hubPos + JPH::RVec3(0.0, +0.030, 0.0);
        cableSettings.mMinDistance = 0.0f;
        cableSettings.mMaxDistance = cableLength;
        cableSettings.mLimitsSpringSettings.mMode = JPH::ESpringMode::FrequencyAndDamping;
        cableSettings.mLimitsSpringSettings.mFrequency = 18.0f;
        cableSettings.mLimitsSpringSettings.mDamping = 0.7f;

        JPH::Body* gantryBody = physics->GetBodyLockInterfaceNoLock().TryGetBody(gantryId);
        JPH::Body* hubBody = physics->GetBodyLockInterfaceNoLock().TryGetBody(hubId);
        cableConstraint = static_cast<JPH::DistanceConstraint*>(cableSettings.Create(*gantryBody, *hubBody));
        physics->AddConstraint(cableConstraint);

        // 4. Three Articulated Claw Prongs at 0°, 120°, 240° (0.75x miniature scale)
        const float prongAnglesDeg[3] = {0.0f, 120.0f, 240.0f};
        for (int i = 0; i < 3; ++i) {
            const float rad = prongAnglesDeg[i] * kDegToRad;
            const float ca = std::cos(rad);
            const float sa = std::sin(rad);

            const JPH::RVec3 pivotWorld = hubPos + JPH::RVec3(ca * 0.030f, -0.011f, sa * 0.030f);

            JPH::StaticCompoundShapeSettings prongCompound;
            const JPH::Quat rotUpper = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 32.0f * kDegToRad);
            prongCompound.AddShape(
                JPH::Vec3(0.027f, -0.042f, 0.0f),
                rotUpper,
                makeBox(0.0085f, 0.051f, 0.011f, MaterialKind::CLAW_METAL_SHAFT)
            );
            const JPH::Quat rotLower = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -24.0f * kDegToRad);
            prongCompound.AddShape(
                JPH::Vec3(0.042f, -0.121f, 0.0f),
                rotLower,
                makeBox(0.010f, 0.044f, 0.014f, MaterialKind::CLAW_RUBBER_TIP)
            );
            prongCompound.AddShape(
                JPH::Vec3(0.022f, -0.159f, 0.0f),
                JPH::Quat::sIdentity(),
                makeSphere(0.013f, MaterialKind::CLAW_RUBBER_TIP)
            );

            const JPH::Quat prongWorldRot = JPH::Quat::sRotation(JPH::Vec3::sAxisY(), -rad);

            JPH::BodyCreationSettings prongBcs(
                prongCompound.Create().Get(),
                pivotWorld,
                prongWorldRot,
                JPH::EMotionType::Dynamic,
                Layers::MOVING
            );
            prongBcs.mMotionQuality = JPH::EMotionQuality::LinearCast;
            prongBcs.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
            prongBcs.mMassPropertiesOverride.mMass = 0.055f;
            prongBcs.mLinearDamping = 0.25f;
            prongBcs.mAngularDamping = 0.45f;
            prongBcs.mCollisionGroup = JPH::CollisionGroup(groupFilter, 1, i + 1);
            prongBcs.mAllowSleeping = false;
            prongIds[i] = bi.CreateAndAddBody(prongBcs, JPH::EActivation::Activate);

            const JPH::Vec3 hingeAxis(-sa, 0.0f, ca);
            JPH::HingeConstraintSettings hingeSettings;
            hingeSettings.mSpace = JPH::EConstraintSpace::WorldSpace;
            hingeSettings.mPoint1 = pivotWorld;
            hingeSettings.mPoint2 = pivotWorld;
            hingeSettings.mHingeAxis1 = hingeAxis;
            hingeSettings.mHingeAxis2 = hingeAxis;
            hingeSettings.mNormalAxis1 = JPH::Vec3(ca, 0.0f, sa);
            hingeSettings.mNormalAxis2 = JPH::Vec3(ca, 0.0f, sa);
            hingeSettings.mLimitsMin = kClosedAngleRad;
            hingeSettings.mLimitsMax = kOpenAngleRad;
            hingeSettings.mMaxFrictionTorque = 0.015f;
            hingeSettings.mMotorSettings = JPH::MotorSettings(8.0f, 1.0f);
            hingeSettings.mMotorSettings.SetTorqueLimit(initialTorqueLimit);

            JPH::Body* prongBody = physics->GetBodyLockInterfaceNoLock().TryGetBody(prongIds[i]);
            auto* hinge = static_cast<JPH::HingeConstraint*>(hingeSettings.Create(*hubBody, *prongBody));
            hinge->SetMotorState(JPH::EMotorState::Position);
            hinge->SetTargetAngle(prongTargetAngle);
            prongHinges[i] = hinge;
            physics->AddConstraint(hinge);
        }
        activeGripTorqueNm = initialTorqueLimit;
    }

    JPH::RefConst<JPH::Shape> createPlushShape(PlushType type, float& outMass) {
        JPH::StaticCompoundShapeSettings comp;
        JPH::Vec3 comOffset = JPH::Vec3::sZero();

        switch (type) {
            case PlushType::MOCHI_CAT: {
                // Smooth oblate round ball + tiny cat ears (~14.0cm tall, 16.0cm wide)
                comp.AddShape(JPH::Vec3(0.0f, 0.0f, 0.0f), JPH::Quat::sIdentity(), buildEllipsoidHull(0.080f, 0.065f, 0.080f, MaterialKind::PLUSH_SMOOTH));
                comp.AddShape(JPH::Vec3(-0.037f, 0.056f, 0.010f), JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 18.0f * kDegToRad), makeCapsule(0.010f, 0.013f, MaterialKind::PLUSH_SMOOTH));
                comp.AddShape(JPH::Vec3(+0.037f, 0.056f, 0.010f), JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -18.0f * kDegToRad), makeCapsule(0.010f, 0.013f, MaterialKind::PLUSH_SMOOTH));
                comOffset = JPH::Vec3(0.0f, -0.015f, 0.0f);
                outMass = 0.24f;
                break;
            }
            case PlushType::LOP_BUNNY: {
                // Compact sitting velvet bunny (~12.7cm tall: clears 13.65cm claw cavity cleanly!)
                comp.AddShape(JPH::Vec3(0.0f, -0.018f, 0.0f), JPH::Quat::sIdentity(), buildEllipsoidHull(0.056f, 0.040f, 0.054f, MaterialKind::PLUSH_VELVET));
                comp.AddShape(JPH::Vec3(0.0f, +0.015f, 0.0f), JPH::Quat::sIdentity(), makeCapsule(0.007f, 0.024f, MaterialKind::PLUSH_VELVET));
                comp.AddShape(JPH::Vec3(0.0f, +0.036f, 0.0f), JPH::Quat::sIdentity(), makeSphere(0.033f, MaterialKind::PLUSH_VELVET));
                comp.AddShape(JPH::Vec3(-0.042f, +0.018f, -0.004f), JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 26.0f * kDegToRad), makeCapsule(0.028f, 0.015f, MaterialKind::PLUSH_VELVET));
                comp.AddShape(JPH::Vec3(+0.042f, +0.018f, -0.004f), JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -26.0f * kDegToRad), makeCapsule(0.028f, 0.015f, MaterialKind::PLUSH_VELVET));
                comOffset = JPH::Vec3(0.0f, -0.018f, 0.0f);
                outMass = 0.21f;
                break;
            }
            case PlushType::CHUBBY_BEAR: {
                // Sitting chubby bear (~13.0cm tall): sturdy wide torso + round head + 4 tucked limbs (heavy armpit grab)
                comp.AddShape(JPH::Vec3(0.0f, -0.018f, 0.0f), JPH::Quat::sIdentity(), buildEllipsoidHull(0.058f, 0.042f, 0.056f, MaterialKind::PLUSH_SOFT));
                comp.AddShape(JPH::Vec3(0.0f, +0.036f, 0.0f), JPH::Quat::sIdentity(), makeSphere(0.034f, MaterialKind::PLUSH_SOFT));
                comp.AddShape(JPH::Vec3(-0.055f, -0.002f, 0.012f), JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 52.0f * kDegToRad), makeCapsule(0.015f, 0.016f, MaterialKind::PLUSH_SOFT));
                comp.AddShape(JPH::Vec3(+0.055f, -0.002f, 0.012f), JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -52.0f * kDegToRad), makeCapsule(0.015f, 0.016f, MaterialKind::PLUSH_SOFT));
                comp.AddShape(JPH::Vec3(-0.029f, -0.044f, 0.025f), JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 70.0f * kDegToRad), makeCapsule(0.013f, 0.017f, MaterialKind::PLUSH_SOFT));
                comp.AddShape(JPH::Vec3(+0.029f, -0.044f, 0.025f), JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 70.0f * kDegToRad), makeCapsule(0.013f, 0.017f, MaterialKind::PLUSH_SOFT));
                comOffset = JPH::Vec3(0.0f, -0.015f, 0.0f);
                outMass = 0.27f;
                break;
            }
            case PlushType::FLAT_WHALE: {
                // Wide flat pancake cushion + rear tail fin (~5.6cm tall, 25.6cm wide: hardest boss pickup!)
                comp.AddShape(JPH::Vec3(0.0f, 0.0f, 0.0f), JPH::Quat::sIdentity(), buildEllipsoidHull(0.128f, 0.028f, 0.105f, MaterialKind::PLUSH_SMOOTH));
                comp.AddShape(JPH::Vec3(0.0f, 0.006f, -0.114f), JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 72.0f * kDegToRad), makeCapsule(0.026f, 0.014f, MaterialKind::PLUSH_SMOOTH));
                comOffset = JPH::Vec3(0.0f, -0.005f, 0.008f);
                outMass = 0.28f;
                break;
            }
            case PlushType::SHIBA_CAPSULE: {
                // Chubby sitting Shiba Inu loaf (~12.4cm head crown): plump torso + round head + curled tail + pointed ears
                comp.AddShape(JPH::Vec3(0.0f, -0.016f, 0.0f), JPH::Quat::sIdentity(), buildEllipsoidHull(0.055f, 0.040f, 0.058f, MaterialKind::PLUSH_SOFT));
                comp.AddShape(JPH::Vec3(0.0f, +0.032f, 0.010f), JPH::Quat::sIdentity(), makeSphere(0.033f, MaterialKind::PLUSH_SOFT));
                comp.AddShape(JPH::Vec3(0.0f, -0.015f, -0.054f), JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 35.0f * kDegToRad), makeCapsule(0.017f, 0.014f, MaterialKind::PLUSH_SOFT));
                comp.AddShape(JPH::Vec3(-0.022f, +0.060f, 0.006f), JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 14.0f * kDegToRad), makeCapsule(0.008f, 0.009f, MaterialKind::PLUSH_SOFT));
                comp.AddShape(JPH::Vec3(+0.022f, +0.060f, 0.006f), JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -14.0f * kDegToRad), makeCapsule(0.008f, 0.009f, MaterialKind::PLUSH_SOFT));
                comOffset = JPH::Vec3(0.0f, -0.014f, 0.0f);
                outMass = 0.24f;
                break;
            }
            case PlushType::OCTO_STAR: {
                // Soft plush domed head + 4 slick satin tentacle lobes (rewards centered dome capture, outer lobes slip)
                comp.AddShape(JPH::Vec3(0.0f, +0.014f, 0.0f), JPH::Quat::sIdentity(), buildEllipsoidHull(0.056f, 0.044f, 0.056f, MaterialKind::PLUSH_SOFT));
                const float tentAngles[4] = {45.0f, 135.0f, 225.0f, 315.0f};
                for (float deg : tentAngles) {
                    const float rad = deg * kDegToRad;
                    const float cx = std::cos(rad) * 0.046f;
                    const float cz = std::sin(rad) * 0.046f;
                    const JPH::Quat qY = JPH::Quat::sRotation(JPH::Vec3::sAxisY(), -rad);
                    const JPH::Quat qTilt = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 74.0f * kDegToRad);
                    comp.AddShape(JPH::Vec3(cx, -0.020f, cz), qY * qTilt, makeCapsule(0.018f, 0.015f, MaterialKind::PLUSH_SMOOTH));
                }
                comOffset = JPH::Vec3(0.0f, -0.014f, 0.0f);
                outMass = 0.25f;
                break;
            }
        }

        JPH::OffsetCenterOfMassShapeSettings comSettings(comOffset, comp.Create().Get());
        return comSettings.Create().Get();
    }

    JPH::RVec3 defaultPlushSpawnPos(int idx, std::mt19937& rng) {
        std::uniform_real_distribution<float> jitter(-0.010f, 0.010f);
        const float y = CabinetDims::FLOOR_Y + 0.10f;
        switch (idx) {
            case 0: return JPH::RVec3(+0.02f + jitter(rng), y,         -0.33f + jitter(rng)); // Mochi Cat: front-center near chute divider
            case 1: return JPH::RVec3(+0.07f + jitter(rng), y + 0.01f, -0.50f + jitter(rng)); // Lop Bunny: center-right mid (parallax peek!)
            case 2: return JPH::RVec3(-0.24f + jitter(rng), y + 0.01f, -0.54f + jitter(rng)); // Chubby Bear: rear-left behind chute wall
            case 3: return JPH::RVec3(+0.22f + jitter(rng), y - 0.02f, -0.52f + jitter(rng)); // Flat Whale: rear-right
            case 4: return JPH::RVec3(+0.22f + jitter(rng), y + 0.01f, -0.34f + jitter(rng)); // Shiba Capsule: front-right sitting dog
            default: return JPH::RVec3(-0.08f + jitter(rng), y + 0.01f, -0.53f + jitter(rng));// Octo Star: rear-center-left showcase
        }
    }

    void buildPlushies(uint32_t seed) {
        auto& bi = physics->GetBodyInterface();
        std::mt19937 rng(seed);
        std::uniform_real_distribution<float> yawDist(-0.5f, 0.5f);

        for (int i = 0; i < RenderSnapshot::PLUSH_COUNT; ++i) {
            float mass = 0.24f;
            auto shape = createPlushShape(static_cast<PlushType>(i), mass);
            JPH::BodyCreationSettings bcs(
                shape,
                defaultPlushSpawnPos(i, rng),
                JPH::Quat::sRotation(JPH::Vec3::sAxisY(), yawDist(rng)),
                JPH::EMotionType::Dynamic,
                Layers::MOVING
            );
            bcs.mMotionQuality = JPH::EMotionQuality::LinearCast;
            bcs.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
            bcs.mMassPropertiesOverride.mMass = mass;
            bcs.mLinearDamping = 0.35f;
            bcs.mAngularDamping = 0.50f;
            bcs.mFriction = 0.70f;
            bcs.mRestitution = 0.08f;
            plushIds[i] = bi.CreateAndAddBody(bcs, JPH::EActivation::Activate);
            prevPlushVel[i] = JPH::Vec3::sZero();
            plushInTray[i] = false;
        }
    }

    void respawnSinglePlush(int idx, std::mt19937& rng, float extraDropY) {
        auto& bi = physics->GetBodyInterface();
        std::uniform_real_distribution<float> yawDist(-0.5f, 0.5f);
        const JPH::RVec3 pos = defaultPlushSpawnPos(idx, rng) + JPH::RVec3(0.0, extraDropY, 0.0);
        bi.SetPositionAndRotation(
            plushIds[idx],
            pos,
            JPH::Quat::sRotation(JPH::Vec3::sAxisY(), yawDist(rng)),
            JPH::EActivation::Activate
        );
        bi.SetLinearAndAngularVelocity(plushIds[idx], JPH::Vec3::sZero(), JPH::Vec3::sZero());
        prevPlushVel[idx] = JPH::Vec3::sZero();
        plushInTray[idx] = false;
    }
};

ClawWorld::ClawWorld() : mImpl(std::make_unique<Impl>()) {}

ClawWorld::~ClawWorld() = default;

void ClawWorld::init(uint32_t seed) {
    ensureJoltInitialized();

    mImpl->tempAllocator = std::make_unique<JPH::TempAllocatorImpl>(4 * 1024 * 1024);
    // Inline single-threaded execution eliminates worker-thread futex wakeups (~2-3x faster for 11 bodies).
    mImpl->jobSystem = std::make_unique<JPH::JobSystemSingleThreaded>(256);

    mImpl->physics = std::make_unique<JPH::PhysicsSystem>();
    mImpl->physics->Init(
        256,   // max bodies
        0,     // num body mutexes (default)
        256,   // max body pairs
        1024,  // max contact constraints
        mImpl->bpLayerInterface,
        mImpl->objVsBpFilter,
        mImpl->objPairFilter
    );
    mImpl->physics->SetGravity(JPH::Vec3(0.0f, -9.81f, 0.0f));
    mImpl->physics->SetContactListener(&mImpl->contactListener);

    JPH::PhysicsSettings settings = mImpl->physics->GetPhysicsSettings();
    settings.mNumVelocitySteps = 14;
    settings.mNumPositionSteps = 6;
    settings.mPenetrationSlop = 0.004f; // Tight slop for crisp prong-to-plush contact
    mImpl->physics->SetPhysicsSettings(settings);

    mImpl->buildCabinetStatics();
    mImpl->buildClawMechanism(mPickupTorqueNm);
    mImpl->buildPlushies(seed);
    mImpl->physics->OptimizeBroadPhase();

    // Settle plushies gently for 0.6s so initial scene starts at natural rest
    for (int i = 0; i < 72; ++i) {
        mImpl->physics->Update(FIXED_DT, 1, mImpl->tempAllocator.get(), mImpl->jobSystem.get());
    }
    mImpl->snapshotCurrentPoses(mImpl->prevPoses);
    mImpl->currPoses = mImpl->prevPoses;
    mAccumulator = 0.0f;
}

void ClawWorld::resetAllPlushies(uint32_t seed) {
    std::mt19937 rng(seed);
    for (int i = 0; i < RenderSnapshot::PLUSH_COUNT; ++i) {
        mImpl->respawnSinglePlush(i, rng, 0.0f);
    }
    mImpl->lastWonPlush = -1;
}

int32_t ClawWorld::restockWonPlushies(uint32_t seed) {
    std::mt19937 rng(seed);
    int32_t restocked = 0;
    for (int i = 0; i < RenderSnapshot::PLUSH_COUNT; ++i) {
        if (mImpl->plushInTray[i]) {
            mImpl->respawnSinglePlush(i, rng, 0.10f);
            restocked++;
        }
    }
    return restocked;
}

void ClawWorld::setGripTorqueProfile(float pickupTorqueNm, float carryTorqueNm) {
    mPickupTorqueNm = std::clamp(pickupTorqueNm, MIN_TORQUE_NM, MAX_TORQUE_NM);
    mCarryTorqueNm = std::clamp(carryTorqueNm, MIN_TORQUE_NM, mPickupTorqueNm);
    if (mImpl->phase == GamePhase::RETURNING_TO_CHUTE) {
        mImpl->applyActiveProngTorque(mCarryTorqueNm);
    } else {
        mImpl->applyActiveProngTorque(mPickupTorqueNm);
    }
}

void ClawWorld::setGripTorqueLimit(float torqueNm) {
    const float clamped = std::clamp(torqueNm, MIN_TORQUE_NM, MAX_TORQUE_NM);
    const float ratio = mPickupTorqueNm > 1e-4f ? (mCarryTorqueNm / mPickupTorqueNm) : 0.53f;
    setGripTorqueProfile(clamped, clamped * std::clamp(ratio, 0.35f, 1.0f));
}

void ClawWorld::setAutoRestockMinPlayfieldCount(int32_t minCount) {
    mAutoRestockMinPlayfield = std::clamp(minCount, 0, RenderSnapshot::PLUSH_COUNT);
}

void ClawWorld::setJoystickInput(float moveX, float moveZ) {
    mImpl->hasDirectTarget = false;
    mImpl->joyX = std::clamp(moveX, -1.0f, 1.0f);
    mImpl->joyZ = std::clamp(moveZ, -1.0f, 1.0f);
}

void ClawWorld::setGantryTarget(float targetX, float targetZ) {
    mImpl->hasDirectTarget = true;
    mImpl->directTargetX = std::clamp(targetX, CabinetDims::GANTRY_MIN_X, CabinetDims::GANTRY_MAX_X);
    mImpl->directTargetZ = std::clamp(targetZ, CabinetDims::GANTRY_MIN_Z, CabinetDims::GANTRY_MAX_Z);
}

void ClawWorld::triggerDrop() {
    if (mImpl->phase == GamePhase::IDLE_OBSERVE || mImpl->phase == GamePhase::MOVING_GANTRY) {
        mImpl->phase = GamePhase::DROPPING_CLAW;
        mImpl->phaseTimer = 0.0f;
        mImpl->touchedDuringDrop = false;
        mImpl->stopDescentRequested = false;
        mImpl->dropPostTouchDelay = 0.0f;
        mImpl->carryTransitionProgress = 0.0f;
        mImpl->prongTargetAngle = Impl::kOpenAngleRad;
        mImpl->applyActiveProngTorque(mPickupTorqueNm);
        mImpl->totalAttempts++;
        mImpl->lastWonPlush = -1;
        mImpl->joyX = 0.0f;
        mImpl->joyZ = 0.0f;
        mImpl->hasDirectTarget = false;
    }
}

bool ClawWorld::triggerStopDescent() {
    // 80ms anti-bounce guard prevents an accidental double-tap on drop launch from clamping at rail height.
    if (mImpl->phase != GamePhase::DROPPING_CLAW || mImpl->phaseTimer < 0.08f || mImpl->stopDescentRequested) {
        return false;
    }
    mImpl->stopDescentRequested = true;
    auto& bi = mImpl->physics->GetBodyInterface();
    const auto gantryAttach = JPH::RVec3(mImpl->gantryX, CabinetDims::RAIL_Y - 0.022f, mImpl->gantryZ);
    const auto hubPos = bi.GetPosition(mImpl->hubId);
    const auto hubAttach = hubPos + JPH::RVec3(bi.GetRotation(mImpl->hubId) * JPH::Vec3(0.0f, 0.030f, 0.0f));
    const float actualCableSpan = static_cast<float>((hubAttach - gantryAttach).Length());

    mImpl->cableLength = std::clamp(actualCableSpan + 0.004f, Impl::kMinCableLen, Impl::kMaxCableLen);
    mImpl->phase = GamePhase::CLOSING_GRIP;
    mImpl->phaseTimer = 0.0f;
    mImpl->prongTargetAngle = Impl::kClosedAngleRad;
    mImpl->applyActiveProngTorque(mPickupTorqueNm);
    mImpl->pendingHaptics.gripClosedClick = true;
    mImpl->pendingHaptics.stopDescentTriggered = true;
    return true;
}

bool ClawWorld::isIdle() const {
    return mImpl->phase == GamePhase::IDLE_OBSERVE || mImpl->phase == GamePhase::MOVING_GANTRY;
}

GamePhase ClawWorld::getPhase() const {
    return mImpl->phase;
}

float ClawWorld::getCableLength() const {
    return mImpl->cableLength;
}

Vec3f ClawWorld::getPlushPosition(int32_t plushIndex) const {
    if (plushIndex < 0 || plushIndex >= RenderSnapshot::PLUSH_COUNT) return {};
    const auto p = mImpl->physics->GetBodyInterfaceNoLock().GetCenterOfMassPosition(mImpl->plushIds[plushIndex]);
    return {static_cast<float>(p.GetX()), static_cast<float>(p.GetY()), static_cast<float>(p.GetZ())};
}

bool ClawWorld::isPlushOnPlayfield(int32_t plushIndex) const {
    if (plushIndex < 0 || plushIndex >= RenderSnapshot::PLUSH_COUNT) return false;
    return !mImpl->plushInTray[plushIndex];
}

int32_t ClawWorld::remainingPlayfieldPlushCount() const {
    return mImpl->countOnPlayfield();
}

uint32_t ClawWorld::getPlayfieldPlushMask() const {
    return mImpl->computePlayfieldMask();
}

void ClawWorld::stepFixed() {
    const auto t0 = std::chrono::steady_clock::now();

    mImpl->prevPoses = mImpl->currPoses;
    mImpl->contactListener.clearStepFlags();

    auto& bi = mImpl->physics->GetBodyInterface();

    // 1. Update Gantry kinematics & gameplay state machine
    constexpr float kMaxGantrySpeed = 0.52f;
    constexpr float kGantryAccel = 3.2f;
    float desiredVx = 0.0f;
    float desiredVz = 0.0f;

    switch (mImpl->phase) {
        case GamePhase::IDLE_OBSERVE:
        case GamePhase::MOVING_GANTRY: {
            mImpl->prongTargetAngle = Impl::kOpenAngleRad;
            mImpl->applyActiveProngTorque(mPickupTorqueNm);
            mImpl->cableLength = std::max(Impl::kMinCableLen, mImpl->cableLength - 0.5f * FIXED_DT);

            if (mImpl->hasDirectTarget) {
                const float dx = mImpl->directTargetX - mImpl->gantryX;
                const float dz = mImpl->directTargetZ - mImpl->gantryZ;
                const float dist = std::hypot(dx, dz);
                if (dist > 0.008f) {
                    const float speed = std::min(kMaxGantrySpeed, dist * 4.5f);
                    desiredVx = (dx / dist) * speed;
                    desiredVz = (dz / dist) * speed;
                    mImpl->phase = GamePhase::MOVING_GANTRY;
                } else {
                    mImpl->hasDirectTarget = false;
                    mImpl->phase = GamePhase::IDLE_OBSERVE;
                }
            } else {
                const float jLen = std::hypot(mImpl->joyX, mImpl->joyZ);
                if (jLen > 0.08f) {
                    const float scale = std::min(1.0f, jLen) / jLen;
                    desiredVx = mImpl->joyX * scale * kMaxGantrySpeed;
                    desiredVz = mImpl->joyZ * scale * kMaxGantrySpeed;
                    mImpl->phase = GamePhase::MOVING_GANTRY;
                } else {
                    mImpl->phase = GamePhase::IDLE_OBSERVE;
                }
            }
            break;
        }
        case GamePhase::DROPPING_CLAW: {
            mImpl->phaseTimer += FIXED_DT;
            mImpl->prongTargetAngle = Impl::kOpenAngleRad;
            mImpl->applyActiveProngTorque(mPickupTorqueNm);

            const auto gantryAttach = JPH::RVec3(mImpl->gantryX, CabinetDims::RAIL_Y - 0.022f, mImpl->gantryZ);
            const auto hubPos = bi.GetPosition(mImpl->hubId);
            const auto hubAttach = hubPos + JPH::RVec3(bi.GetRotation(mImpl->hubId) * JPH::Vec3(0.0f, 0.030f, 0.0f));
            const float actualCableSpan = static_cast<float>((hubAttach - gantryAttach).Length());

            // Pay out winch cable only BEFORE contact slack is detected so tall lightweight plushies
            // (like Lop Bunny) are enveloped rather than toppled by +5cm of over-paid slack.
            if (!mImpl->touchedDuringDrop) {
                mImpl->cableLength = std::min(Impl::kMaxCableLen, mImpl->cableLength + 0.36f * FIXED_DT);
            }
            const float cableSlack = mImpl->cableLength - actualCableSpan;

            const bool reachedBottom = (mImpl->cableLength >= Impl::kMaxCableLen - 0.004f) ||
                                       (hubPos.GetY() <= CabinetDims::FLOOR_Y + 0.165f);
            if (!mImpl->touchedDuringDrop && cableSlack > 0.022f && mImpl->phaseTimer > 0.16f) {
                mImpl->touchedDuringDrop = true;
                // Immediately arrest payout with slight 5mm seat margin so prongs settle cleanly around target.
                mImpl->cableLength = std::clamp(actualCableSpan + 0.005f, Impl::kMinCableLen, Impl::kMaxCableLen);
            }
            if (mImpl->touchedDuringDrop) {
                mImpl->dropPostTouchDelay += FIXED_DT;
            }
            if (reachedBottom || mImpl->dropPostTouchDelay >= 0.065f || mImpl->phaseTimer >= 1.9f) {
                mImpl->cableLength = std::clamp(actualCableSpan + 0.006f, Impl::kMinCableLen, Impl::kMaxCableLen);
                mImpl->phase = GamePhase::CLOSING_GRIP;
                mImpl->phaseTimer = 0.0f;
                mImpl->prongTargetAngle = Impl::kClosedAngleRad;
                mImpl->pendingHaptics.gripClosedClick = true;
            }
            break;
        }
        case GamePhase::CLOSING_GRIP: {
            mImpl->phaseTimer += FIXED_DT;
            mImpl->prongTargetAngle = Impl::kClosedAngleRad;
            mImpl->applyActiveProngTorque(mPickupTorqueNm);
            if (mImpl->phaseTimer >= 0.55f) {
                mImpl->phase = GamePhase::LIFTING_CLAW;
                mImpl->phaseTimer = 0.0f;
                mImpl->carryTransitionProgress = 0.0f;
            }
            break;
        }
        case GamePhase::LIFTING_CLAW: {
            mImpl->phaseTimer += FIXED_DT;
            mImpl->prongTargetAngle = Impl::kClosedAngleRad;
            mImpl->cableLength = std::max(Impl::kMinCableLen, mImpl->cableLength - 0.30f * FIXED_DT);

            // Real arcade two-stage solenoid curve: full pickup torque breaks target off the pile,
            // then ramps smoothly to carry torque once lifted clear (near top rail), letting
            // off-center pinches naturally wobble/slip while centered or hooked grabs hold firm.
            const float nearTopFrac = std::clamp(
                (Impl::kMinCableLen + 0.11f - mImpl->cableLength) / 0.11f,
                0.0f,
                1.0f
            );
            mImpl->carryTransitionProgress = std::max(mImpl->carryTransitionProgress, nearTopFrac);
            const float curTorque = mPickupTorqueNm + (mCarryTorqueNm - mPickupTorqueNm) * mImpl->carryTransitionProgress;
            mImpl->applyActiveProngTorque(curTorque);

            if (mImpl->cableLength <= Impl::kMinCableLen + 0.002f && mImpl->phaseTimer >= 0.35f) {
                // Realistic top-stop rail bump: brief upward arrest impulse transfers into hub swing.
                bi.AddImpulse(mImpl->hubId, JPH::Vec3(0.0f, 0.038f, 0.0f));
                mImpl->phase = GamePhase::RETURNING_TO_CHUTE;
                mImpl->phaseTimer = 0.0f;
                mImpl->applyActiveProngTorque(mCarryTorqueNm);
            }
            break;
        }
        case GamePhase::RETURNING_TO_CHUTE: {
            mImpl->phaseTimer += FIXED_DT;
            mImpl->prongTargetAngle = Impl::kClosedAngleRad;
            mImpl->applyActiveProngTorque(mCarryTorqueNm);
            const float dx = CabinetDims::HOME_X - mImpl->gantryX;
            const float dz = CabinetDims::HOME_Z - mImpl->gantryZ;
            const float dist = std::hypot(dx, dz);
            if (dist > 0.012f && mImpl->phaseTimer < 3.2f) {
                const float speed = std::min(0.36f, dist * 3.5f);
                desiredVx = (dx / dist) * speed;
                desiredVz = (dz / dist) * speed;
            } else {
                mImpl->phase = GamePhase::RELEASING;
                mImpl->phaseTimer = 0.0f;
                mImpl->prongTargetAngle = Impl::kOpenAngleRad;
                mImpl->applyActiveProngTorque(mPickupTorqueNm);
                mImpl->pendingHaptics.gripReleasedClick = true;
            }
            break;
        }
        case GamePhase::RELEASING: {
            mImpl->phaseTimer += FIXED_DT;
            mImpl->prongTargetAngle = Impl::kOpenAngleRad;
            mImpl->applyActiveProngTorque(mPickupTorqueNm);
            if (mImpl->phaseTimer >= 0.90f) {
                mImpl->phase = GamePhase::RESULT_COOLDOWN;
                mImpl->phaseTimer = 0.0f;
            }
            break;
        }
        case GamePhase::RESULT_COOLDOWN: {
            mImpl->phaseTimer += FIXED_DT;
            mImpl->prongTargetAngle = Impl::kOpenAngleRad;
            if (mImpl->phaseTimer >= 0.85f) {
                // Keep won plushies in the lower prize tray across consecutive plays so players
                // can push/nudge remaining plushies over multiple turns; auto-restock only when
                // the playfield drops to or below mAutoRestockMinPlayfield.
                if (mAutoRestockMinPlayfield > 0 && mImpl->countOnPlayfield() <= mAutoRestockMinPlayfield) {
                    restockWonPlushies(static_cast<uint32_t>(mImpl->totalAttempts * 7919 + 42));
                }
                mImpl->phase = GamePhase::IDLE_OBSERVE;
                mImpl->phaseTimer = 0.0f;
            }
            break;
        }
    }

    // Smooth velocity ramp on gantry carriage (creates realistic cable pendulum inertia)
    const float maxDv = kGantryAccel * FIXED_DT;
    mImpl->gantryVx += std::clamp(desiredVx - mImpl->gantryVx, -maxDv, maxDv);
    mImpl->gantryVz += std::clamp(desiredVz - mImpl->gantryVz, -maxDv, maxDv);
    mImpl->gantryX = std::clamp(mImpl->gantryX + mImpl->gantryVx * FIXED_DT, CabinetDims::GANTRY_MIN_X, CabinetDims::GANTRY_MAX_X);
    mImpl->gantryZ = std::clamp(mImpl->gantryZ + mImpl->gantryVz * FIXED_DT, CabinetDims::GANTRY_MIN_Z, CabinetDims::GANTRY_MAX_Z);

    bi.MoveKinematic(
        mImpl->gantryId,
        JPH::RVec3(mImpl->gantryX, CabinetDims::RAIL_Y, mImpl->gantryZ),
        JPH::Quat::sIdentity(),
        FIXED_DT
    );

    mImpl->pendingHaptics.motorSpeedNorm = std::clamp(
        std::hypot(mImpl->gantryVx, mImpl->gantryVz) / kMaxGantrySpeed, 0.0f, 1.0f
    );

    // 2. Update winch cable length & prong hinge motor targets
    mImpl->cableConstraint->SetDistance(0.0f, mImpl->cableLength);
    for (int i = 0; i < 3; ++i) {
        mImpl->prongHinges[i]->SetTargetAngle(mImpl->prongTargetAngle);
        bi.ActivateBody(mImpl->prongIds[i]);
    }
    bi.ActivateBody(mImpl->hubId);

    // Subtle yaw anti-spin stabilization on Claw Hub (mimics braided steel cable torsional stiffness)
    const JPH::Vec3 hubAngVel = bi.GetAngularVelocity(mImpl->hubId);
    bi.AddTorque(mImpl->hubId, JPH::Vec3(0.0f, -0.05f * hubAngVel.GetY(), 0.0f));

    // 3. Step Jolt Physics 120Hz
    mImpl->physics->Update(FIXED_DT, 1, mImpl->tempAllocator.get(), mImpl->jobSystem.get());

    // 4. Process contact feedback & peak normal contact impulse
    if (mImpl->contactListener.clawHitPlush.load(std::memory_order_relaxed)) {
        mImpl->pendingHaptics.clawTouchedPlush = true;
    }
    if (mImpl->contactListener.clawHitFloor.load(std::memory_order_relaxed)) {
        mImpl->pendingHaptics.clawTouchedFloor = true;
    }
    if (mImpl->contactListener.clawHitAcrylic.load(std::memory_order_relaxed)) {
        mImpl->pendingHaptics.clawTouchedAcrylic = true;
    }
    mImpl->pendingHaptics.contactImpulseNorm = std::max(
        mImpl->pendingHaptics.contactImpulseNorm,
        mImpl->contactListener.maxContactImpulseNorm()
    );

    // 5. Check prize chute sensor (supports multi-win bitmask!) & physics health metrics
    for (int i = 0; i < RenderSnapshot::PLUSH_COUNT; ++i) {
        const JPH::BodyID pid = mImpl->plushIds[i];
        const JPH::RVec3 pos = bi.GetCenterOfMassPosition(pid);
        const JPH::Vec3 vel = bi.GetLinearVelocity(pid);

        const float px = static_cast<float>(pos.GetX());
        const float py = static_cast<float>(pos.GetY());
        const float pz = static_cast<float>(pos.GetZ());
        const float speed = vel.Length();

        if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz) || !std::isfinite(speed)) {
            mHealth.nanViolations++;
        } else {
            if (speed > mHealth.maxBodySpeed) mHealth.maxBodySpeed = speed;
            if (speed > 25.0f) mHealth.blowupViolations++;
            const float halfOuterW = CabinetDims::WIDTH * 0.5f + 0.08f;
            if (px < -halfOuterW || px > halfOuterW || pz < CabinetDims::MIN_Z - 0.08f || pz > CabinetDims::MAX_Z + 0.08f ||
                py < CabinetDims::TRAY_Y - 0.12f || py > CabinetDims::CEIL_Y + 0.12f) {
                mHealth.tunnelingViolations++;
            }
        }

        // Compute plush linear acceleration for Spring Bone secondary elasticity
        const JPH::Vec3 acc = (vel - mImpl->prevPlushVel[i]) / FIXED_DT;
        mImpl->plushAccel[i] = {acc.GetX(), acc.GetY(), acc.GetZ()};
        mImpl->prevPlushVel[i] = vel;

        // Genuine physical chute drop detection (edge-triggered by plushInTray[i] so multi-wins never overwrite!)
        const bool inChuteFootprint = (px <= CabinetDims::CHUTE_MAX_X + 0.02f) && (pz >= CabinetDims::CHUTE_MIN_Z - 0.02f);
        if (!mImpl->plushInTray[i] && inChuteFootprint && py < CabinetDims::FLOOR_Y - 0.08f) {
            mImpl->plushInTray[i] = true;
            mImpl->pendingNewlyWonMask |= (1u << i);
            mImpl->totalWins++;
            mImpl->plushWins[i]++;
            mImpl->lastWonPlush = i;
            mImpl->pendingHaptics.prizeWonChime = true;
        }
    }

    mImpl->snapshotCurrentPoses(mImpl->currPoses);

    const auto t1 = std::chrono::steady_clock::now();
    mHealth.totalStepTimeMicros += std::chrono::duration<double, std::micro>(t1 - t0).count();
    mHealth.totalSteps++;
}

void ClawWorld::fillInterpolatedSnapshot(float alpha, RenderSnapshot& outSnapshot) {
    const float a = std::clamp(alpha, 0.0f, 1.0f);
    for (int i = 0; i < RenderSnapshot::BODY_COUNT; ++i) {
        outSnapshot.poses[i] = lerpPose(mImpl->prevPoses[i], mImpl->currPoses[i], a);
    }
    outSnapshot.plushAccel = mImpl->plushAccel;
    outSnapshot.phase = mImpl->phase;
    outSnapshot.cableLength = mImpl->cableLength;
    outSnapshot.prongTargetAngleRad = mImpl->prongTargetAngle;
    outSnapshot.totalAttempts = mImpl->totalAttempts;
    outSnapshot.totalWins = mImpl->totalWins;
    outSnapshot.lastWonPlushIndex = mImpl->lastWonPlush;
    outSnapshot.newlyWonPlushMask = mImpl->pendingNewlyWonMask;
    outSnapshot.playfieldPlushMask = mImpl->computePlayfieldMask();
    outSnapshot.activeGripTorqueNorm = mPickupTorqueNm > 1e-4f
        ? std::clamp(mImpl->activeGripTorqueNm / mPickupTorqueNm, 0.0f, 1.0f)
        : 1.0f;
    outSnapshot.plushWins = mImpl->plushWins;
    outSnapshot.haptics = mImpl->pendingHaptics;

    // Drain one-shot events after handing them to the render/UI frame
    mImpl->pendingNewlyWonMask = 0u;
    mImpl->pendingHaptics.clawTouchedPlush = false;
    mImpl->pendingHaptics.clawTouchedFloor = false;
    mImpl->pendingHaptics.gripClosedClick = false;
    mImpl->pendingHaptics.gripReleasedClick = false;
    mImpl->pendingHaptics.prizeWonChime = false;
    mImpl->pendingHaptics.clawTouchedAcrylic = false;
    mImpl->pendingHaptics.stopDescentTriggered = false;
    mImpl->pendingHaptics.contactImpulseNorm = 0.0f;
}

void ClawWorld::update(float frameDtSeconds, RenderSnapshot& outSnapshot) {
    const float clampedDt = std::clamp(frameDtSeconds, 0.0f, 0.05f);
    mAccumulator += clampedDt;

    int substeps = 0;
    while (mAccumulator >= FIXED_DT && substeps < 6) {
        stepFixed();
        mAccumulator -= FIXED_DT;
        substeps++;
    }
    const float alpha = std::clamp(mAccumulator / FIXED_DT, 0.0f, 1.0f);
    fillInterpolatedSnapshot(alpha, outSnapshot);
}

} // namespace prizeclaw
