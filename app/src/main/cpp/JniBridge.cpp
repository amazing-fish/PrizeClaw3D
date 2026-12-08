#include "ClawWorld.h"

#include <jni.h>
#include <cstdint>

using namespace prizeclaw;

namespace {
static_assert(SnapshotLayout::LAYOUT_VERSION == 2, "Expected JniBridge v2 snapshot layout");
static_assert(SnapshotLayout::BODY_COUNT == 11, "5 claw bodies + 6 plush bodies");
static_assert(SnapshotLayout::POSES_OFFSET == 0);
static_assert(SnapshotLayout::ACCEL_OFFSET == 77);
static_assert(SnapshotLayout::META_OFFSET == 95);
static_assert(SnapshotLayout::PLUSH_WINS_OFFSET == 106);
static_assert(SnapshotLayout::OUTPUT_FLOAT_COUNT == 112);
} // namespace

extern "C" {

JNIEXPORT jlong JNICALL
Java_com_amazingfish_prizeclaw3d_physics_NativeClawPhysics_nativeCreate(
    JNIEnv*, jobject, jint seed
) {
    auto* world = new ClawWorld();
    world->init(static_cast<uint32_t>(seed));
    return reinterpret_cast<jlong>(world);
}

JNIEXPORT void JNICALL
Java_com_amazingfish_prizeclaw3d_physics_NativeClawPhysics_nativeDestroy(
    JNIEnv*, jobject, jlong handle
) {
    auto* world = reinterpret_cast<ClawWorld*>(handle);
    delete world;
}

JNIEXPORT void JNICALL
Java_com_amazingfish_prizeclaw3d_physics_NativeClawPhysics_nativeSetJoystick(
    JNIEnv*, jobject, jlong handle, jfloat moveX, jfloat moveZ
) {
    if (auto* world = reinterpret_cast<ClawWorld*>(handle)) {
        world->setJoystickInput(moveX, moveZ);
    }
}

JNIEXPORT void JNICALL
Java_com_amazingfish_prizeclaw3d_physics_NativeClawPhysics_nativeTriggerDrop(
    JNIEnv*, jobject, jlong handle
) {
    if (auto* world = reinterpret_cast<ClawWorld*>(handle)) {
        world->triggerDrop();
    }
}

JNIEXPORT jboolean JNICALL
Java_com_amazingfish_prizeclaw3d_physics_NativeClawPhysics_nativeTriggerStopDescent(
    JNIEnv*, jobject, jlong handle
) {
    if (auto* world = reinterpret_cast<ClawWorld*>(handle)) {
        return world->triggerStopDescent() ? JNI_TRUE : JNI_FALSE;
    }
    return JNI_FALSE;
}

JNIEXPORT void JNICALL
Java_com_amazingfish_prizeclaw3d_physics_NativeClawPhysics_nativeResetPlushies(
    JNIEnv*, jobject, jlong handle, jint seed
) {
    if (auto* world = reinterpret_cast<ClawWorld*>(handle)) {
        world->resetAllPlushies(static_cast<uint32_t>(seed));
    }
}

JNIEXPORT jint JNICALL
Java_com_amazingfish_prizeclaw3d_physics_NativeClawPhysics_nativeRestockWonPlushies(
    JNIEnv*, jobject, jlong handle, jint seed
) {
    if (auto* world = reinterpret_cast<ClawWorld*>(handle)) {
        return static_cast<jint>(world->restockWonPlushies(static_cast<uint32_t>(seed)));
    }
    return 0;
}

JNIEXPORT void JNICALL
Java_com_amazingfish_prizeclaw3d_physics_NativeClawPhysics_nativeStep(
    JNIEnv* env, jobject, jlong handle, jfloat dtSeconds, jfloatArray outBuffer
) {
    auto* world = reinterpret_cast<ClawWorld*>(handle);
    if (!world || !outBuffer) return;
    if (env->GetArrayLength(outBuffer) < SnapshotLayout::OUTPUT_FLOAT_COUNT) return;

    RenderSnapshot snap;
    world->update(dtSeconds, snap);

    float flat[SnapshotLayout::OUTPUT_FLOAT_COUNT]{};
    int idx = SnapshotLayout::POSES_OFFSET;
    for (int i = 0; i < RenderSnapshot::BODY_COUNT; ++i) {
        const auto& p = snap.poses[i];
        flat[idx++] = p.px;
        flat[idx++] = p.py;
        flat[idx++] = p.pz;
        flat[idx++] = p.qx;
        flat[idx++] = p.qy;
        flat[idx++] = p.qz;
        flat[idx++] = p.qw;
    }
    idx = SnapshotLayout::ACCEL_OFFSET;
    for (int i = 0; i < RenderSnapshot::PLUSH_COUNT; ++i) {
        const auto& a = snap.plushAccel[i];
        flat[idx++] = a.x;
        flat[idx++] = a.y;
        flat[idx++] = a.z;
    }
    flat[SnapshotLayout::IDX_PHASE] = static_cast<float>(static_cast<int32_t>(snap.phase));
    flat[SnapshotLayout::IDX_CABLE_LENGTH] = snap.cableLength;
    flat[SnapshotLayout::IDX_TOTAL_ATTEMPTS] = static_cast<float>(snap.totalAttempts);
    flat[SnapshotLayout::IDX_TOTAL_WINS] = static_cast<float>(snap.totalWins);
    flat[SnapshotLayout::IDX_LAST_WON_PLUSH] = static_cast<float>(snap.lastWonPlushIndex);

    int32_t hapticBits = 0;
    if (snap.haptics.clawTouchedPlush) hapticBits |= (1 << 0);
    if (snap.haptics.clawTouchedFloor) hapticBits |= (1 << 1);
    if (snap.haptics.gripClosedClick) hapticBits |= (1 << 2);
    if (snap.haptics.gripReleasedClick) hapticBits |= (1 << 3);
    if (snap.haptics.prizeWonChime) hapticBits |= (1 << 4);
    if (snap.haptics.clawTouchedAcrylic) hapticBits |= (1 << 5);
    if (snap.haptics.stopDescentTriggered) hapticBits |= (1 << 6);
    flat[SnapshotLayout::IDX_HAPTIC_BITS] = static_cast<float>(hapticBits);
    flat[SnapshotLayout::IDX_MOTOR_SPEED_NORM] = snap.haptics.motorSpeedNorm;
    flat[SnapshotLayout::IDX_CONTACT_IMPULSE_NORM] = snap.haptics.contactImpulseNorm;
    flat[SnapshotLayout::IDX_NEWLY_WON_MASK] = static_cast<float>(snap.newlyWonPlushMask);
    flat[SnapshotLayout::IDX_PLAYFIELD_MASK] = static_cast<float>(snap.playfieldPlushMask);
    flat[SnapshotLayout::IDX_GRIP_TORQUE_NORM] = snap.activeGripTorqueNorm;

    for (int i = 0; i < RenderSnapshot::PLUSH_COUNT; ++i) {
        flat[SnapshotLayout::PLUSH_WINS_OFFSET + i] = static_cast<float>(snap.plushWins[i]);
    }

    env->SetFloatArrayRegion(outBuffer, 0, SnapshotLayout::OUTPUT_FLOAT_COUNT, flat);
}

} // extern "C"
