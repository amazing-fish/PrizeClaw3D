#include "ClawWorld.h"

#include <jni.h>
#include <cstdint>

using namespace prizeclaw;

namespace {
// Flat buffer layout returned to Kotlin (zero heap allocation per frame):
// [0..62]  : 9 body poses x 7 floats (px, py, pz, qx, qy, qz, qw)
// [63..74] : 4 plush linear accelerations x 3 floats (ax, ay, az) for Spring Bones
// [75]     : GamePhase enum int as float
// [76]     : cableLength
// [77]     : totalAttempts
// [78]     : totalWins
// [79]     : lastWonPlushIndex
// [80]     : haptic bitmask (bit0: plushTouch, bit1: floorTouch, bit2: gripClose, bit3: gripRelease, bit4: win)
// [81]     : motorSpeedNorm [0..1]
// [82..85] : per-plush win counts [0..3]
constexpr int kOutputFloatCount = 86;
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

JNIEXPORT void JNICALL
Java_com_amazingfish_prizeclaw3d_physics_NativeClawPhysics_nativeResetPlushies(
    JNIEnv*, jobject, jlong handle, jint seed
) {
    if (auto* world = reinterpret_cast<ClawWorld*>(handle)) {
        world->resetAllPlushies(static_cast<uint32_t>(seed));
    }
}

JNIEXPORT void JNICALL
Java_com_amazingfish_prizeclaw3d_physics_NativeClawPhysics_nativeStep(
    JNIEnv* env, jobject, jlong handle, jfloat dtSeconds, jfloatArray outBuffer
) {
    auto* world = reinterpret_cast<ClawWorld*>(handle);
    if (!world || !outBuffer) return;

    RenderSnapshot snap;
    world->update(dtSeconds, snap);

    float flat[kOutputFloatCount]{};
    int idx = 0;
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
    for (int i = 0; i < RenderSnapshot::PLUSH_COUNT; ++i) {
        const auto& a = snap.plushAccel[i];
        flat[idx++] = a.x;
        flat[idx++] = a.y;
        flat[idx++] = a.z;
    }
    flat[75] = static_cast<float>(static_cast<int32_t>(snap.phase));
    flat[76] = snap.cableLength;
    flat[77] = static_cast<float>(snap.totalAttempts);
    flat[78] = static_cast<float>(snap.totalWins);
    flat[79] = static_cast<float>(snap.lastWonPlushIndex);

    int32_t hapticBits = 0;
    if (snap.haptics.clawTouchedPlush) hapticBits |= (1 << 0);
    if (snap.haptics.clawTouchedFloor) hapticBits |= (1 << 1);
    if (snap.haptics.gripClosedClick) hapticBits |= (1 << 2);
    if (snap.haptics.gripReleasedClick) hapticBits |= (1 << 3);
    if (snap.haptics.prizeWonChime) hapticBits |= (1 << 4);
    flat[80] = static_cast<float>(hapticBits);
    flat[81] = snap.haptics.motorSpeedNorm;
    for (int i = 0; i < RenderSnapshot::PLUSH_COUNT; ++i) {
        flat[82 + i] = static_cast<float>(snap.plushWins[i]);
    }

    env->SetFloatArrayRegion(outBuffer, 0, kOutputFloatCount, flat);
}

} // extern "C"
