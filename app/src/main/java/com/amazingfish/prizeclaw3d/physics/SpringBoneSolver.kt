package com.amazingfish.prizeclaw3d.physics

/**
 * Lightweight secondary spring-bone oscillator driven by each plush rigid body's
 * real Jolt linear acceleration (creates floppy bunny ears, bouncy whale tail, squishy cat ears).
 */
class SpringBoneSolver(
    private val stiffness: Float = 110f,
    private val damping: Float = 9.0f,
    private val maxDeflectionDeg: Float = 28f
) {
    private val angleX = FloatArray(NativeClawPhysics.PLUSH_COUNT)
    private val angleZ = FloatArray(NativeClawPhysics.PLUSH_COUNT)
    private val velX = FloatArray(NativeClawPhysics.PLUSH_COUNT)
    private val velZ = FloatArray(NativeClawPhysics.PLUSH_COUNT)

    /**
     * Advances spring bones from the flat physics snapshot buffer (accel floats at indices 63..74).
     */
    fun stepFromSnapshot(snapshotBuffer: FloatArray, dtSeconds: Float) {
        val dt = dtSeconds.coerceIn(1e-4f, 0.033f)
        for (i in 0 until NativeClawPhysics.PLUSH_COUNT) {
            val base = 63 + i * 3
            val ax = snapshotBuffer[base].coerceIn(-30f, 30f)
            val ay = snapshotBuffer[base + 1].coerceIn(-30f, 30f)
            val az = snapshotBuffer[base + 2].coerceIn(-30f, 30f)

            // Inertial lag torque proportional to negative body acceleration
            val driveX = (-az * 1.15f + ay * 0.65f)
            val driveZ = (ax * 1.15f - ay * 0.45f)

            val accX = driveX * 65f - stiffness * angleX[i] - damping * velX[i]
            val accZ = driveZ * 65f - stiffness * angleZ[i] - damping * velZ[i]

            velX[i] += accX * dt
            velZ[i] += accZ * dt
            angleX[i] = (angleX[i] + velX[i] * dt).coerceIn(-maxDeflectionDeg, maxDeflectionDeg)
            angleZ[i] = (angleZ[i] + velZ[i] * dt).coerceIn(-maxDeflectionDeg, maxDeflectionDeg)
        }
    }

    fun deflectionXDeg(plushIndex: Int): Float = angleX[plushIndex]
    fun deflectionZDeg(plushIndex: Int): Float = angleZ[plushIndex]
}
