package com.amazingfish.prizeclaw3d.math

import kotlin.math.sqrt

/**
 * Lightweight right-handed 3D vector (single precision, SI meters).
 * Convention: +X right, +Y up, +Z out of screen toward viewer.
 */
data class Vec3(val x: Float, val y: Float, val z: Float) {

    operator fun plus(other: Vec3): Vec3 = Vec3(x + other.x, y + other.y, z + other.z)

    operator fun minus(other: Vec3): Vec3 = Vec3(x - other.x, y - other.y, z - other.z)

    operator fun times(scalar: Float): Vec3 = Vec3(x * scalar, y * scalar, z * scalar)

    operator fun div(scalar: Float): Vec3 = Vec3(x / scalar, y / scalar, z / scalar)

    operator fun unaryMinus(): Vec3 = Vec3(-x, -y, -z)

    fun dot(other: Vec3): Float = x * other.x + y * other.y + z * other.z

    fun cross(other: Vec3): Vec3 = Vec3(
        y * other.z - z * other.y,
        z * other.x - x * other.z,
        x * other.y - y * other.x
    )

    fun lengthSquared(): Float = x * x + y * y + z * z

    fun length(): Float = sqrt(lengthSquared())

    fun normalized(): Vec3 {
        val len = length()
        return if (len > 1e-8f) this / len else ZERO
    }

    fun distanceTo(other: Vec3): Float = (this - other).length()

    fun toVec3d(): Vec3d = Vec3d(x.toDouble(), y.toDouble(), z.toDouble())

    companion object {
        val ZERO = Vec3(0f, 0f, 0f)
        val UNIT_X = Vec3(1f, 0f, 0f)
        val UNIT_Y = Vec3(0f, 1f, 0f)
        val UNIT_Z = Vec3(0f, 0f, 1f)

        fun lerp(a: Vec3, b: Vec3, t: Float): Vec3 {
            val u = t.coerceIn(0f, 1f)
            return Vec3(
                a.x + (b.x - a.x) * u,
                a.y + (b.y - a.y) * u,
                a.z + (b.z - a.z) * u
            )
        }
    }
}

/**
 * Double-precision 3D vector for exact optical projection matrix derivation.
 */
data class Vec3d(val x: Double, val y: Double, val z: Double) {

    operator fun plus(other: Vec3d): Vec3d = Vec3d(x + other.x, y + other.y, z + other.z)

    operator fun minus(other: Vec3d): Vec3d = Vec3d(x - other.x, y - other.y, z - other.z)

    operator fun times(scalar: Double): Vec3d = Vec3d(x * scalar, y * scalar, z * scalar)

    operator fun div(scalar: Double): Vec3d = Vec3d(x / scalar, y / scalar, z / scalar)

    fun dot(other: Vec3d): Double = x * other.x + y * other.y + z * other.z

    fun cross(other: Vec3d): Vec3d = Vec3d(
        y * other.z - z * other.y,
        z * other.x - x * other.z,
        x * other.y - y * other.x
    )

    fun length(): Double = sqrt(x * x + y * y + z * z)

    fun normalized(): Vec3d {
        val len = length()
        require(len > 1e-12) { "Cannot normalize near-zero vector: $this" }
        return this / len
    }

    fun toVec3(): Vec3 = Vec3(x.toFloat(), y.toFloat(), z.toFloat())
}
