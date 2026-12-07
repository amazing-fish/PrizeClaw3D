package com.amazingfish.prizeclaw3d.math

import kotlin.math.acos
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Right-handed unit quaternion (x, y, z, w) for gyroscope orientation fusion and SLERP.
 */
data class Quat(val x: Float, val y: Float, val z: Float, val w: Float) {

    fun normalized(): Quat {
        val n = sqrt(x * x + y * y + z * z + w * w)
        return if (n > 1e-8f) Quat(x / n, y / n, z / n, w / n) else IDENTITY
    }

    fun conjugate(): Quat = Quat(-x, -y, -z, w)

    operator fun times(other: Quat): Quat = Quat(
        w * other.x + x * other.w + y * other.z - z * other.y,
        w * other.y - x * other.z + y * other.w + z * other.x,
        w * other.z + x * other.y - y * other.x + z * other.w,
        w * other.w - x * other.x - y * other.y - z * other.z
    )

    /**
     * Rotates vector v by unit quaternion q: v' = v + 2 * qv x (qv x v + w * v).
     */
    fun rotate(v: Vec3): Vec3 {
        val qx = x
        val qy = y
        val qz = z
        val tx = 2f * (qy * v.z - qz * v.y)
        val ty = 2f * (qz * v.x - qx * v.z)
        val tz = 2f * (qx * v.y - qy * v.x)
        return Vec3(
            v.x + w * tx + (qy * tz - qz * ty),
            v.y + w * ty + (qz * tx - qx * tz),
            v.z + w * tz + (qx * ty - qy * tx)
        )
    }

    /**
     * Shortest-arc angular distance in radians between two unit quaternions.
     */
    fun angularDistanceRad(other: Quat): Float {
        val dot = kotlin.math.abs(x * other.x + y * other.y + z * other.z + w * other.w)
            .coerceIn(0f, 1f)
        return 2f * acos(dot)
    }

    companion object {
        val IDENTITY = Quat(0f, 0f, 0f, 1f)

        fun fromAxisAngle(axis: Vec3, angleRad: Float): Quat {
            val u = axis.normalized()
            val half = angleRad * 0.5f
            val s = sin(half)
            return Quat(u.x * s, u.y * s, u.z * s, cos(half)).normalized()
        }

        /**
         * Exact SO(3) exponential map from a rotation vector (axis * angleRad).
         * Uses a Taylor expansion for tiny angles (< 1e-4 rad) so 200Hz+ gyroscope
         * midpoint integration remains numerically exact without 0/0 instability.
         */
        fun fromRotationVector(rotVec: Vec3): Quat {
            val thetaSq = rotVec.lengthSquared()
            return if (thetaSq < 1e-8f) {
                // sin(theta/2)/theta ≈ 0.5 - theta^2 / 48, cos(theta/2) ≈ 1 - theta^2 / 8
                val scale = 0.5f - thetaSq * (1f / 48f)
                val w = 1f - thetaSq * 0.125f
                Quat(rotVec.x * scale, rotVec.y * scale, rotVec.z * scale, w).normalized()
            } else {
                val theta = sqrt(thetaSq)
                val half = theta * 0.5f
                val scale = sin(half) / theta
                Quat(rotVec.x * scale, rotVec.y * scale, rotVec.z * scale, cos(half)).normalized()
            }
        }

        fun slerp(a: Quat, b: Quat, t: Float): Quat {
            val u = t.coerceIn(0f, 1f)
            var bx = b.x
            var by = b.y
            var bz = b.z
            var bw = b.w
            var cosTheta = a.x * bx + a.y * by + a.z * bz + a.w * bw
            if (cosTheta < 0f) {
                cosTheta = -cosTheta
                bx = -bx
                by = -by
                bz = -bz
                bw = -bw
            }
            if (cosTheta > 0.9995f) {
                return Quat(
                    a.x + (bx - a.x) * u,
                    a.y + (by - a.y) * u,
                    a.z + (bz - a.z) * u,
                    a.w + (bw - a.w) * u
                ).normalized()
            }
            val theta = acos(cosTheta.coerceIn(-1f, 1f))
            val sinTheta = sin(theta)
            val w0 = sin((1f - u) * theta) / sinTheta
            val w1 = sin(u * theta) / sinTheta
            return Quat(
                w0 * a.x + w1 * bx,
                w0 * a.y + w1 * by,
                w0 * a.z + w1 * bz,
                w0 * a.w + w1 * bw
            ).normalized()
        }
    }
}
