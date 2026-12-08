package com.amazingfish.prizeclaw3d.render

import com.google.android.filament.Box
import com.google.android.filament.Engine
import com.google.android.filament.IndexBuffer
import com.google.android.filament.MathUtils
import com.google.android.filament.VertexBuffer
import java.nio.ByteBuffer
import java.nio.ByteOrder
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Procedural indexed mesh generator for Google Filament (Position + Packed Quaternion Tangents + UV0).
 * Generates watertight boxes, inward-facing optical test rooms, spheres, and cylinders.
 */
object MeshBuilder {

    data class FilamentMesh(
        val vertexBuffer: VertexBuffer,
        val indexBuffer: IndexBuffer,
        val indexCount: Int,
        val boundingBox: Box
    ) {
        fun destroy(engine: Engine) {
            engine.destroyVertexBuffer(vertexBuffer)
            engine.destroyIndexBuffer(indexBuffer)
        }
    }

    private class BuilderData {
        val positions = ArrayList<Float>()
        val tangents = ArrayList<Float>()
        val uvs = ArrayList<Float>()
        val indices = ArrayList<Short>()
        private val tmpQuat = FloatArray(4)

        var minX = Float.POSITIVE_INFINITY
        var minY = Float.POSITIVE_INFINITY
        var minZ = Float.POSITIVE_INFINITY
        var maxX = Float.NEGATIVE_INFINITY
        var maxY = Float.NEGATIVE_INFINITY
        var maxZ = Float.NEGATIVE_INFINITY

        fun addVertex(
            px: Float, py: Float, pz: Float,
            nx: Float, ny: Float, nz: Float,
            u: Float, v: Float
        ): Short {
            val idx = (positions.size / 3).toShort()
            positions.add(px); positions.add(py); positions.add(pz)
            uvs.add(u); uvs.add(v)

            minX = min(minX, px); minY = min(minY, py); minZ = min(minZ, pz)
            maxX = max(maxX, px); maxY = max(maxY, py); maxZ = max(maxZ, pz)

            // Build orthonormal (T, B, N) frame for Filament quaternion tangent packing.
            val nLen = sqrt(nx * nx + ny * ny + nz * nz).coerceAtLeast(1e-6f)
            val nnx = nx / nLen
            val nny = ny / nLen
            val nnz = nz / nLen

            val upX: Float
            val upY: Float
            val upZ: Float
            if (abs(nny) < 0.95f) {
                upX = 0f; upY = 1f; upZ = 0f
            } else {
                upX = 1f; upY = 0f; upZ = 0f
            }

            // T = normalize(up x N)
            var tx = upY * nnz - upZ * nny
            var ty = upZ * nnx - upX * nnz
            var tz = upX * nny - upY * nnx
            val tLen = sqrt(tx * tx + ty * ty + tz * tz).coerceAtLeast(1e-6f)
            tx /= tLen; ty /= tLen; tz /= tLen

            // B = N x T
            val bx = nny * tz - nnz * ty
            val by = nnz * tx - nnx * tz
            val bz = nnx * ty - nny * tx

            MathUtils.packTangentFrame(tx, ty, tz, bx, by, bz, nnx, nny, nnz, tmpQuat, 0)
            tangents.add(tmpQuat[0])
            tangents.add(tmpQuat[1])
            tangents.add(tmpQuat[2])
            tangents.add(tmpQuat[3])
            return idx
        }

        fun addQuad(
            x0: Float, y0: Float, z0: Float,
            x1: Float, y1: Float, z1: Float,
            x2: Float, y2: Float, z2: Float,
            x3: Float, y3: Float, z3: Float,
            nx: Float, ny: Float, nz: Float
        ) {
            val i0 = addVertex(x0, y0, z0, nx, ny, nz, 0f, 0f)
            val i1 = addVertex(x1, y1, z1, nx, ny, nz, 1f, 0f)
            val i2 = addVertex(x2, y2, z2, nx, ny, nz, 1f, 1f)
            val i3 = addVertex(x3, y3, z3, nx, ny, nz, 0f, 1f)
            indices.add(i0); indices.add(i1); indices.add(i2)
            indices.add(i0); indices.add(i2); indices.add(i3)
        }

        fun build(engine: Engine): FilamentMesh {
            val vertexCount = positions.size / 3
            val posBuf = ByteBuffer.allocateDirect(positions.size * 4).order(ByteOrder.nativeOrder())
            for (f in positions) posBuf.putFloat(f)
            posBuf.flip()

            val tanBuf = ByteBuffer.allocateDirect(tangents.size * 4).order(ByteOrder.nativeOrder())
            for (f in tangents) tanBuf.putFloat(f)
            tanBuf.flip()

            val uvBuf = ByteBuffer.allocateDirect(uvs.size * 4).order(ByteOrder.nativeOrder())
            for (f in uvs) uvBuf.putFloat(f)
            uvBuf.flip()

            val idxBuf = ByteBuffer.allocateDirect(indices.size * 2).order(ByteOrder.nativeOrder())
            for (s in indices) idxBuf.putShort(s)
            idxBuf.flip()

            val vb = VertexBuffer.Builder()
                .vertexCount(vertexCount)
                .bufferCount(3)
                .attribute(VertexBuffer.VertexAttribute.POSITION, 0, VertexBuffer.AttributeType.FLOAT3, 0, 12)
                .attribute(VertexBuffer.VertexAttribute.TANGENTS, 1, VertexBuffer.AttributeType.FLOAT4, 0, 16)
                .attribute(VertexBuffer.VertexAttribute.UV0, 2, VertexBuffer.AttributeType.FLOAT2, 0, 8)
                .build(engine)

            vb.setBufferAt(engine, 0, posBuf)
            vb.setBufferAt(engine, 1, tanBuf)
            vb.setBufferAt(engine, 2, uvBuf)

            val ib = IndexBuffer.Builder()
                .indexCount(indices.size)
                .bufferType(IndexBuffer.Builder.IndexType.USHORT)
                .build(engine)
            ib.setBuffer(engine, idxBuf)

            val cx = (minX + maxX) * 0.5f
            val cy = (minY + maxY) * 0.5f
            val cz = (minZ + maxZ) * 0.5f
            val hx = ((maxX - minX) * 0.5f).coerceAtLeast(1e-3f)
            val hy = ((maxY - minY) * 0.5f).coerceAtLeast(1e-3f)
            val hz = ((maxZ - minZ) * 0.5f).coerceAtLeast(1e-3f)

            return FilamentMesh(
                vertexBuffer = vb,
                indexBuffer = ib,
                indexCount = indices.size,
                boundingBox = Box(cx, cy, cz, hx, hy, hz)
            )
        }
    }

    /**
     * Outward-facing solid box centered at origin with dimensions (sx, sy, sz).
     */
    fun createBox(engine: Engine, sx: Float, sy: Float, sz: Float): FilamentMesh {
        val hx = sx * 0.5f
        val hy = sy * 0.5f
        val hz = sz * 0.5f
        val b = BuilderData()
        // +Z front
        b.addQuad(-hx, -hy, hz, hx, -hy, hz, hx, hy, hz, -hx, hy, hz, 0f, 0f, 1f)
        // -Z back
        b.addQuad(hx, -hy, -hz, -hx, -hy, -hz, -hx, hy, -hz, hx, hy, -hz, 0f, 0f, -1f)
        // +X right
        b.addQuad(hx, -hy, hz, hx, -hy, -hz, hx, hy, -hz, hx, hy, hz, 1f, 0f, 0f)
        // -X left
        b.addQuad(-hx, -hy, -hz, -hx, -hy, hz, -hx, hy, hz, -hx, hy, -hz, -1f, 0f, 0f)
        // +Y top
        b.addQuad(-hx, hy, hz, hx, hy, hz, hx, hy, -hz, -hx, hy, -hz, 0f, 1f, 0f)
        // -Y bottom
        b.addQuad(-hx, -hy, -hz, hx, -hy, -hz, hx, -hy, hz, -hx, -hy, hz, 0f, -1f, 0f)
        return b.build(engine)
    }

    /**
     * Inward-facing 5-wall open diorama box extending behind the z = 0 screen plane
     * from z = 0 to z = -depth, matching exact screen aperture width x height.
     */
    fun createInteriorTunnelBox(
        engine: Engine,
        width: Float,
        height: Float,
        depth: Float
    ): FilamentMesh {
        val hw = width * 0.5f
        val hh = height * 0.5f
        val zFront = 0f
        val zBack = -depth
        val b = BuilderData()

        // Back wall at z = -depth, normal +Z (facing viewer)
        b.addQuad(-hw, -hh, zBack, hw, -hh, zBack, hw, hh, zBack, -hw, hh, zBack, 0f, 0f, 1f)
        // Floor at y = -hh, normal +Y (facing up)
        b.addQuad(-hw, -hh, zFront, hw, -hh, zFront, hw, -hh, zBack, -hw, -hh, zBack, 0f, 1f, 0f)
        // Ceiling at y = +hh, normal -Y (facing down)
        b.addQuad(-hw, hh, zBack, hw, hh, zBack, hw, hh, zFront, -hw, hh, zFront, 0f, -1f, 0f)
        // Left wall at x = -hw, normal +X (facing right)
        b.addQuad(-hw, -hh, zFront, -hw, -hh, zBack, -hw, hh, zBack, -hw, hh, zFront, 1f, 0f, 0f)
        // Right wall at x = +hw, normal -X (facing left)
        b.addQuad(hw, -hh, zBack, hw, -hh, zFront, hw, hh, zFront, hw, hh, zBack, -1f, 0f, 0f)

        return b.build(engine)
    }

    /**
     * Thin rectangular picture-frame bezel flush with the z = 0 zero-parallax plane.
     * Its outer edge sits strictly at (±width/2, ±height/2, 0) so optical lock is verifiable.
     */
    fun createZeroParallaxBezel(
        engine: Engine,
        width: Float,
        height: Float,
        borderThickness: Float
    ): FilamentMesh {
        val hw = width * 0.5f
        val hh = height * 0.5f
        val iw = (hw - borderThickness).coerceAtLeast(0.01f)
        val ih = (hh - borderThickness).coerceAtLeast(0.01f)
        // Slightly recessed by 0.0005m behind z=0 to guarantee no near-plane clipping artifacts
        val z = -0.0005f
        val b = BuilderData()

        // Top bar
        b.addQuad(-hw, ih, z, hw, ih, z, hw, hh, z, -hw, hh, z, 0f, 0f, 1f)
        // Bottom bar
        b.addQuad(-hw, -hh, z, hw, -hh, z, hw, -ih, z, -hw, -ih, z, 0f, 0f, 1f)
        // Left bar
        b.addQuad(-hw, -ih, z, -iw, -ih, z, -iw, ih, z, -hw, ih, z, 0f, 0f, 1f)
        // Right bar
        b.addQuad(iw, -ih, z, hw, -ih, z, hw, ih, z, iw, ih, z, 0f, 0f, 1f)

        return b.build(engine)
    }

    /**
     * UV sphere centered at origin with radius (rx, ry, rz) allowing squashed/plush shapes.
     */
    fun createEllipsoid(
        engine: Engine,
        rx: Float,
        ry: Float,
        rz: Float,
        stacks: Int = 18,
        slices: Int = 28
    ): FilamentMesh {
        val b = BuilderData()
        for (i in 0..stacks) {
            val v = i.toFloat() / stacks
            val phi = v * PI
            val sinP = sin(phi).toFloat()
            val cosP = cos(phi).toFloat()
            for (j in 0..slices) {
                val u = j.toFloat() / slices
                val theta = u * 2.0 * PI
                val sinT = sin(theta).toFloat()
                val cosT = cos(theta).toFloat()

                val px = rx * sinP * cosT
                val py = ry * cosP
                val pz = rz * sinP * sinT

                val nx = (sinP * cosT) / rx.coerceAtLeast(1e-4f)
                val ny = cosP / ry.coerceAtLeast(1e-4f)
                val nz = (sinP * sinT) / rz.coerceAtLeast(1e-4f)
                b.addVertex(px, py, pz, nx, ny, nz, u, 1f - v)
            }
        }
        val stride = slices + 1
        for (i in 0 until stacks) {
            for (j in 0 until slices) {
                val a = (i * stride + j).toShort()
                val c = ((i + 1) * stride + j).toShort()
                val d = ((i + 1) * stride + j + 1).toShort()
                val e = (i * stride + j + 1).toShort()
                b.indices.add(a); b.indices.add(e); b.indices.add(c)
                b.indices.add(e); b.indices.add(d); b.indices.add(c)
            }
        }
        return b.build(engine)
    }

    /**
     * Vertical cylinder along Y axis centered at origin with radius r and height h.
     */
    fun createCylinder(
        engine: Engine,
        radius: Float,
        height: Float,
        segments: Int = 24
    ): FilamentMesh {
        val hh = height * 0.5f
        val b = BuilderData()

        // Side wall
        val sideStart = 0
        for (i in 0..segments) {
            val u = i.toFloat() / segments
            val angle = u * 2.0 * PI
            val ca = cos(angle).toFloat()
            val sa = sin(angle).toFloat()
            b.addVertex(radius * ca, -hh, radius * sa, ca, 0f, sa, u, 0f)
            b.addVertex(radius * ca, +hh, radius * sa, ca, 0f, sa, u, 1f)
        }
        for (i in 0 until segments) {
            val i0 = (sideStart + i * 2).toShort()
            val i1 = (sideStart + i * 2 + 1).toShort()
            val i2 = (sideStart + (i + 1) * 2).toShort()
            val i3 = (sideStart + (i + 1) * 2 + 1).toShort()
            b.indices.add(i0); b.indices.add(i1); b.indices.add(i3)
            b.indices.add(i0); b.indices.add(i3); b.indices.add(i2)
        }

        // Top cap
        val topCenter = b.addVertex(0f, hh, 0f, 0f, 1f, 0f, 0.5f, 0.5f)
        val topRingStart = topCenter + 1
        for (i in 0..segments) {
            val angle = (i.toFloat() / segments) * 2.0 * PI
            val ca = cos(angle).toFloat()
            val sa = sin(angle).toFloat()
            b.addVertex(radius * ca, hh, radius * sa, 0f, 1f, 0f, 0.5f + 0.5f * ca, 0.5f + 0.5f * sa)
        }
        for (i in 0 until segments) {
            b.indices.add(topCenter)
            b.indices.add((topRingStart + i + 1).toShort())
            b.indices.add((topRingStart + i).toShort())
        }

        // Bottom cap
        val botCenter = b.addVertex(0f, -hh, 0f, 0f, -1f, 0f, 0.5f, 0.5f)
        val botRingStart = botCenter + 1
        for (i in 0..segments) {
            val angle = (i.toFloat() / segments) * 2.0 * PI
            val ca = cos(angle).toFloat()
            val sa = sin(angle).toFloat()
            b.addVertex(radius * ca, -hh, radius * sa, 0f, -1f, 0f, 0.5f + 0.5f * ca, 0.5f + 0.5f * sa)
        }
        for (i in 0 until segments) {
            b.indices.add(botCenter)
            b.indices.add((botRingStart + i).toShort())
            b.indices.add((botRingStart + i + 1).toShort())
        }

        return b.build(engine)
    }

    /**
     * Thin horizontal annulus (ring) in the XZ plane centered at origin, used for the
     * vertical claw aiming drop reticle on the playfield floor.
     */
    fun createFlatRing(
        engine: Engine,
        innerRadius: Float,
        outerRadius: Float,
        thickness: Float = 0.0025f,
        segments: Int = 32
    ): FilamentMesh {
        val hh = thickness * 0.5f
        val b = BuilderData()

        // Top annular face (+Y)
        val topStart = 0
        for (i in 0..segments) {
            val u = i.toFloat() / segments
            val angle = u * 2.0 * PI
            val ca = cos(angle).toFloat()
            val sa = sin(angle).toFloat()
            b.addVertex(innerRadius * ca, hh, innerRadius * sa, 0f, 1f, 0f, u, 0f)
            b.addVertex(outerRadius * ca, hh, outerRadius * sa, 0f, 1f, 0f, u, 1f)
        }
        for (i in 0 until segments) {
            val i0 = (topStart + i * 2).toShort()
            val i1 = (topStart + i * 2 + 1).toShort()
            val i2 = (topStart + (i + 1) * 2).toShort()
            val i3 = (topStart + (i + 1) * 2 + 1).toShort()
            b.indices.add(i0); b.indices.add(i2); b.indices.add(i3)
            b.indices.add(i0); b.indices.add(i3); b.indices.add(i1)
        }

        // Outer rim wall
        val outerStart = (b.positions.size / 3)
        for (i in 0..segments) {
            val u = i.toFloat() / segments
            val angle = u * 2.0 * PI
            val ca = cos(angle).toFloat()
            val sa = sin(angle).toFloat()
            b.addVertex(outerRadius * ca, -hh, outerRadius * sa, ca, 0f, sa, u, 0f)
            b.addVertex(outerRadius * ca, +hh, outerRadius * sa, ca, 0f, sa, u, 1f)
        }
        for (i in 0 until segments) {
            val i0 = (outerStart + i * 2).toShort()
            val i1 = (outerStart + i * 2 + 1).toShort()
            val i2 = (outerStart + (i + 1) * 2).toShort()
            val i3 = (outerStart + (i + 1) * 2 + 1).toShort()
            b.indices.add(i0); b.indices.add(i1); b.indices.add(i3)
            b.indices.add(i0); b.indices.add(i3); b.indices.add(i2)
        }

        return b.build(engine)
    }
}
