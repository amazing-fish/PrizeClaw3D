package com.amazingfish.prizeclaw3d.render

import android.content.res.AssetManager
import android.opengl.Matrix
import com.google.android.filament.Colors
import com.google.android.filament.Engine
import com.google.android.filament.EntityManager
import com.google.android.filament.IndirectLight
import com.google.android.filament.LightManager
import com.google.android.filament.Material
import com.google.android.filament.MaterialInstance
import com.google.android.filament.RenderableManager
import com.google.android.filament.Scene
import com.google.android.filament.utils.KTX1Loader
import java.nio.ByteBuffer
import kotlin.math.cos
import kotlin.math.sin

/**
 * Phase 1 Minimal Optical Verification Graybox Diorama.
 *
 * Constructed specifically to validate every naked-eye 3D optical criterion:
 *  1) Zero-parallax calibrated front bezel strictly flush at z = 0 with metric tick marks.
 *  2) Deep architectural metric-grid interior box extending behind the screen (z in [-1.15m, 0]).
 *  3) Front/rear occlusion pair along x = 0: a dusty-rose front occluder at z = -0.34m conceals
 *     a warm-honey target with a sage back-badge at z = -0.72m when viewed straight-on, which
 *     becomes unmistakably visible when shifting the head within ±35°.
 *  4) Suspended 3-prong graybox claw hanging at mid-depth (z = -0.50m) to judge true Z-depth
 *     alignment against targets via motion parallax.
 */
class GrayboxOpticalScene(
    private val engine: Engine,
    private val scene: Scene,
    private val assets: AssetManager
) {
    private val geometryEntities = ArrayList<Int>()
    private val lightEntities = ArrayList<Int>()
    private val meshes = ArrayList<MeshBuilder.FilamentMesh>()
    private val materialInstances = ArrayList<MaterialInstance>()

    private lateinit var grayboxMat: Material
    private lateinit var depthGridMat: Material
    private lateinit var bezelMat: Material
    private var indirectLight: IndirectLight? = null

    private var clawAssemblyRootEntity: Int = 0
    private var currentWidth: Float = 0f
    private var currentHeight: Float = 0f
    private val boxDepth = 1.15f

    fun initMaterialsAndLighting() {
        grayboxMat = loadMaterial("materials/graybox_lit.filamat")
        depthGridMat = loadMaterial("materials/depth_grid.filamat")
        bezelMat = loadMaterial("materials/zero_parallax_frame.filamat")

        // Baked warm studio softbox IBL for creamy diffuse fill & specular accents.
        val iblBuffer = readAssetBytes("ibl/warm_studio_ibl.ktx")
        KTX1Loader.createIndirectLight(engine, iblBuffer).indirectLight?.let { ibl ->
            ibl.intensity = 28_000f
            scene.indirectLight = ibl
            indirectLight = ibl
        }

        // Primary warm overhead key light (4000K) casting soft shadows inside the cabinet.
        val keyLight = EntityManager.get().create()
        LightManager.Builder(LightManager.Type.DIRECTIONAL)
            .color(1.0f, 0.94f, 0.86f)
            .intensity(95_000f)
            .direction(0.18f, -0.92f, -0.34f)
            .castShadows(true)
            .shadowOptions(
                LightManager.ShadowOptions().apply {
                    mapSize = 1024
                    shadowCascades = 1
                    constantBias = 0.002f
                    normalBias = 0.8f
                    blurWidth = 2.0f
                }
            )
            .build(engine, keyLight)
        scene.addEntity(keyLight)
        lightEntities.add(keyLight)

        // Subtle cool-rose bounce fill from front-bottom so shadowed crevices remain readable.
        val fillLight = EntityManager.get().create()
        LightManager.Builder(LightManager.Type.DIRECTIONAL)
            .color(0.86f, 0.90f, 0.98f)
            .intensity(22_000f)
            .direction(-0.30f, 0.35f, -0.88f)
            .castShadows(false)
            .build(engine, fillLight)
        scene.addEntity(fillLight)
        lightEntities.add(fillLight)
    }

    /**
     * Rebuilds geometry to match the exact physical screen aspect ratio on z = 0.
     */
    fun rebuildForAperture(virtualWidth: Float, virtualHeight: Float) {
        if (kotlin.math.abs(virtualWidth - currentWidth) < 1e-4f &&
            kotlin.math.abs(virtualHeight - currentHeight) < 1e-4f
        ) {
            return
        }
        clearGeometry()
        currentWidth = virtualWidth
        currentHeight = virtualHeight

        val floorY = -virtualHeight * 0.5f
        val ceilY = +virtualHeight * 0.5f

        // 1. Zero-Parallax Front Bezel locked strictly on z = 0
        val bezelMesh = MeshBuilder.createZeroParallaxBezel(
            engine = engine,
            width = virtualWidth,
            height = virtualHeight,
            borderThickness = 0.020f
        )
        val bezelMi = bezelMat.createInstance().apply {
            setParameter("baseColor", Colors.RgbType.SRGB, 0.95f, 0.91f, 0.86f)
            setParameter("tickColor", Colors.RgbType.SRGB, 0.72f, 0.45f, 0.38f)
            setParameter("tickSpacing", 0.10f)
        }
        addRenderable(bezelMesh, bezelMi, identityMatrix(), castShadows = false, receiveShadows = false)

        // 2. Interior Metric Depth-Grid Tunnel (z in [-boxDepth, 0])
        val tunnelMesh = MeshBuilder.createInteriorTunnelBox(
            engine = engine,
            width = virtualWidth,
            height = virtualHeight,
            depth = boxDepth
        )
        val tunnelMi = depthGridMat.createInstance().apply {
            setParameter("baseColor", Colors.RgbType.SRGB, 0.93f, 0.89f, 0.84f)
            setParameter("majorLineColor", Colors.RgbType.SRGB, 0.62f, 0.55f, 0.49f)
            setParameter("minorLineColor", Colors.RgbType.SRGB, 0.80f, 0.75f, 0.69f)
            setParameter("majorSpacing", 0.20f)
            setParameter("minorSpacing", 0.05f)
            setParameter("boxDepth", boxDepth)
        }
        addRenderable(tunnelMesh, tunnelMi, identityMatrix(), castShadows = false, receiveShadows = true)

        // 3. Prize Chute Corner Divider (front-left corner preview of single-cabinet layout)
        val chuteW = 0.30f
        val chuteD = 0.30f
        val chuteH = 0.24f
        val chuteX = -virtualWidth * 0.5f + chuteW * 0.5f
        val chuteZ = -chuteD * 0.5f - 0.02f
        val chuteWallMi = createPlushMat(0.84f, 0.88f, 0.83f, roughness = 0.45f, sheen = 0.05f, ao = 0.18f)
        // Right acrylic-proxy divider wall of chute
        addRenderable(
            MeshBuilder.createBox(engine, 0.018f, chuteH, chuteD),
            chuteWallMi,
            translationMatrix(chuteX + chuteW * 0.5f, floorY + chuteH * 0.5f, chuteZ),
            castShadows = true,
            receiveShadows = true
        )
        // Back divider wall of chute
        addRenderable(
            MeshBuilder.createBox(engine, chuteW, chuteH, 0.018f),
            chuteWallMi,
            translationMatrix(chuteX, floorY + chuteH * 0.5f, chuteZ - chuteD * 0.5f),
            castShadows = true,
            receiveShadows = true
        )

        // 4. FRONT OCCLUDER (Dusty Rose Round Mochi Proxy at x=0, z=-0.34m)
        val frontPedestalH = 0.14f
        val frontZ = -0.34f
        addRenderable(
            MeshBuilder.createCylinder(engine, 0.11f, frontPedestalH),
            createPlushMat(0.85f, 0.80f, 0.74f, roughness = 0.82f, sheen = 0.0f, ao = 0.22f),
            translationMatrix(0f, floorY + frontPedestalH * 0.5f, frontZ)
        )
        addRenderable(
            MeshBuilder.createEllipsoid(engine, 0.125f, 0.11f, 0.125f),
            createPlushMat(0.86f, 0.58f, 0.56f, roughness = 0.90f, sheen = 0.55f, ao = 0.30f),
            translationMatrix(0f, floorY + frontPedestalH + 0.105f, frontZ)
        )

        // 5. REAR OCCLUDED TARGET (Warm Honey Tall Bunny Proxy at x=0, z=-0.74m)
        // Strictly aligned behind front occluder from straight-on view; revealed on ±35° peek!
        val rearZ = -0.74f
        val rearBodyH = 0.30f
        addRenderable(
            MeshBuilder.createCylinder(engine, 0.088f, rearBodyH),
            createPlushMat(0.92f, 0.74f, 0.42f, roughness = 0.90f, sheen = 0.60f, ao = 0.28f),
            translationMatrix(0f, floorY + rearBodyH * 0.5f, rearZ)
        )
        addRenderable(
            MeshBuilder.createEllipsoid(engine, 0.085f, 0.085f, 0.085f),
            createPlushMat(0.94f, 0.78f, 0.46f, roughness = 0.90f, sheen = 0.60f, ao = 0.24f),
            translationMatrix(0f, floorY + rearBodyH + 0.075f, rearZ)
        )
        // Contrasting sage-green back/side ears & rear tag to confirm parallax reveal
        val earMat = createPlushMat(0.55f, 0.74f, 0.60f, roughness = 0.92f, sheen = 0.50f, ao = 0.25f)
        addRenderable(
            MeshBuilder.createEllipsoid(engine, 0.028f, 0.095f, 0.022f),
            earMat,
            translationMatrix(-0.052f, floorY + rearBodyH + 0.17f, rearZ)
        )
        addRenderable(
            MeshBuilder.createEllipsoid(engine, 0.028f, 0.095f, 0.022f),
            earMat,
            translationMatrix(+0.052f, floorY + rearBodyH + 0.17f, rearZ)
        )

        // 6. Staggered Flanking Depth References (Left Mid-Depth & Right Deep-Depth)
        addRenderable(
            MeshBuilder.createEllipsoid(engine, 0.105f, 0.13f, 0.105f),
            createPlushMat(0.90f, 0.85f, 0.77f, roughness = 0.92f, sheen = 0.50f, ao = 0.28f),
            translationMatrix(-0.25f, floorY + 0.125f, -0.56f)
        )
        addRenderable(
            MeshBuilder.createEllipsoid(engine, 0.15f, 0.065f, 0.13f),
            createPlushMat(0.60f, 0.72f, 0.82f, roughness = 0.90f, sheen = 0.55f, ao = 0.26f),
            translationMatrix(+0.24f, floorY + 0.062f, -0.82f)
        )

        // 7. Ceiling Gantry Rail & Suspended 3-Prong Graybox Claw Proxy (at z = -0.52m)
        val railMat = createPlushMat(0.76f, 0.74f, 0.72f, roughness = 0.35f, metallic = 0.65f, sheen = 0.0f, ao = 0.10f)
        val clawZ = -0.52f
        val railY = ceilY - 0.06f
        addRenderable(
            MeshBuilder.createBox(engine, virtualWidth * 0.94f, 0.028f, 0.036f),
            railMat,
            translationMatrix(0f, railY, clawZ)
        )
        // Gantry carriage
        addRenderable(
            MeshBuilder.createBox(engine, 0.14f, 0.05f, 0.12f),
            createPlushMat(0.88f, 0.62f, 0.54f, roughness = 0.40f, sheen = 0.0f, ao = 0.15f),
            translationMatrix(0f, railY - 0.03f, clawZ)
        )

        // Suspended cable + hub + 3 radial prongs (animated gently in Phase 1 to highlight depth!)
        val cableLength = virtualHeight * 0.34f
        val hubY = railY - 0.055f - cableLength
        val steelMat = createPlushMat(0.82f, 0.83f, 0.85f, roughness = 0.28f, metallic = 0.85f, sheen = 0.0f, ao = 0.05f)
        val rubberTipMat = createPlushMat(0.86f, 0.45f, 0.40f, roughness = 0.75f, sheen = 0.0f, ao = 0.10f)

        clawAssemblyRootEntity = EntityManager.get().create()
        val tm = engine.transformManager
        tm.create(clawAssemblyRootEntity)
        tm.setTransform(tm.getInstance(clawAssemblyRootEntity), translationMatrix(0f, railY - 0.055f, clawZ))
        geometryEntities.add(clawAssemblyRootEntity)

        // Steel cable
        addChildRenderable(
            parent = clawAssemblyRootEntity,
            mesh = MeshBuilder.createCylinder(engine, 0.006f, cableLength, 12),
            mi = steelMat,
            localMatrix = translationMatrix(0f, -cableLength * 0.5f, 0f)
        )
        // Claw hub
        addChildRenderable(
            parent = clawAssemblyRootEntity,
            mesh = MeshBuilder.createCylinder(engine, 0.048f, 0.065f, 20),
            mi = steelMat,
            localMatrix = translationMatrix(0f, -cableLength, 0f)
        )
        // 3 radial prongs at 0°, 120°, 240°
        val prongAngles = floatArrayOf(0f, 120f, 240f)
        for (deg in prongAngles) {
            val rad = Math.toRadians(deg.toDouble())
            val dirX = cos(rad).toFloat()
            val dirZ = sin(rad).toFloat()

            // Upper angled arm
            val upperMat = FloatArray(16)
            Matrix.setIdentityM(upperMat, 0)
            Matrix.translateM(upperMat, 0, dirX * 0.072f, -cableLength - 0.065f, dirZ * 0.072f)
            Matrix.rotateM(upperMat, 0, -deg, 0f, 1f, 0f)
            Matrix.rotateM(upperMat, 0, 32f, 0f, 0f, 1f)
            addChildRenderable(
                parent = clawAssemblyRootEntity,
                mesh = MeshBuilder.createBox(engine, 0.016f, 0.13f, 0.016f),
                mi = steelMat,
                localMatrix = upperMat
            )

            // Lower curved-in grip finger with terracotta rubberized tip
            val lowerMat = FloatArray(16)
            Matrix.setIdentityM(lowerMat, 0)
            Matrix.translateM(lowerMat, 0, dirX * 0.088f, -cableLength - 0.155f, dirZ * 0.088f)
            Matrix.rotateM(lowerMat, 0, -deg, 0f, 1f, 0f)
            Matrix.rotateM(lowerMat, 0, -24f, 0f, 0f, 1f)
            addChildRenderable(
                parent = clawAssemblyRootEntity,
                mesh = MeshBuilder.createBox(engine, 0.018f, 0.095f, 0.018f),
                mi = rubberTipMat,
                localMatrix = lowerMat
            )
        }
    }

    /**
     * Gentle pendulum idle breath for the graybox claw proxy so depth occlusion feels alive.
     */
    fun updateIdleAnimation(elapsedSeconds: Float) {
        if (clawAssemblyRootEntity == 0) return
        val tm = engine.transformManager
        val inst = tm.getInstance(clawAssemblyRootEntity)
        if (inst == 0) return

        val swayDeg = sin(elapsedSeconds * 1.6f) * 3.5f
        val ceilY = +currentHeight * 0.5f
        val mat = FloatArray(16)
        Matrix.setIdentityM(mat, 0)
        Matrix.translateM(mat, 0, 0f, ceilY - 0.115f, -0.52f)
        Matrix.rotateM(mat, 0, swayDeg, 0f, 0f, 1f)
        tm.setTransform(inst, mat)
    }

    fun destroy() {
        clearGeometry()
        for (light in lightEntities) {
            scene.removeEntity(light)
            engine.destroyEntity(light)
            EntityManager.get().destroy(light)
        }
        lightEntities.clear()
        indirectLight?.let {
            scene.indirectLight = null
            engine.destroyIndirectLight(it)
            indirectLight = null
        }
        if (::grayboxMat.isInitialized) engine.destroyMaterial(grayboxMat)
        if (::depthGridMat.isInitialized) engine.destroyMaterial(depthGridMat)
        if (::bezelMat.isInitialized) engine.destroyMaterial(bezelMat)
    }

    private fun clearGeometry() {
        val tm = engine.transformManager
        for (entity in geometryEntities) {
            scene.removeEntity(entity)
            engine.destroyEntity(entity)
            if (tm.hasComponent(entity)) tm.destroy(entity)
            EntityManager.get().destroy(entity)
        }
        geometryEntities.clear()
        for (mi in materialInstances) engine.destroyMaterialInstance(mi)
        materialInstances.clear()
        for (mesh in meshes) mesh.destroy(engine)
        meshes.clear()
        clawAssemblyRootEntity = 0
    }

    private fun createPlushMat(
        r: Float,
        g: Float,
        b: Float,
        roughness: Float = 0.90f,
        metallic: Float = 0.0f,
        sheen: Float = 0.50f,
        ao: Float = 0.25f
    ): MaterialInstance {
        val mi = grayboxMat.createInstance().apply {
            setParameter("baseColor", Colors.RgbType.SRGB, r, g, b)
            setParameter("roughness", roughness)
            setParameter("metallic", metallic)
            setParameter("sheenColor", Colors.RgbType.SRGB, sheen, sheen * 0.96f, sheen * 0.90f)
            setParameter("sheenRoughness", 0.55f)
            setParameter("aoStrength", ao)
        }
        materialInstances.add(mi)
        return mi
    }

    private fun addRenderable(
        mesh: MeshBuilder.FilamentMesh,
        mi: MaterialInstance,
        transform: FloatArray,
        castShadows: Boolean = true,
        receiveShadows: Boolean = true
    ): Int {
        meshes.add(mesh)
        val entity = EntityManager.get().create()
        RenderableManager.Builder(1)
            .boundingBox(mesh.boundingBox)
            .geometry(0, RenderableManager.PrimitiveType.TRIANGLES, mesh.vertexBuffer, mesh.indexBuffer, 0, mesh.indexCount)
            .material(0, mi)
            .castShadows(castShadows)
            .receiveShadows(receiveShadows)
            .culling(true)
            .build(engine, entity)

        val tm = engine.transformManager
        tm.create(entity)
        tm.setTransform(tm.getInstance(entity), transform)
        scene.addEntity(entity)
        geometryEntities.add(entity)
        return entity
    }

    private fun addChildRenderable(
        parent: Int,
        mesh: MeshBuilder.FilamentMesh,
        mi: MaterialInstance,
        localMatrix: FloatArray
    ): Int {
        val child = addRenderable(mesh, mi, localMatrix, castShadows = true, receiveShadows = true)
        val tm = engine.transformManager
        tm.setParent(tm.getInstance(child), tm.getInstance(parent))
        return child
    }

    private fun loadMaterial(assetPath: String): Material {
        val bytes = readAssetBytes(assetPath)
        return Material.Builder().payload(bytes, bytes.remaining()).build(engine)
    }

    private fun readAssetBytes(assetPath: String): ByteBuffer {
        val data = assets.open(assetPath).use { it.readBytes() }
        return ByteBuffer.allocateDirect(data.size).apply {
            put(data)
            flip()
        }
    }

    private fun identityMatrix(): FloatArray = FloatArray(16).apply { Matrix.setIdentityM(this, 0) }

    private fun translationMatrix(x: Float, y: Float, z: Float): FloatArray = FloatArray(16).apply {
        Matrix.setIdentityM(this, 0)
        Matrix.translateM(this, 0, x, y, z)
    }
}
