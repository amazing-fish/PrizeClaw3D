package com.amazingfish.prizeclaw3d.render

import android.content.res.AssetManager
import android.opengl.Matrix
import com.amazingfish.prizeclaw3d.physics.NativeClawPhysics
import com.amazingfish.prizeclaw3d.physics.SpringBoneSolver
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
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.sqrt

/**
 * Full Vertical Slice Cozy 3D Claw Machine Scene driven live by Jolt Physics + Spring Bones.
 *
 * Visual & Aesthetic Baseline:
 *  - Linear color space + ACES Filmic tone mapping + warm studio KTX IBL
 *  - Low-saturation warm miniature diorama palette (cream, muted terracotta, pastel sage, warm honey)
 *  - Plush velvet PBR shader with micro-fleece modulation and warm Fresnel sheen
 *  - Restrained transparent Acrylic Glass chute dividers and delicate front corner reflections
 *  - Zero-parallax bezel locked strictly to z = 0 matching physical display edges
 */
class ClawMachineScene(
    private val engine: Engine,
    private val scene: Scene,
    private val assets: AssetManager
) {
    private val staticEntities = ArrayList<Int>()
    private val dynamicEntities = ArrayList<Int>()
    private val lightEntities = ArrayList<Int>()
    private val meshes = ArrayList<MeshBuilder.FilamentMesh>()
    private val materialInstances = ArrayList<MaterialInstance>()

    private lateinit var plushMat: Material
    private lateinit var acrylicMat: Material
    private lateinit var cabinetMat: Material
    private lateinit var depthGridMat: Material
    private lateinit var bezelMat: Material
    private var indirectLight: IndirectLight? = null
    private var iblCubemap: com.google.android.filament.Texture? = null

    // Dynamic physics-driven root entities (matches NativeClawPhysics body indices 0..8)
    private val bodyRootEntities = IntArray(NativeClawPhysics.BODY_COUNT)
    private var cableEntity = 0
    private var gantryBridgeEntity = 0

    // Secondary Spring Bone child pivot entities & their rest local transforms
    private data class SpringAttachment(
        val plushIndex: Int,
        val entity: Int,
        val restPos: FloatArray,
        val restRotDeg: FloatArray, // rx, ry, rz
        val gain: Float
    )
    private val springAttachments = ArrayList<SpringAttachment>()

    private var currentApertureW = 0f
    private var currentApertureH = 0f
    private val tmpMat = FloatArray(16)
    private val tmpRot = FloatArray(16)

    // Matches CabinetDims in ClawWorld.h
    private val cabinetW = 0.96f
    private val floorY = -0.52f
    private val trayY = -0.84f
    private val railY = 0.62f
    private val backZ = -1.06f
    private val frontZ = -0.04f
    private val chuteMaxX = -0.18f
    private val chuteMinZ = -0.34f

    fun initMaterialsAndLighting() {
        plushMat = loadMaterial("materials/plush_velvet.filamat")
        acrylicMat = loadMaterial("materials/acrylic_glass.filamat")
        cabinetMat = loadMaterial("materials/cabinet_pastel.filamat")
        depthGridMat = loadMaterial("materials/depth_grid.filamat")
        bezelMat = loadMaterial("materials/zero_parallax_frame.filamat")

        try {
            val iblBuffer = readAssetBytes("ibl/warm_studio_ibl.ktx")
            val bundle = KTX1Loader.createIndirectLight(engine, iblBuffer)
            iblCubemap = bundle.cubemap
            bundle.indirectLight?.let { ibl ->
                ibl.intensity = 28_000f
                scene.indirectLight = ibl
                indirectLight = ibl
            }
        } catch (t: Throwable) {
            // Safe procedural warm studio 3-band SH fallback if KTX1 IBL fails on any GPU driver.
            val warmSh = floatArrayOf(
                0.917f, 0.822f, 0.720f,
                0.518f, 0.479f, 0.416f,
                -0.045f, -0.020f, 0.011f,
                0.155f, 0.152f, 0.142f,
                0.197f, 0.184f, 0.162f,
                -0.055f, -0.043f, -0.025f,
                -0.029f, -0.026f, -0.018f,
                0.054f, 0.050f, 0.055f,
                -0.106f, -0.096f, -0.081f
            )
            val fallbackIbl = IndirectLight.Builder()
                .irradiance(3, warmSh)
                .intensity(28_000f)
                .build(engine)
            scene.indirectLight = fallbackIbl
            indirectLight = fallbackIbl
        }

        // Warm 4000K overhead showcase key light casting soft contact & drop shadows
        val keyLight = EntityManager.get().create()
        LightManager.Builder(LightManager.Type.DIRECTIONAL)
            .color(1.0f, 0.94f, 0.85f)
            .intensity(96_000f)
            .direction(0.14f, -0.93f, -0.34f)
            .castShadows(true)
            .shadowOptions(
                LightManager.ShadowOptions().apply {
                    mapSize = 1024
                    shadowCascades = 1
                    constantBias = 0.002f
                    normalBias = 0.7f
                    blurWidth = 2.2f
                }
            )
            .build(engine, keyLight)
        scene.addEntity(keyLight)
        lightEntities.add(keyLight)

        // Cozy cool-lavender front-lower bounce fill for plush softness
        val fillLight = EntityManager.get().create()
        LightManager.Builder(LightManager.Type.DIRECTIONAL)
            .color(0.88f, 0.91f, 0.99f)
            .intensity(24_000f)
            .direction(-0.28f, 0.32f, -0.90f)
            .castShadows(false)
            .build(engine, fillLight)
        scene.addEntity(fillLight)
        lightEntities.add(fillLight)

        buildDynamicActors()
    }

    fun rebuildCabinetForAperture(virtualWidth: Float, virtualHeight: Float) {
        if (abs(virtualWidth - currentApertureW) < 1e-4f && abs(virtualHeight - currentApertureH) < 1e-4f) {
            return
        }
        clearStaticGeometry()
        currentApertureW = virtualWidth
        currentApertureH = virtualHeight

        val halfW = virtualWidth * 0.5f
        val halfH = virtualHeight * 0.5f

        // 1. Zero-Parallax Front Bezel locked strictly on z = 0 (physical display rim)
        val bezelMi = bezelMat.createInstance().apply {
            setParameter("baseColor", Colors.RgbType.SRGB, 0.95f, 0.91f, 0.86f)
            setParameter("tickColor", Colors.RgbType.SRGB, 0.80f, 0.56f, 0.49f)
            setParameter("tickSpacing", 0.12f)
        }
        materialInstances.add(bezelMi)
        addStaticRenderable(
            MeshBuilder.createZeroParallaxBezel(engine, virtualWidth, virtualHeight, 0.018f),
            bezelMi,
            identityMatrix(),
            castShadows = false,
            receiveShadows = false
        )

        // 2. Interior Warm Cream Diorama Shell (subtle architectural grid depth cues)
        val tunnelMi = depthGridMat.createInstance().apply {
            setParameter("baseColor", Colors.RgbType.SRGB, 0.95f, 0.91f, 0.86f)
            setParameter("majorLineColor", Colors.RgbType.SRGB, 0.80f, 0.75f, 0.69f)
            setParameter("minorLineColor", Colors.RgbType.SRGB, 0.90f, 0.86f, 0.81f)
            setParameter("majorSpacing", 0.24f)
            setParameter("minorSpacing", 0.06f)
            setParameter("boxDepth", 1.10f)
        }
        materialInstances.add(tunnelMi)
        addStaticRenderable(
            MeshBuilder.createInteriorTunnelBox(engine, virtualWidth, virtualHeight, 1.08f),
            tunnelMi,
            identityMatrix(),
            castShadows = false,
            receiveShadows = true
        )

        // 3. Cozy Pastel Interior Trim & Overhead Warm LED Marquee Strip
        val sageTrimMi = createCabinetMat(0.72f, 0.80f, 0.73f, roughness = 0.62f, ao = 0.22f)
        val terracottaMi = createCabinetMat(0.88f, 0.65f, 0.58f, roughness = 0.55f, ao = 0.20f)
        val ledGlowMi = createCabinetMat(1.0f, 0.97f, 0.90f, emissive = floatArrayOf(1.6f, 1.35f, 1.05f), roughness = 0.2f, ao = 0f)
        val feltFloorMi = createPlushMat(0.92f, 0.87f, 0.80f, sheen = 0.18f, roughness = 0.94f, ao = 0.16f)
        val trayFloorMi = createCabinetMat(0.76f, 0.72f, 0.68f, roughness = 0.75f, ao = 0.30f)

        // Overhead warm LED light bar just behind the top edge
        addStaticRenderable(
            MeshBuilder.createBox(engine, cabinetW * 0.88f, 0.024f, 0.032f),
            ledGlowMi,
            translationMatrix(0f, railY + 0.11f, -0.16f),
            castShadows = false,
            receiveShadows = false
        )
        // Side rail support tracks along left & right walls at railY
        val railMetalMi = createCabinetMat(0.80f, 0.79f, 0.77f, roughness = 0.30f, metallic = 0.78f, ao = 0.08f)
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.024f, 0.026f, 0.98f),
            railMetalMi,
            translationMatrix(-0.46f, railY + 0.02f, -0.55f)
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.024f, 0.026f, 0.98f),
            railMetalMi,
            translationMatrix(+0.46f, railY + 0.02f, -0.55f)
        )
        // Back decorative pastel wainscoting panel
        addStaticRenderable(
            MeshBuilder.createBox(engine, cabinetW, 0.42f, 0.014f),
            sageTrimMi,
            translationMatrix(0f, floorY + 0.21f, backZ + 0.008f),
            castShadows = false,
            receiveShadows = true
        )

        // 4. Raised Plush Stage Floor (2 slabs matching Jolt exact geometry, leaving front-left chute hole OPEN!)
        val minX = -cabinetW * 0.5f
        val maxX = +cabinetW * 0.5f
        val midZ = 0.5f * (backZ + frontZ)
        val depth = frontZ - backZ
        val slabT = 0.056f

        val rightW = maxX - chuteMaxX
        addStaticRenderable(
            MeshBuilder.createBox(engine, rightW, slabT, depth),
            feltFloorMi,
            translationMatrix(chuteMaxX + rightW * 0.5f, floorY - slabT * 0.5f, midZ),
            castShadows = false,
            receiveShadows = true
        )
        val leftW = chuteMaxX - minX
        val backD = chuteMinZ - backZ
        addStaticRenderable(
            MeshBuilder.createBox(engine, leftW, slabT, backD),
            feltFloorMi,
            translationMatrix(minX + leftW * 0.5f, floorY - slabT * 0.5f, backZ + backD * 0.5f),
            castShadows = false,
            receiveShadows = true
        )

        // Cozy terracotta front stage fascia skirt hiding the right underside while keeping the left prize bin open!
        val skirtH = floorY - trayY
        addStaticRenderable(
            MeshBuilder.createBox(engine, rightW, skirtH, 0.022f),
            terracottaMi,
            translationMatrix(chuteMaxX + rightW * 0.5f, trayY + skirtH * 0.5f, frontZ - 0.015f),
            castShadows = false,
            receiveShadows = true
        )
        // Lower prize catch tray below the chute hole (visible in 3D when a won plush drops through!)
        addStaticRenderable(
            MeshBuilder.createBox(engine, cabinetW, 0.05f, depth),
            trayFloorMi,
            translationMatrix(0f, trayY - 0.025f, midZ),
            castShadows = false,
            receiveShadows = true
        )
        // Warm glow strip inside the prize bin so winning drops shine cleanly
        addStaticRenderable(
            MeshBuilder.createBox(engine, leftW * 0.85f, 0.014f, 0.018f),
            ledGlowMi,
            translationMatrix(minX + leftW * 0.5f, floorY - 0.07f, chuteMinZ + 0.02f),
            castShadows = false,
            receiveShadows = false
        )

        // 5. Transparent Acrylic Glass Chute Dividers & Subtle Front Glass Corner Reflections
        val acrylicMi = acrylicMat.createInstance().apply {
            setParameter("tintColor", Colors.RgbType.SRGB, 0.94f, 0.97f, 0.99f)
            setParameter("baseOpacity", 0.08f)
            setParameter("edgeOpacity", 0.28f)
        }
        materialInstances.add(acrylicMi)

        val divH = 0.16f
        val chuteD = frontZ - chuteMinZ
        // Right acrylic divider of chute
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.014f, divH, chuteD),
            acrylicMi,
            translationMatrix(chuteMaxX, floorY + divH * 0.5f, chuteMinZ + chuteD * 0.5f),
            castShadows = false,
            receiveShadows = false
        )
        // Back acrylic divider of chute
        addStaticRenderable(
            MeshBuilder.createBox(engine, leftW, divH, 0.014f),
            acrylicMi,
            translationMatrix(minX + leftW * 0.5f, floorY + divH * 0.5f, chuteMinZ),
            castShadows = false,
            receiveShadows = false
        )

        // Restrained acrylic corner glare strips just inside the front plane (z = -0.025m)
        val frontGlassMi = acrylicMat.createInstance().apply {
            setParameter("tintColor", Colors.RgbType.SRGB, 0.98f, 0.98f, 1.0f)
            setParameter("baseOpacity", 0.025f)
            setParameter("edgeOpacity", 0.18f)
        }
        materialInstances.add(frontGlassMi)
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.036f, virtualHeight * 0.92f, 0.004f),
            frontGlassMi,
            translationMatrix(-halfW + 0.038f, 0f, -0.025f),
            castShadows = false,
            receiveShadows = false
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.036f, virtualHeight * 0.92f, 0.004f),
            frontGlassMi,
            translationMatrix(+halfW - 0.038f, 0f, -0.025f),
            castShadows = false,
            receiveShadows = false
        )

        // Subtle recessed inner vertical framing pillars at back corners for architectural solidity
        val pillarH = virtualHeight
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.032f, pillarH, 0.032f),
            sageTrimMi,
            translationMatrix(-halfW + 0.018f, 0f, backZ + 0.018f),
            castShadows = false,
            receiveShadows = true
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.032f, pillarH, 0.032f),
            sageTrimMi,
            translationMatrix(+halfW - 0.018f, 0f, backZ + 0.018f),
            castShadows = false,
            receiveShadows = true
        )
    }

    private fun buildDynamicActors() {
        val tm = engine.transformManager
        val steelMi = createCabinetMat(0.84f, 0.85f, 0.87f, roughness = 0.25f, metallic = 0.86f, ao = 0.06f)
        val gantryShellMi = createCabinetMat(0.88f, 0.62f, 0.54f, roughness = 0.42f, ao = 0.15f)
        val rubberTipMi = createCabinetMat(0.85f, 0.44f, 0.39f, roughness = 0.78f, ao = 0.12f)

        // Sliding horizontal gantry bridge rail that follows gantry Z
        gantryBridgeEntity = addDynamicRenderable(
            MeshBuilder.createBox(engine, 0.94f, 0.022f, 0.030f),
            steelMi,
            translationMatrix(0f, railY + 0.02f, -0.5f)
        )

        // Unit-height steel cable cylinder (oriented & scaled dynamically between gantry and hub)
        cableEntity = addDynamicRenderable(
            MeshBuilder.createCylinder(engine, 0.0055f, 1.0f, 12),
            steelMi,
            identityMatrix()
        )

        // Body 0: Gantry Carriage
        bodyRootEntities[NativeClawPhysics.BODY_GANTRY] = addDynamicRenderable(
            MeshBuilder.createBox(engine, 0.13f, 0.052f, 0.11f),
            gantryShellMi,
            identityMatrix()
        )

        // Body 1: Claw Hub
        val hubRoot = createDynamicRoot()
        bodyRootEntities[NativeClawPhysics.BODY_CLAW_HUB] = hubRoot
        addDynamicChild(hubRoot, MeshBuilder.createCylinder(engine, 0.044f, 0.060f, 20), steelMi, identityMatrix())
        addDynamicChild(hubRoot, MeshBuilder.createCylinder(engine, 0.024f, 0.025f, 16), gantryShellMi, translationMatrix(0f, 0.038f, 0f))

        // Bodies 2..4: Three Curved Hinged Prongs (1-to-1 match with Jolt compound shapes!)
        for (i in 0 until 3) {
            val prongRoot = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PRONG_0 + i] = prongRoot

            val upperMat = FloatArray(16)
            Matrix.setIdentityM(upperMat, 0)
            Matrix.translateM(upperMat, 0, 0.036f, -0.056f, 0f)
            Matrix.rotateM(upperMat, 0, 32f, 0f, 0f, 1f)
            addDynamicChild(prongRoot, MeshBuilder.createBox(engine, 0.022f, 0.136f, 0.028f), steelMi, upperMat)

            val lowerMat = FloatArray(16)
            Matrix.setIdentityM(lowerMat, 0)
            Matrix.translateM(lowerMat, 0, 0.056f, -0.162f, 0f)
            Matrix.rotateM(lowerMat, 0, -24f, 0f, 0f, 1f)
            addDynamicChild(prongRoot, MeshBuilder.createBox(engine, 0.026f, 0.116f, 0.034f), rubberTipMi, lowerMat)

            addDynamicChild(
                prongRoot,
                MeshBuilder.createEllipsoid(engine, 0.018f, 0.018f, 0.020f, 12, 16),
                rubberTipMi,
                translationMatrix(0.030f, -0.212f, 0f)
            )
        }

        // Cute shared facial accent materials (button eyes & rosy cheeks)
        val eyeMi = createCabinetMat(0.14f, 0.12f, 0.11f, roughness = 0.18f, ao = 0.0f)
        val cheekMi = createPlushMat(0.95f, 0.68f, 0.68f, sheen = 0.35f, roughness = 0.90f, ao = 0.10f)
        val creamBellyMi = createPlushMat(0.97f, 0.94f, 0.89f, sheen = 0.55f, roughness = 0.92f, ao = 0.20f)

        // Body 5 (Plush 0): Mochi Cat (Dusty Rose Round Ball + Spring Bone Cat Ears)
        run {
            val root = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PLUSH_0] = root
            val roseMi = createPlushMat(0.87f, 0.60f, 0.59f, sheen = 0.62f, roughness = 0.91f, ao = 0.28f)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.114f, 0.094f, 0.114f), roseMi, identityMatrix())
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.074f, 0.056f, 0.036f), creamBellyMi, translationMatrix(0f, -0.022f, 0.088f))
            // Face buttons
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.011f, 0.011f, 0.011f, 10, 14), eyeMi, translationMatrix(-0.038f, 0.024f, 0.104f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.011f, 0.011f, 0.011f, 10, 14), eyeMi, translationMatrix(+0.038f, 0.024f, 0.104f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.016f, 0.010f, 0.008f, 8, 12), cheekMi, translationMatrix(-0.058f, 0.006f, 0.098f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.016f, 0.010f, 0.008f, 8, 12), cheekMi, translationMatrix(+0.058f, 0.006f, 0.098f))
            // Spring-bone ears
            val earL = addSpringChild(root, 0, floatArrayOf(-0.052f, 0.086f, 0.015f), floatArrayOf(0f, 0f, 18f), 0.75f,
                MeshBuilder.createEllipsoid(engine, 0.022f, 0.034f, 0.018f, 10, 14), roseMi)
            val earR = addSpringChild(root, 0, floatArrayOf(+0.052f, 0.086f, 0.015f), floatArrayOf(0f, 0f, -18f), 0.75f,
                MeshBuilder.createEllipsoid(engine, 0.022f, 0.034f, 0.018f, 10, 14), roseMi)
            tm.getInstance(earL); tm.getInstance(earR)
        }

        // Body 6 (Plush 1): Lop-Ear Bunny (Warm Honey Body + Narrow Neck + Long Sage Spring Bone Ears)
        run {
            val root = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PLUSH_1] = root
            val honeyMi = createPlushMat(0.93f, 0.78f, 0.50f, sheen = 0.65f, roughness = 0.91f, ao = 0.28f)
            val sageEarMi = createPlushMat(0.62f, 0.77f, 0.65f, sheen = 0.58f, roughness = 0.92f, ao = 0.24f)
            // Lower torso, narrow neck, round head
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.070f, 0.076f, 0.068f), honeyMi, translationMatrix(0f, -0.055f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.045f, 0.048f, 0.026f), creamBellyMi, translationMatrix(0f, -0.055f, 0.054f))
            addDynamicChild(root, MeshBuilder.createCylinder(engine, 0.034f, 0.042f, 16), honeyMi, translationMatrix(0f, 0.025f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.062f, 0.062f, 0.062f), honeyMi, translationMatrix(0f, 0.086f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.010f, 0.010f, 0.010f, 10, 14), eyeMi, translationMatrix(-0.024f, 0.096f, 0.055f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.010f, 0.010f, 0.010f, 10, 14), eyeMi, translationMatrix(+0.024f, 0.096f, 0.055f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.012f, 0.008f, 0.008f, 8, 12), cheekMi, translationMatrix(0f, 0.082f, 0.060f))
            // Long drooping ears with expressive Spring Bone swing!
            addSpringChild(root, 1, floatArrayOf(-0.072f, 0.060f, -0.01f), floatArrayOf(0f, 0f, 28f), 1.35f,
                MeshBuilder.createEllipsoid(engine, 0.026f, 0.082f, 0.022f, 12, 16), sageEarMi)
            addSpringChild(root, 1, floatArrayOf(+0.072f, 0.060f, -0.01f), floatArrayOf(0f, 0f, -28f), 1.35f,
                MeshBuilder.createEllipsoid(engine, 0.026f, 0.082f, 0.022f, 12, 16), sageEarMi)
        }

        // Body 7 (Plush 2): Chubby Bear (Oat Milk Body + Warm Terracotta Scarf + Stubby Limbs)
        run {
            val root = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PLUSH_2] = root
            val oatMi = createPlushMat(0.88f, 0.82f, 0.72f, sheen = 0.58f, roughness = 0.92f, ao = 0.30f)
            val scarfMi = createPlushMat(0.84f, 0.51f, 0.45f, sheen = 0.45f, roughness = 0.88f, ao = 0.22f)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.078f, 0.086f, 0.076f), oatMi, translationMatrix(0f, -0.032f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.068f, 0.068f, 0.068f), oatMi, translationMatrix(0f, 0.082f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.032f, 0.024f, 0.024f), creamBellyMi, translationMatrix(0f, 0.070f, 0.056f))
            addDynamicChild(root, MeshBuilder.createCylinder(engine, 0.058f, 0.024f, 20), scarfMi, translationMatrix(0f, 0.026f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.010f, 0.010f, 0.010f, 10, 14), eyeMi, translationMatrix(-0.026f, 0.092f, 0.060f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.010f, 0.010f, 0.010f, 10, 14), eyeMi, translationMatrix(+0.026f, 0.092f, 0.060f))
            // 4 stubby limbs
            val armL = FloatArray(16).apply { Matrix.setIdentityM(this, 0); Matrix.translateM(this, 0, -0.084f, 0.002f, 0.018f); Matrix.rotateM(this, 0, 52f, 0f, 0f, 1f) }
            val armR = FloatArray(16).apply { Matrix.setIdentityM(this, 0); Matrix.translateM(this, 0, +0.084f, 0.002f, 0.018f); Matrix.rotateM(this, 0, -52f, 0f, 0f, 1f) }
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.028f, 0.050f, 0.028f, 10, 14), oatMi, armL)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.028f, 0.050f, 0.028f, 10, 14), oatMi, armR)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.030f, 0.044f, 0.032f, 10, 14), oatMi, translationMatrix(-0.044f, -0.108f, 0.025f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.030f, 0.044f, 0.032f, 10, 14), oatMi, translationMatrix(+0.044f, -0.108f, 0.025f))
            // Round bear ears with gentle spring wiggle
            addSpringChild(root, 2, floatArrayOf(-0.052f, 0.136f, 0f), floatArrayOf(0f, 0f, 0f), 0.65f,
                MeshBuilder.createEllipsoid(engine, 0.024f, 0.024f, 0.018f, 10, 14), oatMi)
            addSpringChild(root, 2, floatArrayOf(+0.052f, 0.136f, 0f), floatArrayOf(0f, 0f, 0f), 0.65f,
                MeshBuilder.createEllipsoid(engine, 0.024f, 0.024f, 0.018f, 10, 14), oatMi)
        }

        // Body 8 (Plush 3): Flat Pancake Whale (Misty Slate-Blue Cushion + Spring Bone Tail Fin)
        run {
            val root = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PLUSH_3] = root
            val whaleMi = createPlushMat(0.58f, 0.72f, 0.83f, sheen = 0.56f, roughness = 0.88f, ao = 0.25f)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.162f, 0.036f, 0.138f), whaleMi, identityMatrix())
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.134f, 0.021f, 0.112f), creamBellyMi, translationMatrix(0f, -0.017f, 0.008f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.010f, 0.010f, 0.010f, 10, 14), eyeMi, translationMatrix(-0.078f, 0.008f, 0.110f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.010f, 0.010f, 0.010f, 10, 14), eyeMi, translationMatrix(+0.078f, 0.008f, 0.110f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.014f, 0.007f, 0.008f, 8, 12), cheekMi, translationMatrix(-0.096f, -0.002f, 0.096f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.014f, 0.007f, 0.008f, 8, 12), cheekMi, translationMatrix(+0.096f, -0.002f, 0.096f))
            // Spring-bone flapping tail fin
            addSpringChild(root, 3, floatArrayOf(0f, 0.010f, -0.152f), floatArrayOf(12f, 0f, 0f), 1.25f,
                MeshBuilder.createEllipsoid(engine, 0.068f, 0.015f, 0.050f, 10, 14), whaleMi)
        }
    }

    /**
     * Applies interpolated 120Hz Jolt Physics rigid-body poses and secondary Spring Bone angles.
     */
    fun applyPhysicsSnapshot(snapshotBuffer: FloatArray, springSolver: SpringBoneSolver) {
        val tm = engine.transformManager
        tm.openLocalTransformTransaction()

        for (i in 0 until NativeClawPhysics.BODY_COUNT) {
            val base = i * 7
            val px = snapshotBuffer[base]
            val py = snapshotBuffer[base + 1]
            val pz = snapshotBuffer[base + 2]
            val qx = snapshotBuffer[base + 3]
            val qy = snapshotBuffer[base + 4]
            val qz = snapshotBuffer[base + 5]
            val qw = snapshotBuffer[base + 6]

            composePoseMatrix(px, py, pz, qx, qy, qz, qw, tmpMat)
            val inst = tm.getInstance(bodyRootEntities[i])
            if (inst != 0) tm.setTransform(inst, tmpMat)
        }

        // Slide overhead gantry bridge rail to match gantry Z
        val gx = snapshotBuffer[0]
        val gy = snapshotBuffer[1]
        val gz = snapshotBuffer[2]
        val bridgeInst = tm.getInstance(gantryBridgeEntity)
        if (bridgeInst != 0) {
            Matrix.setIdentityM(tmpMat, 0)
            Matrix.translateM(tmpMat, 0, 0f, railY + 0.02f, gz)
            tm.setTransform(bridgeInst, tmpMat)
        }

        // Dynamically orient & stretch the steel cable from Gantry bottom to Claw Hub top!
        val hx = snapshotBuffer[7]
        val hy = snapshotBuffer[8]
        val hz = snapshotBuffer[9]
        val hqx = snapshotBuffer[10]
        val hqy = snapshotBuffer[11]
        val hqz = snapshotBuffer[12]
        val hqw = snapshotBuffer[13]

        // Rotate Hub local attach offset (0, +0.04, 0) into world space
        val attachHx = hx + 2f * (hqx * hqy - hqw * hqz) * 0.04f
        val attachHy = hy + (1f - 2f * (hqx * hqx + hqz * hqz)) * 0.04f
        val attachHz = hz + 2f * (hqy * hqz + hqw * hqx) * 0.04f
        updateCableTransform(gx, gy - 0.025f, gz, attachHx, attachHy, attachHz)

        // Apply secondary Spring Bone deflections to plush ears & fins
        for (att in springAttachments) {
            val inst = tm.getInstance(att.entity)
            if (inst == 0) continue
            val dx = springSolver.deflectionXDeg(att.plushIndex) * att.gain
            val dz = springSolver.deflectionZDeg(att.plushIndex) * att.gain
            Matrix.setIdentityM(tmpMat, 0)
            Matrix.translateM(tmpMat, 0, att.restPos[0], att.restPos[1], att.restPos[2])
            Matrix.rotateM(tmpMat, 0, att.restRotDeg[0] + dx, 1f, 0f, 0f)
            Matrix.rotateM(tmpMat, 0, att.restRotDeg[1], 0f, 1f, 0f)
            Matrix.rotateM(tmpMat, 0, att.restRotDeg[2] + dz, 0f, 0f, 1f)
            tm.setTransform(inst, tmpMat)
        }

        tm.commitLocalTransformTransaction()
    }

    private fun updateCableTransform(x0: Float, y0: Float, z0: Float, x1: Float, y1: Float, z1: Float) {
        val dx = x1 - x0
        val dy = y1 - y0
        val dz = z1 - z0
        val len = sqrt(dx * dx + dy * dy + dz * dz).coerceAtLeast(0.01f)
        val nx = dx / len
        val ny = dy / len
        val nz = dz / len

        // Rotate unit Y (0, 1, 0) onto (nx, ny, nz)
        Matrix.setIdentityM(tmpMat, 0)
        Matrix.translateM(tmpMat, 0, (x0 + x1) * 0.5f, (y0 + y1) * 0.5f, (z0 + z1) * 0.5f)
        // Cross((0,1,0), (nx,ny,nz)) = (nz, 0, -nx)
        val axisX = nz
        val axisZ = -nx
        val axisLen = sqrt(axisX * axisX + axisZ * axisZ)
        if (axisLen > 1e-4f) {
            val angleDeg = Math.toDegrees(acos(ny.coerceIn(-1f, 1f).toDouble())).toFloat()
            Matrix.rotateM(tmpMat, 0, angleDeg, axisX / axisLen, 0f, axisZ / axisLen)
        } else if (ny < 0f) {
            Matrix.rotateM(tmpMat, 0, 180f, 1f, 0f, 0f)
        }
        Matrix.scaleM(tmpMat, 0, 1f, len, 1f)

        val inst = engine.transformManager.getInstance(cableEntity)
        if (inst != 0) engine.transformManager.setTransform(inst, tmpMat)
    }

    fun destroy() {
        clearStaticGeometry()
        val tm = engine.transformManager
        for (entity in dynamicEntities) {
            scene.removeEntity(entity)
            engine.destroyEntity(entity)
            if (tm.hasComponent(entity)) tm.destroy(entity)
            EntityManager.get().destroy(entity)
        }
        dynamicEntities.clear()
        springAttachments.clear()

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
        iblCubemap?.let {
            engine.destroyTexture(it)
            iblCubemap = null
        }
        for (mi in materialInstances) engine.destroyMaterialInstance(mi)
        materialInstances.clear()
        for (mesh in meshes) mesh.destroy(engine)
        meshes.clear()

        if (::plushMat.isInitialized) engine.destroyMaterial(plushMat)
        if (::acrylicMat.isInitialized) engine.destroyMaterial(acrylicMat)
        if (::cabinetMat.isInitialized) engine.destroyMaterial(cabinetMat)
        if (::depthGridMat.isInitialized) engine.destroyMaterial(depthGridMat)
        if (::bezelMat.isInitialized) engine.destroyMaterial(bezelMat)
    }

    private fun clearStaticGeometry() {
        val tm = engine.transformManager
        for (entity in staticEntities) {
            scene.removeEntity(entity)
            engine.destroyEntity(entity)
            if (tm.hasComponent(entity)) tm.destroy(entity)
            EntityManager.get().destroy(entity)
        }
        staticEntities.clear()
    }

    private fun createPlushMat(
        r: Float, g: Float, b: Float,
        sheen: Float = 0.55f,
        roughness: Float = 0.91f,
        ao: Float = 0.25f
    ): MaterialInstance {
        val mi = plushMat.createInstance().apply {
            setParameter("baseColor", Colors.RgbType.SRGB, r, g, b)
            setParameter("sheenColor", Colors.RgbType.SRGB, sheen, sheen * 0.95f, sheen * 0.88f)
            setParameter("sheenRoughness", 0.52f)
            setParameter("roughness", roughness)
            setParameter("aoStrength", ao)
        }
        materialInstances.add(mi)
        return mi
    }

    private fun createCabinetMat(
        r: Float, g: Float, b: Float,
        emissive: FloatArray = floatArrayOf(0f, 0f, 0f),
        roughness: Float = 0.55f,
        metallic: Float = 0.0f,
        ao: Float = 0.20f
    ): MaterialInstance {
        val mi = cabinetMat.createInstance().apply {
            setParameter("baseColor", Colors.RgbType.SRGB, r, g, b)
            setParameter("emissiveColor", emissive[0], emissive[1], emissive[2])
            setParameter("roughness", roughness)
            setParameter("metallic", metallic)
            setParameter("aoStrength", ao)
        }
        materialInstances.add(mi)
        return mi
    }

    private fun createDynamicRoot(): Int {
        val entity = EntityManager.get().create()
        engine.transformManager.create(entity)
        dynamicEntities.add(entity)
        return entity
    }

    private fun addStaticRenderable(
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
        staticEntities.add(entity)
        return entity
    }

    private fun addDynamicRenderable(
        mesh: MeshBuilder.FilamentMesh,
        mi: MaterialInstance,
        transform: FloatArray
    ): Int {
        meshes.add(mesh)
        val entity = EntityManager.get().create()
        RenderableManager.Builder(1)
            .boundingBox(mesh.boundingBox)
            .geometry(0, RenderableManager.PrimitiveType.TRIANGLES, mesh.vertexBuffer, mesh.indexBuffer, 0, mesh.indexCount)
            .material(0, mi)
            .castShadows(true)
            .receiveShadows(true)
            .culling(true)
            .build(engine, entity)

        val tm = engine.transformManager
        tm.create(entity)
        tm.setTransform(tm.getInstance(entity), transform)
        scene.addEntity(entity)
        dynamicEntities.add(entity)
        return entity
    }

    private fun addDynamicChild(
        parent: Int,
        mesh: MeshBuilder.FilamentMesh,
        mi: MaterialInstance,
        localMatrix: FloatArray
    ): Int {
        val child = addDynamicRenderable(mesh, mi, localMatrix)
        val tm = engine.transformManager
        tm.setParent(tm.getInstance(child), tm.getInstance(parent))
        return child
    }

    private fun addSpringChild(
        parent: Int,
        plushIndex: Int,
        restPos: FloatArray,
        restRotDeg: FloatArray,
        gain: Float,
        mesh: MeshBuilder.FilamentMesh,
        mi: MaterialInstance
    ): Int {
        val mat = FloatArray(16)
        Matrix.setIdentityM(mat, 0)
        Matrix.translateM(mat, 0, restPos[0], restPos[1], restPos[2])
        Matrix.rotateM(mat, 0, restRotDeg[0], 1f, 0f, 0f)
        Matrix.rotateM(mat, 0, restRotDeg[1], 0f, 1f, 0f)
        Matrix.rotateM(mat, 0, restRotDeg[2], 0f, 0f, 1f)
        val child = addDynamicChild(parent, mesh, mi, mat)
        springAttachments.add(SpringAttachment(plushIndex, child, restPos, restRotDeg, gain))
        return child
    }

    private fun composePoseMatrix(
        px: Float, py: Float, pz: Float,
        qx: Float, qy: Float, qz: Float, qw: Float,
        out: FloatArray
    ) {
        val xx = qx * qx
        val yy = qy * qy
        val zz = qz * qz
        val xy = qx * qy
        val xz = qx * qz
        val yz = qy * qz
        val wx = qw * qx
        val wy = qw * qy
        val wz = qw * qz

        out[0] = 1f - 2f * (yy + zz)
        out[1] = 2f * (xy + wz)
        out[2] = 2f * (xz - wy)
        out[3] = 0f

        out[4] = 2f * (xy - wz)
        out[5] = 1f - 2f * (xx + zz)
        out[6] = 2f * (yz + wx)
        out[7] = 0f

        out[8] = 2f * (xz + wy)
        out[9] = 2f * (yz - wx)
        out[10] = 1f - 2f * (xx + yy)
        out[11] = 0f

        out[12] = px
        out[13] = py
        out[14] = pz
        out[15] = 1f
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
