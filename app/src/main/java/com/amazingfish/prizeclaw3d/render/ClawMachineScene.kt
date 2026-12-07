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
import com.google.android.filament.Texture
import com.google.android.filament.utils.KTX1Loader
import java.nio.ByteBuffer
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.sqrt

/**
 * Self-Contained Miniature 3D Claw Machine Diorama inside a Cozy Studio Showcase.
 *
 * The entire miniature machine (~0.72m x 1.12m x 0.66m) stands inside a softly lit studio
 * diorama behind the z = 0 zero-parallax screen plane, with open breathing room on all 4 sides.
 * Moving your head reveals the exterior pastel walls, roof marquee, 4 corner pillars, side glass,
 * hanging 3-prong claw, and occluded plushies with true vanishing-point naked-eye 3D depth.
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
    private var iblCubemap: Texture? = null

    private val bodyRootEntities = IntArray(NativeClawPhysics.BODY_COUNT)
    private var cableEntity = 0
    private var gantryBridgeEntity = 0

    private data class SpringAttachment(
        val plushIndex: Int,
        val entity: Int,
        val restPos: FloatArray,
        val restRotDeg: FloatArray,
        val gain: Float
    )
    private val springAttachments = ArrayList<SpringAttachment>()

    private var currentApertureW = 0f
    private var currentApertureH = 0f
    private val tmpMat = FloatArray(16)

    // Matches CabinetDims in ClawWorld.h exactly (compact hero miniature machine)
    private val innerW = 0.66f     // Inner X: [-0.33, +0.33]
    private val outerW = 0.72f     // Exterior X: [-0.36, +0.36]
    private val minZ = -0.85f      // Inner back wall
    private val maxZ = -0.25f      // Inner front glass
    private val outerBackZ = -0.88f
    private val outerFrontZ = -0.22f
    private val floorY = -0.16f    // Raised play stage floor
    private val trayY = -0.44f     // Lower prize bin floor
    private val baseBottomY = -0.52f
    private val tableY = -0.56f    // Studio table supporting the miniature machine
    private val railY = 0.44f
    private val ceilY = 0.50f
    private val roofTopY = 0.60f
    private val chuteMaxX = -0.11f
    private val chuteMinZ = -0.47f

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

        // Warm 4000K overhead key light casting crisp soft shadows onto plushies & studio table
        val keyLight = EntityManager.get().create()
        LightManager.Builder(LightManager.Type.DIRECTIONAL)
            .color(1.0f, 0.94f, 0.85f)
            .intensity(98_000f)
            .direction(0.24f, -0.88f, -0.41f)
            .castShadows(true)
            .shadowOptions(
                LightManager.ShadowOptions().apply {
                    mapSize = 1024
                    shadowCascades = 1
                    constantBias = 0.002f
                    normalBias = 0.7f
                    blurWidth = 2.4f
                }
            )
            .build(engine, keyLight)
        scene.addEntity(keyLight)
        lightEntities.add(keyLight)

        // Soft lavender-cream fill light from front-left so exterior side walls read with rich 3D shading
        val fillLight = EntityManager.get().create()
        LightManager.Builder(LightManager.Type.DIRECTIONAL)
            .color(0.88f, 0.91f, 0.98f)
            .intensity(26_000f)
            .direction(-0.48f, 0.25f, -0.84f)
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

        // 1. Minimalist Zero-Parallax Window Frame strictly at z = 0 (physical display rim)
        val bezelMi = bezelMat.createInstance().apply {
            setParameter("baseColor", Colors.RgbType.SRGB, 0.94f, 0.90f, 0.85f)
            setParameter("tickColor", Colors.RgbType.SRGB, 0.80f, 0.56f, 0.49f)
            setParameter("tickSpacing", 0.14f)
        }
        materialInstances.add(bezelMi)
        addStaticRenderable(
            MeshBuilder.createZeroParallaxBezel(engine, virtualWidth, virtualHeight, 0.014f),
            bezelMi,
            identityMatrix(),
            castShadows = false,
            receiveShadows = false
        )

        // 2. Cozy Warm Pastel Studio Room Backdrop behind the miniature machine (strong depth separation!)
        val studioRoomMi = depthGridMat.createInstance().apply {
            setParameter("baseColor", Colors.RgbType.SRGB, 0.92f, 0.88f, 0.83f)
            setParameter("majorLineColor", Colors.RgbType.SRGB, 0.82f, 0.77f, 0.72f)
            setParameter("minorLineColor", Colors.RgbType.SRGB, 0.89f, 0.85f, 0.80f)
            setParameter("majorSpacing", 0.30f)
            setParameter("minorSpacing", 0.15f)
            setParameter("boxDepth", 2.05f)
        }
        materialInstances.add(studioRoomMi)
        // Extra-wide studio diorama shell so wide-angle peeking up to ±62° stays cleanly framed inside
        addStaticRenderable(
            MeshBuilder.createInteriorTunnelBox(engine, virtualWidth * 2.55f, virtualHeight * 1.65f, 2.05f),
            studioRoomMi,
            identityMatrix(),
            castShadows = false,
            receiveShadows = true
        )

        // Warm miniature oak/terracotta tabletop platform supporting the claw machine
        val tableMi = createCabinetMat(0.84f, 0.77f, 0.70f, roughness = 0.74f, ao = 0.18f)
        val tableMatRimMi = createCabinetMat(0.75f, 0.67f, 0.60f, roughness = 0.78f, ao = 0.24f)
        // Tabletop spans z = -1.65 .. -0.03 so nothing crosses the z = 0 window plane
        // (anything in front of z = 0 would be cut by the physical screen frame).
        addStaticRenderable(
            MeshBuilder.createBox(engine, 2.20f, 0.05f, 1.62f),
            tableMi,
            translationMatrix(0f, tableY - 0.025f, -0.84f),
            castShadows = false,
            receiveShadows = true
        )
        // Subtle front tabletop trim edge, kept strictly behind z = 0 (spans z = -0.035 .. -0.01)
        addStaticRenderable(
            MeshBuilder.createBox(engine, 2.20f, 0.052f, 0.025f),
            tableMatRimMi,
            translationMatrix(0f, tableY - 0.025f, -0.0225f),
            castShadows = false,
            receiveShadows = true
        )

        // === HERO SELF-CONTAINED MINIATURE CLAW MACHINE CABINET ===
        val creamShellMi = createCabinetMat(0.95f, 0.91f, 0.85f, roughness = 0.52f, ao = 0.18f)
        val terracottaMi = createCabinetMat(0.87f, 0.59f, 0.52f, roughness = 0.48f, ao = 0.20f)
        val sageTrimMi = createCabinetMat(0.68f, 0.78f, 0.70f, roughness = 0.58f, ao = 0.20f)
        val woodFootMi = createCabinetMat(0.64f, 0.49f, 0.39f, roughness = 0.70f, ao = 0.25f)
        val ledGlowMi = createCabinetMat(1.0f, 0.96f, 0.88f, emissive = floatArrayOf(1.7f, 1.45f, 1.10f), roughness = 0.20f, ao = 0f)
        val feltFloorMi = createPlushMat(0.93f, 0.89f, 0.82f, sheen = 0.18f, roughness = 0.94f, ao = 0.15f)
        val trayFloorMi = createCabinetMat(0.74f, 0.70f, 0.66f, roughness = 0.75f, ao = 0.30f)
        val railMetalMi = createCabinetMat(0.82f, 0.81f, 0.79f, roughness = 0.28f, metallic = 0.80f, ao = 0.08f)

        val midZ = 0.5f * (minZ + maxZ)        // -0.55
        val outerDepth = outerFrontZ - outerBackZ // 0.66
        val minX = -innerW * 0.5f              // -0.33
        val maxX = +innerW * 0.5f              // +0.33

        // 3. Four Cute Wooden Peg Feet elevating cabinet off tabletop
        val footOffsets = arrayOf(
            floatArrayOf(-0.29f, -0.29f),
            floatArrayOf(+0.29f, -0.29f),
            floatArrayOf(-0.29f, -0.81f),
            floatArrayOf(+0.29f, -0.81f)
        )
        for (fo in footOffsets) {
            addStaticRenderable(
                MeshBuilder.createCylinder(engine, 0.032f, 0.042f, 16),
                woodFootMi,
                translationMatrix(fo[0], tableY + 0.021f, fo[1]),
                castShadows = true,
                receiveShadows = true
            )
        }

        // 4. Lower Arcade Console Base (y in [baseBottomY=-0.52, floorY=-0.16])
        val baseH = floorY - baseBottomY // 0.36
        val baseMidY = 0.5f * (floorY + baseBottomY)

        // Solid bottom deck slab
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW, 0.04f, outerDepth),
            creamShellMi,
            translationMatrix(0f, baseBottomY + 0.02f, midZ)
        )
        // Lower prize bin floor (visible inside open front-left window!)
        addStaticRenderable(
            MeshBuilder.createBox(engine, innerW, 0.035f, maxZ - minZ),
            trayFloorMi,
            translationMatrix(0f, trayY - 0.017f, midZ)
        )
        // Left & Right exterior pastel base side panels (clearly visible when viewing from ±30°!)
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.032f, baseH, outerDepth),
            terracottaMi,
            translationMatrix(-outerW * 0.5f + 0.016f, baseMidY, midZ)
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.032f, baseH, outerDepth),
            terracottaMi,
            translationMatrix(+outerW * 0.5f - 0.016f, baseMidY, midZ)
        )
        // Back base panel
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW, baseH, 0.032f),
            terracottaMi,
            translationMatrix(0f, baseMidY, outerBackZ + 0.016f)
        )
        // Front right base panel (leaving front-left prize retrieval window OPEN!)
        val rightBaseW = (outerW * 0.5f) - chuteMaxX
        addStaticRenderable(
            MeshBuilder.createBox(engine, rightBaseW, baseH, 0.032f),
            terracottaMi,
            translationMatrix(chuteMaxX + rightBaseW * 0.5f, baseMidY, outerFrontZ - 0.016f)
        )
        // Decorative cream arcade control ledge + miniature physical joystick & drop button on front console!
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW + 0.02f, 0.045f, 0.095f),
            creamShellMi,
            translationMatrix(0f, floorY - 0.022f, outerFrontZ + 0.032f)
        )
        // Mini decorative joystick & red button on front right ledge (awesome foreground 3D detail!)
        addStaticRenderable(
            MeshBuilder.createCylinder(engine, 0.009f, 0.045f, 12),
            railMetalMi,
            translationMatrix(0.06f, floorY + 0.02f, outerFrontZ + 0.045f)
        )
        addStaticRenderable(
            MeshBuilder.createEllipsoid(engine, 0.022f, 0.022f, 0.022f, 12, 16),
            terracottaMi,
            translationMatrix(0.06f, floorY + 0.048f, outerFrontZ + 0.045f)
        )
        addStaticRenderable(
            MeshBuilder.createCylinder(engine, 0.026f, 0.016f, 16),
            sageTrimMi,
            translationMatrix(0.19f, floorY + 0.008f, outerFrontZ + 0.045f)
        )
        // Warm glow light inside front-left prize retrieval bin
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.18f, 0.012f, 0.016f),
            ledGlowMi,
            translationMatrix(-0.22f, floorY - 0.055f, chuteMinZ + 0.03f),
            castShadows = false,
            receiveShadows = false
        )

        // 5. Raised Cozy Felt Play Floor (2 slabs matching Jolt exact chute cutout!)
        val slabT = 0.040f
        val rightFloorW = maxX - chuteMaxX
        addStaticRenderable(
            MeshBuilder.createBox(engine, rightFloorW, slabT, maxZ - minZ),
            feltFloorMi,
            translationMatrix(chuteMaxX + rightFloorW * 0.5f, floorY - slabT * 0.5f, midZ),
            castShadows = false,
            receiveShadows = true
        )
        val leftFloorW = chuteMaxX - minX
        val backFloorD = chuteMinZ - minZ
        addStaticRenderable(
            MeshBuilder.createBox(engine, leftFloorW, slabT, backFloorD),
            feltFloorMi,
            translationMatrix(minX + leftFloorW * 0.5f, floorY - slabT * 0.5f, minZ + backFloorD * 0.5f),
            castShadows = false,
            receiveShadows = true
        )

        // 6. Upper Showcase Chamber (4 corner pastel pillars + sage rear wall + transparent acrylic glass!)
        val chamberH = ceilY - floorY // 0.66
        val chamberMidY = 0.5f * (ceilY + floorY)
        val pillarSize = 0.036f
        val pillarCoords = arrayOf(
            floatArrayOf(-outerW * 0.5f + pillarSize * 0.5f, outerFrontZ - pillarSize * 0.5f),
            floatArrayOf(+outerW * 0.5f - pillarSize * 0.5f, outerFrontZ - pillarSize * 0.5f),
            floatArrayOf(-outerW * 0.5f + pillarSize * 0.5f, outerBackZ + pillarSize * 0.5f),
            floatArrayOf(+outerW * 0.5f - pillarSize * 0.5f, outerBackZ + pillarSize * 0.5f)
        )
        for (pc in pillarCoords) {
            addStaticRenderable(
                MeshBuilder.createBox(engine, pillarSize, chamberH, pillarSize),
                creamShellMi,
                translationMatrix(pc[0], chamberMidY, pc[1])
            )
        }
        // Cozy sage pastel rear wall of showcase (with subtle horizontal molding stripe for depth reference!)
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW - 0.02f, chamberH, 0.024f),
            sageTrimMi,
            translationMatrix(0f, chamberMidY, outerBackZ + 0.012f),
            castShadows = true,
            receiveShadows = true
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, innerW, 0.028f, 0.012f),
            creamShellMi,
            translationMatrix(0f, floorY + 0.24f, minZ + 0.008f),
            castShadows = false,
            receiveShadows = true
        )
        // Side gantry rail tracks inside top of chamber
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.018f, 0.020f, maxZ - minZ),
            railMetalMi,
            translationMatrix(-innerW * 0.5f + 0.012f, railY + 0.015f, midZ)
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.018f, 0.020f, maxZ - minZ),
            railMetalMi,
            translationMatrix(+innerW * 0.5f - 0.012f, railY + 0.015f, midZ)
        )

        // 7. Retro Cozy Roof Canopy & Glowing Marquee Crown (y in [ceilY=0.50, roofTopY=0.60])
        val roofH = roofTopY - ceilY // 0.10
        val roofMidY = 0.5f * (ceilY + roofTopY)
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW + 0.024f, roofH, outerDepth + 0.024f),
            creamShellMi,
            translationMatrix(0f, roofMidY, midZ)
        )
        // Terracotta top accent crown
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW - 0.04f, 0.026f, outerDepth - 0.04f),
            terracottaMi,
            translationMatrix(0f, roofTopY + 0.013f, midZ)
        )
        // Glowing warm pastel front marquee sign panel
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW * 0.72f, 0.056f, 0.016f),
            ledGlowMi,
            translationMatrix(0f, roofMidY, outerFrontZ + 0.016f),
            castShadows = false,
            receiveShadows = false
        )
        // Interior overhead LED strip illuminating plushies
        addStaticRenderable(
            MeshBuilder.createBox(engine, innerW * 0.82f, 0.016f, 0.028f),
            ledGlowMi,
            translationMatrix(0f, ceilY - 0.012f, maxZ - 0.08f),
            castShadows = false,
            receiveShadows = false
        )

        // 8. Transparent Acrylic Glass Chute Dividers & Side/Front Showcase Glass Panels
        val chuteAcrylicMi = acrylicMat.createInstance().apply {
            setParameter("tintColor", Colors.RgbType.SRGB, 0.94f, 0.97f, 0.99f)
            setParameter("baseOpacity", 0.09f)
            setParameter("edgeOpacity", 0.30f)
        }
        materialInstances.add(chuteAcrylicMi)

        val divH = 0.11f
        val chuteD = maxZ - chuteMinZ
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.012f, divH, chuteD),
            chuteAcrylicMi,
            translationMatrix(chuteMaxX, floorY + divH * 0.5f, chuteMinZ + chuteD * 0.5f),
            castShadows = false,
            receiveShadows = false
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, leftFloorW, divH, 0.012f),
            chuteAcrylicMi,
            translationMatrix(minX + leftFloorW * 0.5f, floorY + divH * 0.5f, chuteMinZ),
            castShadows = false,
            receiveShadows = false
        )

        // Left & Right showcase acrylic glass walls (crystal clear straight through, delicate Fresnel rim!)
        val showcaseGlassMi = acrylicMat.createInstance().apply {
            setParameter("tintColor", Colors.RgbType.SRGB, 0.97f, 0.98f, 1.0f)
            setParameter("baseOpacity", 0.04f)
            setParameter("edgeOpacity", 0.22f)
        }
        materialInstances.add(showcaseGlassMi)
        val glassW = outerW - pillarSize * 2f
        val glassD = outerDepth - pillarSize * 2f
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.008f, chamberH - 0.01f, glassD),
            showcaseGlassMi,
            translationMatrix(-outerW * 0.5f + 0.016f, chamberMidY, midZ),
            castShadows = false,
            receiveShadows = false
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.008f, chamberH - 0.01f, glassD),
            showcaseGlassMi,
            translationMatrix(+outerW * 0.5f - 0.016f, chamberMidY, midZ),
            castShadows = false,
            receiveShadows = false
        )
        // Ultra-clear front acrylic pane with restrained edge reflection
        val frontGlassMi = acrylicMat.createInstance().apply {
            setParameter("tintColor", Colors.RgbType.SRGB, 0.98f, 0.99f, 1.0f)
            setParameter("baseOpacity", 0.02f)
            setParameter("edgeOpacity", 0.16f)
        }
        materialInstances.add(frontGlassMi)
        addStaticRenderable(
            MeshBuilder.createBox(engine, glassW, chamberH - 0.01f, 0.006f),
            frontGlassMi,
            translationMatrix(0f, chamberMidY, outerFrontZ - 0.014f),
            castShadows = false,
            receiveShadows = false
        )
    }

    private fun buildDynamicActors() {
        val tm = engine.transformManager
        val steelMi = createCabinetMat(0.84f, 0.85f, 0.87f, roughness = 0.24f, metallic = 0.86f, ao = 0.06f)
        val gantryShellMi = createCabinetMat(0.88f, 0.60f, 0.52f, roughness = 0.42f, ao = 0.15f)
        val rubberTipMi = createCabinetMat(0.85f, 0.43f, 0.38f, roughness = 0.78f, ao = 0.12f)

        // Sliding horizontal gantry bridge rail
        gantryBridgeEntity = addDynamicRenderable(
            MeshBuilder.createBox(engine, innerW - 0.02f, 0.016f, 0.022f),
            steelMi,
            translationMatrix(0f, railY + 0.015f, -0.55f)
        )

        // Unit-height steel cable cylinder
        cableEntity = addDynamicRenderable(
            MeshBuilder.createCylinder(engine, 0.0042f, 1.0f, 12),
            steelMi,
            identityMatrix()
        )

        // Body 0: Gantry Carriage
        bodyRootEntities[NativeClawPhysics.BODY_GANTRY] = addDynamicRenderable(
            MeshBuilder.createBox(engine, 0.096f, 0.036f, 0.084f),
            gantryShellMi,
            identityMatrix()
        )

        // Body 1: Claw Hub (0.75x scale matching ClawWorld.cpp)
        val hubRoot = createDynamicRoot()
        bodyRootEntities[NativeClawPhysics.BODY_CLAW_HUB] = hubRoot
        addDynamicChild(hubRoot, MeshBuilder.createCylinder(engine, 0.033f, 0.044f, 20), steelMi, identityMatrix())
        addDynamicChild(hubRoot, MeshBuilder.createCylinder(engine, 0.018f, 0.019f, 16), gantryShellMi, translationMatrix(0f, 0.028f, 0f))

        // Bodies 2..4: Three Curved Hinged Prongs (1-to-1 match with Jolt 0.75x compound shapes!)
        for (i in 0 until 3) {
            val prongRoot = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PRONG_0 + i] = prongRoot

            val upperMat = FloatArray(16)
            Matrix.setIdentityM(upperMat, 0)
            Matrix.translateM(upperMat, 0, 0.027f, -0.042f, 0f)
            Matrix.rotateM(upperMat, 0, 32f, 0f, 0f, 1f)
            addDynamicChild(prongRoot, MeshBuilder.createBox(engine, 0.017f, 0.102f, 0.022f), steelMi, upperMat)

            val lowerMat = FloatArray(16)
            Matrix.setIdentityM(lowerMat, 0)
            Matrix.translateM(lowerMat, 0, 0.042f, -0.121f, 0f)
            Matrix.rotateM(lowerMat, 0, -24f, 0f, 0f, 1f)
            addDynamicChild(prongRoot, MeshBuilder.createBox(engine, 0.020f, 0.088f, 0.028f), rubberTipMi, lowerMat)

            addDynamicChild(
                prongRoot,
                MeshBuilder.createEllipsoid(engine, 0.014f, 0.014f, 0.015f, 12, 16),
                rubberTipMi,
                translationMatrix(0.022f, -0.159f, 0f)
            )
        }

        val eyeMi = createCabinetMat(0.14f, 0.12f, 0.11f, roughness = 0.18f, ao = 0.0f)
        val cheekMi = createPlushMat(0.95f, 0.68f, 0.68f, sheen = 0.35f, roughness = 0.90f, ao = 0.10f)
        val creamBellyMi = createPlushMat(0.97f, 0.94f, 0.89f, sheen = 0.55f, roughness = 0.92f, ao = 0.20f)

        // Body 5 (Plush 0): Mochi Cat (0.75x Dusty Rose Round Ball + Spring Bone Cat Ears)
        run {
            val root = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PLUSH_0] = root
            val roseMi = createPlushMat(0.87f, 0.60f, 0.59f, sheen = 0.62f, roughness = 0.91f, ao = 0.28f)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.085f, 0.070f, 0.085f), roseMi, identityMatrix())
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.055f, 0.042f, 0.027f), creamBellyMi, translationMatrix(0f, -0.016f, 0.066f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0085f, 0.0085f, 0.0085f, 10, 14), eyeMi, translationMatrix(-0.028f, 0.018f, 0.078f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0085f, 0.0085f, 0.0085f, 10, 14), eyeMi, translationMatrix(+0.028f, 0.018f, 0.078f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.012f, 0.0075f, 0.006f, 8, 12), cheekMi, translationMatrix(-0.043f, 0.004f, 0.073f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.012f, 0.0075f, 0.006f, 8, 12), cheekMi, translationMatrix(+0.043f, 0.004f, 0.073f))
            val earL = addSpringChild(root, 0, floatArrayOf(-0.039f, 0.064f, 0.011f), floatArrayOf(0f, 0f, 18f), 0.75f,
                MeshBuilder.createEllipsoid(engine, 0.017f, 0.026f, 0.014f, 10, 14), roseMi)
            val earR = addSpringChild(root, 0, floatArrayOf(+0.039f, 0.064f, 0.011f), floatArrayOf(0f, 0f, -18f), 0.75f,
                MeshBuilder.createEllipsoid(engine, 0.017f, 0.026f, 0.014f, 10, 14), roseMi)
            tm.getInstance(earL); tm.getInstance(earR)
        }

        // Body 6 (Plush 1): Lop-Ear Bunny (0.75x Warm Honey + Narrow Neck + Long Sage Spring Bone Ears)
        run {
            val root = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PLUSH_1] = root
            val honeyMi = createPlushMat(0.93f, 0.78f, 0.50f, sheen = 0.65f, roughness = 0.91f, ao = 0.28f)
            val sageEarMi = createPlushMat(0.62f, 0.77f, 0.65f, sheen = 0.58f, roughness = 0.92f, ao = 0.24f)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.052f, 0.057f, 0.051f), honeyMi, translationMatrix(0f, -0.041f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.034f, 0.036f, 0.020f), creamBellyMi, translationMatrix(0f, -0.041f, 0.041f))
            addDynamicChild(root, MeshBuilder.createCylinder(engine, 0.026f, 0.032f, 16), honeyMi, translationMatrix(0f, 0.019f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.047f, 0.047f, 0.047f), honeyMi, translationMatrix(0f, 0.065f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0075f, 0.0075f, 0.0075f, 10, 14), eyeMi, translationMatrix(-0.018f, 0.072f, 0.042f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0075f, 0.0075f, 0.0075f, 10, 14), eyeMi, translationMatrix(+0.018f, 0.072f, 0.042f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.009f, 0.006f, 0.006f, 8, 12), cheekMi, translationMatrix(0f, 0.062f, 0.046f))
            addSpringChild(root, 1, floatArrayOf(-0.054f, 0.045f, -0.008f), floatArrayOf(0f, 0f, 28f), 1.35f,
                MeshBuilder.createEllipsoid(engine, 0.020f, 0.062f, 0.017f, 12, 16), sageEarMi)
            addSpringChild(root, 1, floatArrayOf(+0.054f, 0.045f, -0.008f), floatArrayOf(0f, 0f, -28f), 1.35f,
                MeshBuilder.createEllipsoid(engine, 0.020f, 0.062f, 0.017f, 12, 16), sageEarMi)
        }

        // Body 7 (Plush 2): Chubby Bear (0.75x Oat Milk + Terracotta Scarf + 4 Stubby Limbs)
        run {
            val root = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PLUSH_2] = root
            val oatMi = createPlushMat(0.88f, 0.82f, 0.72f, sheen = 0.58f, roughness = 0.92f, ao = 0.30f)
            val scarfMi = createPlushMat(0.84f, 0.51f, 0.45f, sheen = 0.45f, roughness = 0.88f, ao = 0.22f)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.058f, 0.065f, 0.057f), oatMi, translationMatrix(0f, -0.024f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.051f, 0.051f, 0.051f), oatMi, translationMatrix(0f, 0.062f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.024f, 0.018f, 0.018f), creamBellyMi, translationMatrix(0f, 0.053f, 0.042f))
            addDynamicChild(root, MeshBuilder.createCylinder(engine, 0.044f, 0.018f, 20), scarfMi, translationMatrix(0f, 0.020f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0075f, 0.0075f, 0.0075f, 10, 14), eyeMi, translationMatrix(-0.020f, 0.070f, 0.045f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0075f, 0.0075f, 0.0075f, 10, 14), eyeMi, translationMatrix(+0.020f, 0.070f, 0.045f))
            val armL = FloatArray(16).apply { Matrix.setIdentityM(this, 0); Matrix.translateM(this, 0, -0.063f, 0.002f, 0.014f); Matrix.rotateM(this, 0, 52f, 0f, 0f, 1f) }
            val armR = FloatArray(16).apply { Matrix.setIdentityM(this, 0); Matrix.translateM(this, 0, +0.063f, 0.002f, 0.014f); Matrix.rotateM(this, 0, -52f, 0f, 0f, 1f) }
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.021f, 0.038f, 0.021f, 10, 14), oatMi, armL)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.021f, 0.038f, 0.021f, 10, 14), oatMi, armR)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.022f, 0.033f, 0.024f, 10, 14), oatMi, translationMatrix(-0.033f, -0.081f, 0.019f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.022f, 0.033f, 0.024f, 10, 14), oatMi, translationMatrix(+0.033f, -0.081f, 0.019f))
            addSpringChild(root, 2, floatArrayOf(-0.039f, 0.102f, 0f), floatArrayOf(0f, 0f, 0f), 0.65f,
                MeshBuilder.createEllipsoid(engine, 0.018f, 0.018f, 0.014f, 10, 14), oatMi)
            addSpringChild(root, 2, floatArrayOf(+0.039f, 0.102f, 0f), floatArrayOf(0f, 0f, 0f), 0.65f,
                MeshBuilder.createEllipsoid(engine, 0.018f, 0.018f, 0.014f, 10, 14), oatMi)
        }

        // Body 8 (Plush 3): Flat Pancake Whale (0.75x Misty Slate-Blue + Spring Bone Tail Fin)
        run {
            val root = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PLUSH_3] = root
            val whaleMi = createPlushMat(0.58f, 0.72f, 0.83f, sheen = 0.56f, roughness = 0.88f, ao = 0.25f)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.122f, 0.028f, 0.104f), whaleMi, identityMatrix())
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.100f, 0.016f, 0.084f), creamBellyMi, translationMatrix(0f, -0.013f, 0.006f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0075f, 0.0075f, 0.0075f, 10, 14), eyeMi, translationMatrix(-0.058f, 0.006f, 0.083f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0075f, 0.0075f, 0.0075f, 10, 14), eyeMi, translationMatrix(+0.058f, 0.006f, 0.083f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.011f, 0.0055f, 0.006f, 8, 12), cheekMi, translationMatrix(-0.072f, -0.002f, 0.072f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.011f, 0.0055f, 0.006f, 8, 12), cheekMi, translationMatrix(+0.072f, -0.002f, 0.072f))
            addSpringChild(root, 3, floatArrayOf(0f, 0.008f, -0.114f), floatArrayOf(12f, 0f, 0f), 1.25f,
                MeshBuilder.createEllipsoid(engine, 0.051f, 0.012f, 0.038f, 10, 14), whaleMi)
        }
    }

    fun applyPhysicsSnapshot(snapshotBuffer: FloatArray, springSolver: SpringBoneSolver) {
        val tm = engine.transformManager
        tm.openLocalTransformTransaction()

        for (i in 0 until NativeClawPhysics.BODY_COUNT) {
            val base = i * 7
            composePoseMatrix(
                snapshotBuffer[base],
                snapshotBuffer[base + 1],
                snapshotBuffer[base + 2],
                snapshotBuffer[base + 3],
                snapshotBuffer[base + 4],
                snapshotBuffer[base + 5],
                snapshotBuffer[base + 6],
                tmpMat
            )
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
            Matrix.translateM(tmpMat, 0, 0f, railY + 0.015f, gz)
            tm.setTransform(bridgeInst, tmpMat)
        }

        // Dynamically orient & stretch steel cable from Gantry bottom to Claw Hub top
        val hx = snapshotBuffer[7]
        val hy = snapshotBuffer[8]
        val hz = snapshotBuffer[9]
        val hqx = snapshotBuffer[10]
        val hqy = snapshotBuffer[11]
        val hqz = snapshotBuffer[12]
        val hqw = snapshotBuffer[13]

        val attachHx = hx + 2f * (hqx * hqy - hqw * hqz) * 0.030f
        val attachHy = hy + (1f - 2f * (hqx * hqx + hqz * hqz)) * 0.030f
        val attachHz = hz + 2f * (hqy * hqz + hqw * hqx) * 0.030f
        updateCableTransform(gx, gy - 0.020f, gz, attachHx, attachHy, attachHz)

        // Apply secondary Spring Bone deflections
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

        Matrix.setIdentityM(tmpMat, 0)
        Matrix.translateM(tmpMat, 0, (x0 + x1) * 0.5f, (y0 + y1) * 0.5f, (z0 + z1) * 0.5f)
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
