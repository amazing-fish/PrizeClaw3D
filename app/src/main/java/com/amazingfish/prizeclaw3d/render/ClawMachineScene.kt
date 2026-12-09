package com.amazingfish.prizeclaw3d.render

import android.content.res.AssetManager
import android.opengl.Matrix
import com.amazingfish.prizeclaw3d.physics.ClawSnapshotLayout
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
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Self-Contained Floor-Standing Arcade Claw Machine inside a Warm Studio Showcase.
 *
 * Proportioned cleanly to real-world arcade claw cabinet ratios where the front showcase is clearly
 * wider than side depth (`W : D : H = 0.86 : 0.52 : 1.68`, `W : D = 1.65 : 1`) behind the `z = 0`
 * zero-parallax screen plane: recessed toe-kick plinth on a grounded studio floor, waist-high lower
 * cabinet housing the recessed prize retrieval flap & coin door, sleek control deck, 4-post glass
 * showcase, and tall illuminated marquee crown.
 */
class ClawMachineScene(
    private val engine: Engine,
    private val scene: Scene,
    private val assets: AssetManager
) {
    private val staticEntities = ArrayList<Int>()
    private val opticalBenchEntities = ArrayList<Int>()
    private val dynamicEntities = ArrayList<Int>()
    private val lightEntities = ArrayList<Int>()
    private val meshes = ArrayList<MeshBuilder.FilamentMesh>()
    private val materialInstances = ArrayList<MaterialInstance>()
    private var opticalBenchMode = false
    private var currentScaleFactor = 0f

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
    private var aimReticleRingEntity = 0
    private var aimReticleCenterEntity = 0
    private var aimPlumbBeamEntity = 0
    private val aimState = VerticalAimingCalculator.AimingGuideState()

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

    // Strictly sourced from CabinetDimensions (mirrors ClawWorld.h 0.86m x 0.52m x 1.68m front-wide cabinet)
    private val innerW = CabinetDimensions.INNER_WIDTH
    private val outerW = CabinetDimensions.OUTER_WIDTH
    private val minZ = CabinetDimensions.MIN_Z
    private val maxZ = CabinetDimensions.MAX_Z
    private val outerBackZ = CabinetDimensions.OUTER_BACK_Z
    private val outerFrontZ = CabinetDimensions.OUTER_FRONT_Z
    private val floorY = CabinetDimensions.FLOOR_Y
    private val trayY = CabinetDimensions.TRAY_Y
    private val plinthTopY = CabinetDimensions.PLINTH_TOP_Y
    private val studioFloorY = CabinetDimensions.STUDIO_FLOOR_Y
    private val railY = CabinetDimensions.RAIL_Y
    private val ceilY = CabinetDimensions.CEIL_Y
    private val roofTopY = CabinetDimensions.ROOF_TOP_Y
    private val chuteMaxX = CabinetDimensions.CHUTE_MAX_X
    private val chuteMinZ = CabinetDimensions.CHUTE_MIN_Z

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

        // Warm 4000K near-vertical overhead key light casting crisp aiming shadows directly below the claw
        val keyLight = EntityManager.get().create()
        LightManager.Builder(LightManager.Type.DIRECTIONAL)
            .color(1.0f, 0.94f, 0.85f)
            .intensity(105_000f)
            .direction(0.03f, -0.998f, -0.05f)
            .castShadows(true)
            .shadowOptions(
                LightManager.ShadowOptions().apply {
                    mapSize = 2048
                    shadowCascades = 1
                    constantBias = 0.001f
                    normalBias = 0.5f
                    blurWidth = 1.8f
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

    fun rebuildCabinetForAperture(
        virtualWidth: Float,
        virtualHeight: Float,
        scaleFactor: Float = virtualWidth / 0.068f
    ) {
        if (abs(virtualWidth - currentApertureW) < 1e-4f &&
            abs(virtualHeight - currentApertureH) < 1e-4f &&
            abs(scaleFactor - currentScaleFactor) < 1e-3f
        ) {
            return
        }
        clearStaticGeometry()
        currentApertureW = virtualWidth
        currentApertureH = virtualHeight
        currentScaleFactor = scaleFactor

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

        // 2. Cozy Warm Pastel Studio Alcove behind the front-wide cabinet
        // Compact 1.15m backdrop depth keeps the cabinet visually front-dominant without deep-tunnel stretch.
        val studioDepth = 1.15f
        val studioRoomMi = depthGridMat.createInstance().apply {
            setParameter("baseColor", Colors.RgbType.SRGB, 0.92f, 0.88f, 0.83f)
            setParameter("majorLineColor", Colors.RgbType.SRGB, 0.89f, 0.85f, 0.80f)
            setParameter("minorLineColor", Colors.RgbType.SRGB, 0.91f, 0.87f, 0.82f)
            setParameter("majorSpacing", 0.30f)
            setParameter("minorSpacing", 0.15f)
            setParameter("boxDepth", studioDepth)
        }
        materialInstances.add(studioRoomMi)
        addStaticRenderable(
            MeshBuilder.createInteriorTunnelBox(engine, virtualWidth * 2.55f, virtualHeight * 1.65f, studioDepth),
            studioRoomMi,
            identityMatrix(),
            castShadows = false,
            receiveShadows = true
        )

        // Palette & materials
        val studioFloorMi = createCabinetMat(0.84f, 0.79f, 0.73f, roughness = 0.78f, ao = 0.18f)
        val floorMatMi = createCabinetMat(0.76f, 0.70f, 0.63f, roughness = 0.82f, ao = 0.24f)
        val plinthMi = createCabinetMat(0.24f, 0.22f, 0.21f, roughness = 0.65f, ao = 0.30f)
        val creamShellMi = createCabinetMat(0.95f, 0.91f, 0.85f, roughness = 0.50f, ao = 0.18f)
        val terracottaMi = createCabinetMat(0.87f, 0.59f, 0.52f, roughness = 0.48f, ao = 0.20f)
        val sageTrimMi = createCabinetMat(0.68f, 0.78f, 0.70f, roughness = 0.56f, ao = 0.20f)
        val coinDoorMi = createCabinetMat(0.28f, 0.27f, 0.28f, roughness = 0.35f, metallic = 0.55f, ao = 0.25f)
        val darkRecessMi = createCabinetMat(0.22f, 0.20f, 0.19f, roughness = 0.70f, ao = 0.35f)
        val ledGlowMi = createCabinetMat(1.0f, 0.96f, 0.88f, emissive = floatArrayOf(1.7f, 1.45f, 1.10f), roughness = 0.20f, ao = 0f)
        val feltFloorMi = createPlushMat(0.93f, 0.89f, 0.82f, sheen = 0.18f, roughness = 0.94f, ao = 0.15f)
        val trayFloorMi = createCabinetMat(0.74f, 0.70f, 0.66f, roughness = 0.75f, ao = 0.30f)
        val railMetalMi = createCabinetMat(0.82f, 0.81f, 0.79f, roughness = 0.26f, metallic = 0.82f, ao = 0.08f)

        val midZ = 0.5f * (minZ + maxZ)            // -0.44
        val outerDepth = outerFrontZ - outerBackZ   // 0.52 (front-wide W:D = 0.86 : 0.52 = 1.65 : 1)
        val minX = -innerW * 0.5f                   // -0.40
        val maxX = +innerW * 0.5f                   // +0.40
        val chuteMidX = 0.5f * (minX + chuteMaxX)   // -0.28
        val rightFacadeMidX = 0.5f * (chuteMaxX + outerW * 0.5f) // +0.135

        // Grounded Studio Floor & front-wide 1.20m x 0.78m arcade mat strictly behind z = 0
        val studioFloorDepth = studioDepth - 0.02f
        addStaticRenderable(
            MeshBuilder.createBox(engine, 5.20f, 0.04f, studioFloorDepth),
            studioFloorMi,
            translationMatrix(0f, studioFloorY - 0.02f, -0.02f - studioFloorDepth * 0.5f),
            castShadows = false,
            receiveShadows = true
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, 1.20f, 0.006f, 0.78f),
            floorMatMi,
            translationMatrix(0f, studioFloorY + 0.003f, midZ),
            castShadows = false,
            receiveShadows = true
        )

        // 3. Recessed Toe-Kick Plinth (0.82 x 0.08 x 0.48, y in [-0.88, -0.80])
        val plinthH = plinthTopY - studioFloorY
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW - 0.04f, plinthH, outerDepth - 0.04f),
            plinthMi,
            translationMatrix(0f, studioFloorY + plinthH * 0.5f, midZ),
            castShadows = true,
            receiveShadows = true
        )

        // 4. Lower Arcade Console Body (0.86 x 0.74 x 0.52, y in [plinthTopY=-0.80, floorY=-0.06])
        val baseH = floorY - plinthTopY // 0.74
        val baseMidY = 0.5f * (floorY + plinthTopY)
        val wallT = 0.030f

        // Solid bottom structural floor deck
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW, 0.04f, outerDepth),
            creamShellMi,
            translationMatrix(0f, plinthTopY + 0.02f, midZ)
        )
        // Lower prize retrieval tray floor (y = -0.56) + rear/side inner chute bay liner
        addStaticRenderable(
            MeshBuilder.createBox(engine, innerW, 0.036f, maxZ - minZ),
            trayFloorMi,
            translationMatrix(0f, trayY - 0.018f, midZ)
        )
        // Left & Right exterior lower cabinet side panels (compact 0.52m side depth)
        addStaticRenderable(
            MeshBuilder.createBox(engine, wallT, baseH, outerDepth),
            terracottaMi,
            translationMatrix(-outerW * 0.5f + wallT * 0.5f, baseMidY, midZ)
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, wallT, baseH, outerDepth),
            terracottaMi,
            translationMatrix(+outerW * 0.5f - wallT * 0.5f, baseMidY, midZ)
        )
        // Back lower cabinet panel
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW, baseH, wallT),
            terracottaMi,
            translationMatrix(0f, baseMidY, outerBackZ + wallT * 0.5f)
        )
        // Front lower cabinet facade framing the front-left prize retrieval bay (y in [-0.66, -0.26], x in [-0.40, -0.16]):
        val bayBottomY = -0.66f
        val bayTopY = -0.26f
        val frontZ = outerFrontZ - wallT * 0.5f
        // Top apron across full width (y in [-0.26, -0.06])
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW, floorY - bayTopY, wallT),
            terracottaMi,
            translationMatrix(0f, 0.5f * (floorY + bayTopY), frontZ)
        )
        // Bottom kick sill across full width (y in [-0.80, -0.66])
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW, bayBottomY - plinthTopY, wallT),
            terracottaMi,
            translationMatrix(0f, 0.5f * (bayBottomY + plinthTopY), frontZ)
        )
        // Front left corner jamb (x in [-0.43, -0.40], y in [-0.66, -0.26])
        addStaticRenderable(
            MeshBuilder.createBox(engine, wallT, bayTopY - bayBottomY, wallT),
            terracottaMi,
            translationMatrix(-outerW * 0.5f + wallT * 0.5f, 0.5f * (bayTopY + bayBottomY), frontZ)
        )
        // Front right lower facade beside chute bay (x in [-0.16, +0.43], y in [-0.66, -0.26])
        val rightFrontW = (outerW * 0.5f) - chuteMaxX
        addStaticRenderable(
            MeshBuilder.createBox(engine, rightFrontW, bayTopY - bayBottomY, wallT),
            terracottaMi,
            translationMatrix(chuteMaxX + rightFrontW * 0.5f, 0.5f * (bayTopY + bayBottomY), frontZ)
        )
        // Chute bay bezel trim & warm LED light inside retrieval opening
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.256f, 0.018f, 0.040f),
            creamShellMi,
            translationMatrix(chuteMidX, bayTopY - 0.004f, outerFrontZ - 0.008f)
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.20f, 0.014f, 0.018f),
            ledGlowMi,
            translationMatrix(chuteMidX, bayTopY - 0.032f, chuteMinZ + 0.04f),
            castShadows = false,
            receiveShadows = false
        )
        // Front-right coin acceptor & service door assembly
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.28f, 0.38f, 0.012f),
            coinDoorMi,
            translationMatrix(rightFacadeMidX, -0.46f, outerFrontZ + 0.006f)
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.22f, 0.14f, 0.010f),
            darkRecessMi,
            translationMatrix(rightFacadeMidX, -0.37f, outerFrontZ + 0.012f)
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.032f, 0.068f, 0.014f),
            terracottaMi,
            translationMatrix(rightFacadeMidX - 0.05f, -0.37f, outerFrontZ + 0.018f)
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.032f, 0.068f, 0.014f),
            terracottaMi,
            translationMatrix(rightFacadeMidX + 0.05f, -0.37f, outerFrontZ + 0.018f)
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.09f, 0.08f, 0.014f),
            darkRecessMi,
            translationMatrix(rightFacadeMidX, -0.55f, outerFrontZ + 0.014f)
        )

        // Waist-High Sleek Arcade Control Deck (0.06m protrusion -> total side profile 0.58m << 0.86m front width!)
        val deckDepth = 0.060f
        val deckMidZ = outerFrontZ + deckDepth * 0.5f
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW, 0.075f, deckDepth),
            creamShellMi,
            translationMatrix(0f, floorY - 0.0375f, deckMidZ)
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW, 0.018f, 0.010f),
            sageTrimMi,
            translationMatrix(0f, floorY - 0.011f, outerFrontZ + deckDepth + 0.004f)
        )
        // Tactile mini joystick & arcade button on waist control deck
        addStaticRenderable(
            MeshBuilder.createCylinder(engine, 0.008f, 0.044f, 12),
            railMetalMi,
            translationMatrix(-0.08f, floorY + 0.022f, deckMidZ)
        )
        addStaticRenderable(
            MeshBuilder.createEllipsoid(engine, 0.020f, 0.020f, 0.020f, 12, 16),
            terracottaMi,
            translationMatrix(-0.08f, floorY + 0.048f, deckMidZ)
        )
        addStaticRenderable(
            MeshBuilder.createCylinder(engine, 0.024f, 0.016f, 16),
            sageTrimMi,
            translationMatrix(+0.18f, floorY + 0.008f, deckMidZ)
        )

        // 5. Raised Cozy Felt Play Floor (2 slabs matching Jolt exact 0.24m x 0.24m chute cutout!)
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

        // 6. Upper Showcase Chamber (4 slim aluminum corner posts + sage rear wall + glass panels, height = 0.68m)
        val chamberH = ceilY - floorY // 0.68
        val chamberMidY = 0.5f * (ceilY + floorY)
        val pillarSize = 0.034f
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
        // Opaque rear showcase wall with structural depth stripe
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
            translationMatrix(0f, floorY + 0.25f, minZ + 0.008f),
            castShadows = false,
            receiveShadows = true
        )
        // Side gantry rail tracks inside top of chamber
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.018f, 0.020f, maxZ - minZ),
            railMetalMi,
            translationMatrix(-innerW * 0.5f + 0.012f, railY + 0.015f, midZ),
            castShadows = false,
            receiveShadows = true
        )
        addStaticRenderable(
            MeshBuilder.createBox(engine, 0.018f, 0.020f, maxZ - minZ),
            railMetalMi,
            translationMatrix(+innerW * 0.5f - 0.012f, railY + 0.015f, midZ),
            castShadows = false,
            receiveShadows = true
        )

        // 7. Tall Arcade Marquee Lightbox Crown (y in [ceilY=0.62, roofTopY=0.80], height = 0.18m)
        // castShadows = false lets the overhead skylight pass through the illuminated ceiling
        // so the claw hub & 3 prongs cast real vertical aiming shadows onto plushies and felt floor!
        val roofH = roofTopY - ceilY // 0.18
        val roofMidY = 0.5f * (ceilY + roofTopY)
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW, roofH, outerDepth),
            creamShellMi,
            translationMatrix(0f, roofMidY, midZ),
            castShadows = false,
            receiveShadows = true
        )
        // Top cornice crown molding
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW + 0.02f, 0.025f, outerDepth + 0.02f),
            terracottaMi,
            translationMatrix(0f, roofTopY + 0.0125f, midZ),
            castShadows = false,
            receiveShadows = true
        )
        // Tall glowing front marquee lightbox panel
        addStaticRenderable(
            MeshBuilder.createBox(engine, outerW * 0.80f, 0.11f, 0.016f),
            ledGlowMi,
            translationMatrix(0f, roofMidY, outerFrontZ + 0.008f),
            castShadows = false,
            receiveShadows = false
        )
        // Interior overhead showcase LED strip
        addStaticRenderable(
            MeshBuilder.createBox(engine, innerW * 0.82f, 0.016f, 0.028f),
            ledGlowMi,
            translationMatrix(0f, ceilY - 0.012f, maxZ - 0.08f),
            castShadows = false,
            receiveShadows = false
        )

        // 8. Transparent Acrylic Chute Dividers, Retrieval Flap Door & Side/Front Showcase Glass Panels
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
        // Translucent push-flap door inside front-left prize retrieval bay
        addStaticRenderable(
            MeshBuilder.createBox(engine, leftFloorW - 0.012f, 0.28f, 0.008f),
            chuteAcrylicMi,
            translationMatrix(minX + leftFloorW * 0.5f, -0.42f, outerFrontZ - 0.022f),
            castShadows = false,
            receiveShadows = false
        )

        // Left & Right showcase acrylic glass walls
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

        // 9. Optical Bench 50x50x50mm physical metric calibration rig (attached only when bench mode is ON)
        buildOpticalBenchGeometry(virtualWidth, virtualHeight, scaleFactor)
    }

    /**
     * Toggles between normal claw machine showcase and the zero-distraction 50x50x50mm physical
     * Optical Bench calibration rig (Issue #55) without destroying physics state or entities.
     */
    fun setOpticalBenchMode(enabled: Boolean) {
        if (opticalBenchMode == enabled) return
        opticalBenchMode = enabled
        val rm = engine.renderableManager
        if (enabled) {
            for (entity in staticEntities) {
                if (rm.hasComponent(entity)) scene.removeEntity(entity)
            }
            for (entity in dynamicEntities) {
                if (rm.hasComponent(entity)) scene.removeEntity(entity)
            }
            for (entity in opticalBenchEntities) {
                if (rm.hasComponent(entity)) scene.addEntity(entity)
            }
        } else {
            for (entity in opticalBenchEntities) {
                if (rm.hasComponent(entity)) scene.removeEntity(entity)
            }
            for (entity in staticEntities) {
                if (rm.hasComponent(entity)) scene.addEntity(entity)
            }
            for (entity in dynamicEntities) {
                if (rm.hasComponent(entity)) scene.addEntity(entity)
            }
        }
    }

    /**
     * Builds an exact 50.0 x 50.0 x 50.0 mm physical wireframe cube whose front face lies on z = 0
     * (zero-parallax glass plane) with 10 mm physical ruler ticks along X, Y, and Z, plus high-contrast
     * corner fiducials for ruler & second-camera retinal orthoscopy checks.
     */
    private fun buildOpticalBenchGeometry(
        virtualWidth: Float,
        virtualHeight: Float,
        scaleFactor: Float
    ) {
        val edge = OpticalBenchGeometry.virtualCubeEdge(scaleFactor.toDouble())
        val h = edge * 0.5f
        val mm = OpticalBenchGeometry.physicalMetersToVirtual(0.001, scaleFactor.toDouble())

        val backdropMi = createCabinetMat(0.045f, 0.048f, 0.055f, roughness = 0.96f, ao = 0f)
        val frontCyanMi = createCabinetMat(
            0.25f, 0.95f, 1.0f,
            emissive = floatArrayOf(1.1f, 2.4f, 2.8f),
            roughness = 0.25f,
            ao = 0f
        )
        val backAmberMi = createCabinetMat(
            1.0f, 0.62f, 0.20f,
            emissive = floatArrayOf(2.8f, 1.35f, 0.35f),
            roughness = 0.25f,
            ao = 0f
        )
        val strutWhiteMi = createCabinetMat(
            0.94f, 0.95f, 0.97f,
            emissive = floatArrayOf(2.0f, 2.0f, 2.0f),
            roughness = 0.30f,
            ao = 0f
        )
        val depthTickMintMi = createCabinetMat(
            0.40f, 0.95f, 0.65f,
            emissive = floatArrayOf(0.8f, 2.1f, 1.2f),
            roughness = 0.30f,
            ao = 0f
        )

        // Neutral dark backdrop well behind the 50mm cube so bright struts have crisp contrast
        addOpticalBenchRenderable(
            MeshBuilder.createBox(engine, virtualWidth * 4.5f, virtualHeight * 4.5f, 4f * mm),
            backdropMi,
            translationMatrix(0f, 0f, -edge * 2.4f)
        )

        val barT = 1.2f * mm
        val frontDepthT = 0.6f * mm
        val frontZ = -frontDepthT * 0.5f // strictly <= 0 so nothing pokes in front of the OLED glass
        val backZ = -edge

        // 1. Front 50.0 x 50.0 mm zero-parallax square on z = 0 (Cyan)
        addOpticalBenchRenderable(
            MeshBuilder.createBox(engine, edge + barT, barT, frontDepthT),
            frontCyanMi,
            translationMatrix(0f, +h, frontZ)
        )
        addOpticalBenchRenderable(
            MeshBuilder.createBox(engine, edge + barT, barT, frontDepthT),
            frontCyanMi,
            translationMatrix(0f, -h, frontZ)
        )
        addOpticalBenchRenderable(
            MeshBuilder.createBox(engine, barT, edge + barT, frontDepthT),
            frontCyanMi,
            translationMatrix(-h, 0f, frontZ)
        )
        addOpticalBenchRenderable(
            MeshBuilder.createBox(engine, barT, edge + barT, frontDepthT),
            frontCyanMi,
            translationMatrix(+h, 0f, frontZ)
        )

        // 10 mm physical ruler ticks along all 4 front edges (-20, -10, 0, +10, +20 mm)
        val tickW = 0.75f * mm
        val tickLen = 3.8f * mm
        for (k in -2..2) {
            val offset = k * 10f * mm
            val len = if (k == 0) tickLen * 1.35f else tickLen
            // Top & bottom X-ruler ticks (pointing inward)
            addOpticalBenchRenderable(
                MeshBuilder.createBox(engine, tickW, len, frontDepthT),
                frontCyanMi,
                translationMatrix(offset, +h - len * 0.5f, frontZ)
            )
            addOpticalBenchRenderable(
                MeshBuilder.createBox(engine, tickW, len, frontDepthT),
                frontCyanMi,
                translationMatrix(offset, -h + len * 0.5f, frontZ)
            )
            // Left & right Y-ruler ticks (pointing inward)
            addOpticalBenchRenderable(
                MeshBuilder.createBox(engine, len, tickW, frontDepthT),
                frontCyanMi,
                translationMatrix(-h + len * 0.5f, offset, frontZ)
            )
            addOpticalBenchRenderable(
                MeshBuilder.createBox(engine, len, tickW, frontDepthT),
                frontCyanMi,
                translationMatrix(+h - len * 0.5f, offset, frontZ)
            )
        }
        // Center screen-origin crosshair on z = 0 (±5 mm)
        addOpticalBenchRenderable(
            MeshBuilder.createBox(engine, 10f * mm, 0.7f * mm, frontDepthT),
            frontCyanMi,
            translationMatrix(0f, 0f, frontZ)
        )
        addOpticalBenchRenderable(
            MeshBuilder.createBox(engine, 0.7f * mm, 10f * mm, frontDepthT),
            frontCyanMi,
            translationMatrix(0f, 0f, frontZ)
        )

        // 2. Back 50.0 x 50.0 mm square at z = -50.0 mm (Warm Amber) + inner center cross
        addOpticalBenchRenderable(
            MeshBuilder.createBox(engine, edge + barT, barT, barT),
            backAmberMi,
            translationMatrix(0f, +h, backZ)
        )
        addOpticalBenchRenderable(
            MeshBuilder.createBox(engine, edge + barT, barT, barT),
            backAmberMi,
            translationMatrix(0f, -h, backZ)
        )
        addOpticalBenchRenderable(
            MeshBuilder.createBox(engine, barT, edge + barT, barT),
            backAmberMi,
            translationMatrix(-h, 0f, backZ)
        )
        addOpticalBenchRenderable(
            MeshBuilder.createBox(engine, barT, edge + barT, barT),
            backAmberMi,
            translationMatrix(+h, 0f, backZ)
        )
        addOpticalBenchRenderable(
            MeshBuilder.createBox(engine, edge, 0.65f * mm, 0.65f * mm),
            backAmberMi,
            translationMatrix(0f, 0f, backZ)
        )
        addOpticalBenchRenderable(
            MeshBuilder.createBox(engine, 0.65f * mm, edge, 0.65f * mm),
            backAmberMi,
            translationMatrix(0f, 0f, backZ)
        )

        // 3. Four 50.0 mm depth struts (White) + 10 mm intermediate depth ticks (-10..-40 mm, Mint)
        val strutT = 1.0f * mm
        val cornerSigns = arrayOf(-1f to -1f, +1f to -1f, +1f to +1f, -1f to +1f)
        for ((sx, sy) in cornerSigns) {
            val cx = sx * h
            val cy = sy * h
            addOpticalBenchRenderable(
                MeshBuilder.createBox(engine, strutT, strutT, edge),
                strutWhiteMi,
                translationMatrix(cx, cy, -h)
            )
            // 10 mm depth ticks along Z
            for (step in 1..4) {
                val zTick = -step * 10f * mm
                val tLen = 3.2f * mm
                addOpticalBenchRenderable(
                    MeshBuilder.createBox(engine, tLen, tickW, tickW),
                    depthTickMintMi,
                    translationMatrix(cx - sx * tLen * 0.5f, cy, zTick)
                )
                addOpticalBenchRenderable(
                    MeshBuilder.createBox(engine, tickW, tLen, tickW),
                    depthTickMintMi,
                    translationMatrix(cx, cy - sy * tLen * 0.5f, zTick)
                )
            }
            // High-contrast 2.4 mm corner fiducial cubes (Cyan on z=0, Amber on z=-50mm)
            val fidSize = 2.4f * mm
            addOpticalBenchRenderable(
                MeshBuilder.createBox(engine, fidSize, fidSize, frontDepthT * 1.5f),
                frontCyanMi,
                translationMatrix(cx, cy, frontZ)
            )
            addOpticalBenchRenderable(
                MeshBuilder.createBox(engine, fidSize, fidSize, fidSize),
                backAmberMi,
                translationMatrix(cx, cy, backZ)
            )
        }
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
            translationMatrix(0f, railY + 0.015f, 0.5f * (minZ + maxZ))
        )

        // Unit-height steel cable cylinder
        cableEntity = addDynamicRenderable(
            MeshBuilder.createCylinder(engine, 0.0042f, 1.0f, 12),
            steelMi,
            identityMatrix()
        )

        // Vertical aiming drop reticle & plumb sight-line (pre-allocated, zero GC per frame)
        val aimReticleMi = createCabinetMat(
            0.96f, 0.50f, 0.36f,
            emissive = floatArrayOf(0.85f, 0.40f, 0.24f),
            roughness = 0.30f,
            ao = 0f
        )
        val aimBeamMi = createCabinetMat(
            0.98f, 0.80f, 0.58f,
            emissive = floatArrayOf(0.55f, 0.36f, 0.22f),
            roughness = 0.35f,
            ao = 0f
        )
        aimReticleRingEntity = addDynamicRenderable(
            MeshBuilder.createFlatRing(engine, innerRadius = 0.068f, outerRadius = 0.078f, thickness = 0.0028f, segments = 32),
            aimReticleMi,
            identityMatrix(),
            castShadows = false,
            receiveShadows = false
        )
        aimReticleCenterEntity = addDynamicRenderable(
            MeshBuilder.createCylinder(engine, 0.011f, 0.0030f, 16),
            aimReticleMi,
            identityMatrix(),
            castShadows = false,
            receiveShadows = false
        )
        aimPlumbBeamEntity = addDynamicRenderable(
            MeshBuilder.createCylinder(engine, 0.0018f, 1.0f, 8),
            aimBeamMi,
            identityMatrix(),
            castShadows = false,
            receiveShadows = false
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

        // Body 5 (Plush 0): Mochi Cat (Dusty Rose Round Ball + Spring Bone Cat Ears)
        run {
            val root = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PLUSH_0] = root
            val roseMi = createPlushMat(0.87f, 0.60f, 0.59f, sheen = 0.62f, roughness = 0.91f, ao = 0.28f)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.080f, 0.065f, 0.080f), roseMi, identityMatrix())
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.052f, 0.040f, 0.026f), creamBellyMi, translationMatrix(0f, -0.015f, 0.062f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.008f, 0.008f, 0.008f, 10, 14), eyeMi, translationMatrix(-0.026f, 0.017f, 0.073f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.008f, 0.008f, 0.008f, 10, 14), eyeMi, translationMatrix(+0.026f, 0.017f, 0.073f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.011f, 0.007f, 0.006f, 8, 12), cheekMi, translationMatrix(-0.040f, 0.004f, 0.068f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.011f, 0.007f, 0.006f, 8, 12), cheekMi, translationMatrix(+0.040f, 0.004f, 0.068f))
            val earL = addSpringChild(root, 0, floatArrayOf(-0.037f, 0.056f, 0.010f), floatArrayOf(0f, 0f, 18f), 0.75f,
                MeshBuilder.createEllipsoid(engine, 0.015f, 0.023f, 0.013f, 10, 14), roseMi)
            val earR = addSpringChild(root, 0, floatArrayOf(+0.037f, 0.056f, 0.010f), floatArrayOf(0f, 0f, -18f), 0.75f,
                MeshBuilder.createEllipsoid(engine, 0.015f, 0.023f, 0.013f, 10, 14), roseMi)
            tm.getInstance(earL); tm.getInstance(earR)
        }

        // Body 6 (Plush 1): Lop-Ear Bunny (Warm Honey + Narrow Neck + Long Sage Spring Bone Ears)
        run {
            val root = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PLUSH_1] = root
            val honeyMi = createPlushMat(0.93f, 0.78f, 0.50f, sheen = 0.65f, roughness = 0.91f, ao = 0.28f)
            val sageEarMi = createPlushMat(0.62f, 0.77f, 0.65f, sheen = 0.58f, roughness = 0.92f, ao = 0.24f)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.056f, 0.040f, 0.054f), honeyMi, translationMatrix(0f, -0.018f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.035f, 0.027f, 0.018f), creamBellyMi, translationMatrix(0f, -0.018f, 0.042f))
            addDynamicChild(root, MeshBuilder.createCylinder(engine, 0.024f, 0.020f, 16), honeyMi, translationMatrix(0f, 0.015f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.033f, 0.033f, 0.033f), honeyMi, translationMatrix(0f, 0.036f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0065f, 0.0065f, 0.0065f, 10, 14), eyeMi, translationMatrix(-0.013f, 0.041f, 0.029f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0065f, 0.0065f, 0.0065f, 10, 14), eyeMi, translationMatrix(+0.013f, 0.041f, 0.029f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0075f, 0.005f, 0.005f, 8, 12), cheekMi, translationMatrix(0f, 0.034f, 0.032f))
            addSpringChild(root, 1, floatArrayOf(-0.042f, 0.018f, -0.004f), floatArrayOf(0f, 0f, 26f), 1.35f,
                MeshBuilder.createEllipsoid(engine, 0.016f, 0.043f, 0.014f, 12, 16), sageEarMi)
            addSpringChild(root, 1, floatArrayOf(+0.042f, 0.018f, -0.004f), floatArrayOf(0f, 0f, -26f), 1.35f,
                MeshBuilder.createEllipsoid(engine, 0.016f, 0.043f, 0.014f, 12, 16), sageEarMi)
        }

        // Body 7 (Plush 2): Chubby Bear (Oat Milk + Terracotta Scarf + 4 Stubby Limbs)
        run {
            val root = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PLUSH_2] = root
            val oatMi = createPlushMat(0.88f, 0.82f, 0.72f, sheen = 0.58f, roughness = 0.92f, ao = 0.30f)
            val scarfMi = createPlushMat(0.84f, 0.51f, 0.45f, sheen = 0.45f, roughness = 0.88f, ao = 0.22f)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.058f, 0.042f, 0.056f), oatMi, translationMatrix(0f, -0.018f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.034f, 0.034f, 0.034f), oatMi, translationMatrix(0f, 0.036f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.018f, 0.014f, 0.014f), creamBellyMi, translationMatrix(0f, 0.031f, 0.028f))
            addDynamicChild(root, MeshBuilder.createCylinder(engine, 0.036f, 0.014f, 20), scarfMi, translationMatrix(0f, 0.012f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0065f, 0.0065f, 0.0065f, 10, 14), eyeMi, translationMatrix(-0.014f, 0.042f, 0.030f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0065f, 0.0065f, 0.0065f, 10, 14), eyeMi, translationMatrix(+0.014f, 0.042f, 0.030f))
            val armL = FloatArray(16).apply { Matrix.setIdentityM(this, 0); Matrix.translateM(this, 0, -0.055f, -0.002f, 0.012f); Matrix.rotateM(this, 0, 52f, 0f, 0f, 1f) }
            val armR = FloatArray(16).apply { Matrix.setIdentityM(this, 0); Matrix.translateM(this, 0, +0.055f, -0.002f, 0.012f); Matrix.rotateM(this, 0, -52f, 0f, 0f, 1f) }
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.017f, 0.031f, 0.017f, 10, 14), oatMi, armL)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.017f, 0.031f, 0.017f, 10, 14), oatMi, armR)
            val legL = FloatArray(16).apply { Matrix.setIdentityM(this, 0); Matrix.translateM(this, 0, -0.029f, -0.044f, 0.025f); Matrix.rotateM(this, 0, 70f, 1f, 0f, 0f) }
            val legR = FloatArray(16).apply { Matrix.setIdentityM(this, 0); Matrix.translateM(this, 0, +0.029f, -0.044f, 0.025f); Matrix.rotateM(this, 0, 70f, 1f, 0f, 0f) }
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.018f, 0.030f, 0.018f, 10, 14), oatMi, legL)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.018f, 0.030f, 0.018f, 10, 14), oatMi, legR)
            addSpringChild(root, 2, floatArrayOf(-0.026f, 0.064f, 0f), floatArrayOf(0f, 0f, 0f), 0.65f,
                MeshBuilder.createEllipsoid(engine, 0.014f, 0.014f, 0.011f, 10, 14), oatMi)
            addSpringChild(root, 2, floatArrayOf(+0.026f, 0.064f, 0f), floatArrayOf(0f, 0f, 0f), 0.65f,
                MeshBuilder.createEllipsoid(engine, 0.014f, 0.014f, 0.011f, 10, 14), oatMi)
        }

        // Body 8 (Plush 3): Flat Pancake Whale (Misty Slate-Blue + Spring Bone Tail Fin)
        run {
            val root = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PLUSH_3] = root
            val whaleMi = createPlushMat(0.58f, 0.72f, 0.83f, sheen = 0.56f, roughness = 0.88f, ao = 0.25f)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.128f, 0.028f, 0.105f), whaleMi, identityMatrix())
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.104f, 0.016f, 0.085f), creamBellyMi, translationMatrix(0f, -0.013f, 0.006f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0075f, 0.0075f, 0.0075f, 10, 14), eyeMi, translationMatrix(-0.060f, 0.006f, 0.084f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0075f, 0.0075f, 0.0075f, 10, 14), eyeMi, translationMatrix(+0.060f, 0.006f, 0.084f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.011f, 0.0055f, 0.006f, 8, 12), cheekMi, translationMatrix(-0.075f, -0.002f, 0.073f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.011f, 0.0055f, 0.006f, 8, 12), cheekMi, translationMatrix(+0.075f, -0.002f, 0.073f))
            addSpringChild(root, 3, floatArrayOf(0f, 0.006f, -0.114f), floatArrayOf(12f, 0f, 0f), 1.25f,
                MeshBuilder.createEllipsoid(engine, 0.050f, 0.012f, 0.038f, 10, 14), whaleMi)
        }

        // Body 9 (Plush 4): Shiba Loaf (Warm Caramel-Tan Sitting Dog + Cream Belly + Curled Spring Tail & Ears)
        run {
            val root = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PLUSH_4] = root
            val shibaTanMi = createPlushMat(0.86f, 0.64f, 0.39f, sheen = 0.58f, roughness = 0.90f, ao = 0.26f)
            val collarMi = createPlushMat(0.45f, 0.66f, 0.56f, sheen = 0.42f, roughness = 0.86f, ao = 0.18f)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.055f, 0.040f, 0.058f), shibaTanMi, translationMatrix(0f, -0.016f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.038f, 0.028f, 0.022f), creamBellyMi, translationMatrix(0f, -0.018f, 0.042f))
            addDynamicChild(root, MeshBuilder.createCylinder(engine, 0.032f, 0.011f, 18), collarMi, translationMatrix(0f, 0.010f, 0.004f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.033f, 0.033f, 0.033f), shibaTanMi, translationMatrix(0f, 0.032f, 0.010f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.021f, 0.015f, 0.016f), creamBellyMi, translationMatrix(0f, 0.025f, 0.034f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.006f, 0.0045f, 0.005f, 8, 10), eyeMi, translationMatrix(0f, 0.029f, 0.047f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.006f, 0.006f, 0.006f, 10, 14), eyeMi, translationMatrix(-0.013f, 0.037f, 0.038f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.006f, 0.006f, 0.006f, 10, 14), eyeMi, translationMatrix(+0.013f, 0.037f, 0.038f))
            addSpringChild(root, 4, floatArrayOf(0f, -0.015f, -0.054f), floatArrayOf(35f, 0f, 0f), 1.15f,
                MeshBuilder.createEllipsoid(engine, 0.015f, 0.030f, 0.015f, 10, 14), shibaTanMi)
            addSpringChild(root, 4, floatArrayOf(-0.022f, 0.060f, 0.006f), floatArrayOf(0f, 0f, 14f), 0.85f,
                MeshBuilder.createEllipsoid(engine, 0.010f, 0.017f, 0.009f, 10, 14), shibaTanMi)
            addSpringChild(root, 4, floatArrayOf(+0.022f, 0.060f, 0.006f), floatArrayOf(0f, 0f, -14f), 0.85f,
                MeshBuilder.createEllipsoid(engine, 0.010f, 0.017f, 0.009f, 10, 14), shibaTanMi)
        }

        // Body 10 (Plush 5): Octo Star (Soft Lavender-Coral Domed Head + 4 Splayed Tentacles + Spring Crown)
        run {
            val root = createDynamicRoot()
            bodyRootEntities[NativeClawPhysics.BODY_PLUSH_5] = root
            val octoMi = createPlushMat(0.75f, 0.62f, 0.84f, sheen = 0.64f, roughness = 0.89f, ao = 0.24f)
            val tentacleMi = createPlushMat(0.88f, 0.69f, 0.78f, sheen = 0.48f, roughness = 0.86f, ao = 0.22f)
            val starGoldMi = createPlushMat(0.95f, 0.83f, 0.45f, sheen = 0.50f, roughness = 0.85f, ao = 0.16f)
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.056f, 0.044f, 0.056f), octoMi, translationMatrix(0f, 0.014f, 0f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.007f, 0.007f, 0.007f, 10, 14), eyeMi, translationMatrix(-0.020f, 0.018f, 0.051f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.007f, 0.007f, 0.007f, 10, 14), eyeMi, translationMatrix(+0.020f, 0.018f, 0.051f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0095f, 0.006f, 0.005f, 8, 12), cheekMi, translationMatrix(-0.031f, 0.008f, 0.046f))
            addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.0095f, 0.006f, 0.005f, 8, 12), cheekMi, translationMatrix(+0.031f, 0.008f, 0.046f))
            val tentAngles = floatArrayOf(45f, 135f, 225f, 315f)
            for (deg in tentAngles) {
                val rad = Math.toRadians(deg.toDouble()).toFloat()
                val cx = cos(rad) * 0.046f
                val cz = sin(rad) * 0.046f
                val mat = FloatArray(16).apply {
                    Matrix.setIdentityM(this, 0)
                    Matrix.translateM(this, 0, cx, -0.020f, cz)
                    Matrix.rotateM(this, 0, -deg, 0f, 1f, 0f)
                    Matrix.rotateM(this, 0, 74f, 0f, 0f, 1f)
                }
                addDynamicChild(root, MeshBuilder.createEllipsoid(engine, 0.016f, 0.033f, 0.016f, 10, 14), tentacleMi, mat)
            }
            addSpringChild(root, 5, floatArrayOf(0f, 0.057f, 0f), floatArrayOf(0f, 0f, 0f), 1.10f,
                MeshBuilder.createEllipsoid(engine, 0.018f, 0.014f, 0.018f, 10, 14), starGoldMi)
        }
    }

    fun applyPhysicsSnapshot(snapshotBuffer: FloatArray, springSolver: SpringBoneSolver) {
        val tm = engine.transformManager
        tm.openLocalTransformTransaction()

        for (i in 0 until ClawSnapshotLayout.BODY_COUNT) {
            val base = ClawSnapshotLayout.poseOffsetFor(i)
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

        // Update vertical aiming reticle & plumb sight-line directly below claw hub
        val currentPhase = NativeClawPhysics.GamePhase.fromInt(
            snapshotBuffer[ClawSnapshotLayout.IDX_PHASE].toInt()
        )
        VerticalAimingCalculator.compute(hx, hy, hz, currentPhase, aimState)
        val ringInst = tm.getInstance(aimReticleRingEntity)
        val centerInst = tm.getInstance(aimReticleCenterEntity)
        val beamInst = tm.getInstance(aimPlumbBeamEntity)
        if (aimState.visible) {
            if (ringInst != 0) {
                Matrix.setIdentityM(tmpMat, 0)
                Matrix.translateM(tmpMat, 0, aimState.reticleX, aimState.reticleY, aimState.reticleZ)
                Matrix.scaleM(tmpMat, 0, aimState.ringScale, 1f, aimState.ringScale)
                tm.setTransform(ringInst, tmpMat)
            }
            if (centerInst != 0) {
                Matrix.setIdentityM(tmpMat, 0)
                Matrix.translateM(tmpMat, 0, aimState.reticleX, aimState.reticleY, aimState.reticleZ)
                tm.setTransform(centerInst, tmpMat)
            }
            if (beamInst != 0) {
                Matrix.setIdentityM(tmpMat, 0)
                if (aimState.showBeam) {
                    Matrix.translateM(tmpMat, 0, aimState.reticleX, aimState.beamMidY, aimState.reticleZ)
                    Matrix.scaleM(tmpMat, 0, 1f, aimState.beamHeight, 1f)
                } else {
                    Matrix.scaleM(tmpMat, 0, 0f, 0f, 0f)
                }
                tm.setTransform(beamInst, tmpMat)
            }
        } else {
            Matrix.setIdentityM(tmpMat, 0)
            Matrix.scaleM(tmpMat, 0, 0f, 0f, 0f)
            if (ringInst != 0) tm.setTransform(ringInst, tmpMat)
            if (centerInst != 0) tm.setTransform(centerInst, tmpMat)
            if (beamInst != 0) tm.setTransform(beamInst, tmpMat)
        }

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
        for (entity in opticalBenchEntities) {
            scene.removeEntity(entity)
            engine.destroyEntity(entity)
            if (tm.hasComponent(entity)) tm.destroy(entity)
            EntityManager.get().destroy(entity)
        }
        opticalBenchEntities.clear()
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
        if (!opticalBenchMode) {
            scene.addEntity(entity)
        }
        staticEntities.add(entity)
        return entity
    }

    private fun addOpticalBenchRenderable(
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
            .castShadows(false)
            .receiveShadows(false)
            .culling(false)
            .build(engine, entity)

        val tm = engine.transformManager
        tm.create(entity)
        tm.setTransform(tm.getInstance(entity), transform)
        if (opticalBenchMode) {
            scene.addEntity(entity)
        }
        opticalBenchEntities.add(entity)
        return entity
    }

    private fun addDynamicRenderable(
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
        if (!opticalBenchMode) {
            scene.addEntity(entity)
        }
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
