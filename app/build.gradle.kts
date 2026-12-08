plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

android {
    namespace = "com.amazingfish.prizeclaw3d"
    compileSdk = 35
    ndkVersion = "28.2.13676358"

    defaultConfig {
        applicationId = "com.amazingfish.prizeclaw3d"
        minSdk = 26
        targetSdk = 35
        versionCode = 11
        versionName = "0.7.0-headtrack-optics"

        ndk {
            abiFilters += listOf("arm64-v8a", "armeabi-v7a")
        }

        externalNativeBuild {
            cmake {
                cppFlags += listOf("-std=c++17", "-O3")
                arguments += listOf("-DANDROID_STL=c++_shared")
            }
        }
    }

    externalNativeBuild {
        cmake {
            path = file("src/main/cpp/CMakeLists.txt")
            version = "3.22.1"
        }
    }

    // Stable APK signing (Issue #6): CI release builds inject a persistent keystore via env so
    // every published APK carries the same certificate and upgrades install in place. Local
    // builds without these variables keep the default per-machine Android debug key.
    val stableKeystorePath = System.getenv("PRIZECLAW_KEYSTORE_PATH")?.takeIf { it.isNotBlank() }
    signingConfigs {
        if (stableKeystorePath != null) {
            create("stable") {
                storeFile = file(stableKeystorePath)
                storePassword = System.getenv("PRIZECLAW_KEYSTORE_PASSWORD")
                keyAlias = System.getenv("PRIZECLAW_KEY_ALIAS")
                keyPassword = System.getenv("PRIZECLAW_KEY_PASSWORD")
                enableV1Signing = true
                enableV2Signing = true
            }
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            proguardFiles(
                getDefaultProguardFile("proguard-android-optimize.txt"),
                "proguard-rules.pro"
            )
        }
        debug {
            isDebuggable = true
            if (stableKeystorePath != null) {
                signingConfig = signingConfigs.getByName("stable")
            }
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    kotlinOptions {
        jvmTarget = "17"
    }

    androidResources {
        // Keep Filament .filamat/.ktx and MediaPipe .task uncompressed for zero-copy mmap loading.
        noCompress += listOf("filamat", "ktx", "glb", "task")
    }

    testOptions {
        unitTests.all {
            it.testLogging {
                events("passed", "skipped", "failed")
            }
        }
    }
}

dependencies {
    val filamentVersion = "1.68.5"
    val cameraXVersion = "1.4.2"

    implementation("androidx.core:core-ktx:1.15.0")
    implementation("androidx.appcompat:appcompat:1.7.0")
    implementation("androidx.activity:activity-ktx:1.9.3")
    implementation("androidx.lifecycle:lifecycle-runtime-ktx:2.8.7")

    // Google Filament (Linear + ACES Filmic + PBR Sheen + Vulkan/GLES3)
    implementation("com.google.android.filament:filament-android:$filamentVersion")
    implementation("com.google.android.filament:filament-utils-android:$filamentVersion")

    // CameraX (decoupled 480x640 front-camera analysis pipeline)
    implementation("androidx.camera:camera-core:$cameraXVersion")
    implementation("androidx.camera:camera-camera2:$cameraXVersion")
    implementation("androidx.camera:camera-lifecycle:$cameraXVersion")

    // MediaPipe Tasks Vision (Face Landmarker with Iris landmarks + GPU delegate)
    implementation("com.google.mediapipe:tasks-vision:0.10.35")

    // Unit testing for math, calibration, projection, solver, and 1-Euro/gyro fusion
    testImplementation("junit:junit:4.13.2")
}
