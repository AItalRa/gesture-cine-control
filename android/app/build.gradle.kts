plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

android {
    namespace = "io.github.aitalra.gesturecine"
    compileSdk = 36

    defaultConfig {
        applicationId = "io.github.aitalra.gesturecine"
        minSdk = 29
        targetSdk = 36
        versionCode = 1
        versionName = "0.1.0-path-a"
        // Phones only: the MediaPipe native libraries for x86 emulators would add ~40 MB. Remove the filter
        // to run on an x86_64 emulator.
        ndk {
            abiFilters += listOf("arm64-v8a", "armeabi-v7a")
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    testOptions {
        unitTests.isReturnDefaultValues = true
    }

    lint {
        // The prototype is not published to Google Play; do not fail the build on lint findings.
        abortOnError = false
    }
}

kotlin {
    compilerOptions {
        jvmTarget.set(org.jetbrains.kotlin.gradle.dsl.JvmTarget.JVM_17)
    }
}

dependencies {
    // MediaPipe Tasks (Google Maven). Same task models as src/bench/models.py, downloaded at run time.
    implementation("com.google.mediapipe:tasks-vision:1.2.2")
    implementation("androidx.core:core-ktx:1.17.0")
    implementation("androidx.activity:activity-ktx:1.11.0")
    // "Own phone camera" mode (test without a drone).
    implementation("androidx.camera:camera-core:1.5.1")
    implementation("androidx.camera:camera-camera2:1.5.1")
    implementation("androidx.camera:camera-lifecycle:1.5.1")

    testImplementation("junit:junit:4.13.2")
    // Real org.json for JVM unit tests (android.jar only has stubs).
    testImplementation("org.json:json:20250517")
}
