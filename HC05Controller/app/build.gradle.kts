plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
    id("org.jetbrains.kotlin.plugin.compose")
}

android {
    namespace = "com.example.hc05controller"
    compileSdk = 35

    defaultConfig {
        applicationId = "com.example.hc05controller"
        minSdk = 26
        targetSdk = 35
        versionCode = 1
        versionName = "1.0"
    }

    // Two editions built from the same code. Pick one in Android Studio's "Build Variants" panel.
    // Each has its own app ID, so both can be installed on the phone at the same time.
    flavorDimensions += "edition"
    productFlavors {
        create("generic") {
            dimension = "edition"
            // name "HC-05 Controller", default config: src/main/res
        }
        create("jusslakin") {
            dimension = "edition"
            applicationIdSuffix = ".jusslakin"
            // name "JusSlakin' Joy", default config, icon colour: src/jusslakin/res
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
    kotlinOptions {
        jvmTarget = "17"
    }
    buildFeatures {
        compose = true
    }
}

dependencies {
    val composeBom = platform("androidx.compose:compose-bom:2024.12.01")
    implementation(composeBom)
    implementation("androidx.compose.ui:ui")
    implementation("androidx.compose.foundation:foundation")
    implementation("androidx.compose.material3:material3")
    implementation("androidx.compose.material:material-icons-core")

    implementation("androidx.core:core-ktx:1.15.0")
    implementation("androidx.activity:activity-compose:1.9.3")
    implementation("androidx.lifecycle:lifecycle-viewmodel-compose:2.8.7")
    implementation("org.jetbrains.kotlinx:kotlinx-coroutines-android:1.9.0")
}
