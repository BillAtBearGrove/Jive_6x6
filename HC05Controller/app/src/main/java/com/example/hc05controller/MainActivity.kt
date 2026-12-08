package com.example.hc05controller

import android.os.Bundle
import android.view.WindowManager
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.viewModels
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.ui.graphics.Color
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import com.example.hc05controller.ui.ControllerScreen

class MainActivity : ComponentActivity() {

    private val vm: ControllerViewModel by viewModels()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        // Full-screen, keep screen awake while controlling
        WindowCompat.setDecorFitsSystemWindows(window, false)
        WindowCompat.getInsetsController(window, window.decorView).apply {
            hide(WindowInsetsCompat.Type.systemBars())
            systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
        }
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)

        setContent {
            MaterialTheme(
                colorScheme = darkColorScheme(
                    primary = Color(0xFF4FC3F7),
                    onPrimary = Color(0xFF00222E),
                    secondary = Color(0xFFFFB74D),
                )
            ) {
                ControllerScreen(vm, onExit = { finishAndRemoveTask() })
            }
        }
    }

    // Safety: anything that takes the screen away from the user stops motion.
    override fun onPause() {
        super.onPause()
        vm.onAppPaused()
    }

    override fun onStop() {
        super.onStop()
        vm.onAppStopped()
    }
}
