# Keep all SDL2 Java <-> JNI entry points intact in release builds
-keep class org.libsdl.app.** { *; }
-keep class com.vsvs11.orbitsim.** { *; }
-dontwarn org.libsdl.app.**
