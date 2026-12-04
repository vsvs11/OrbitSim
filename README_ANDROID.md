# OrbitSim — Android SDK Build via GitHub Actions

## Как собрать APK через GitHub Actions
1. Распакуй архив `orbitsim_android_github.zip` в корень своего репозитория на GitHub (сохранив скрытую папку `.github/workflows/android-build.yml`, `android/` и `orbitsim/`).
2. Сделай `git add . && git commit -m "Add Android Vulkan port" && git push`.
3. Перейди во вкладку **Actions** → **Build OrbitSim Android APK** (запустится автоматически, либо вручную через **Run workflow**, где можно выбрать ABI: `arm64-v8a` или `arm64-v8a,armeabi-v7a`).
4. После сборки (~2–3 минуты) скачай артефакт **`OrbitSim-Android-Release-APK`** (`app-release.apk`, уже подписан и готов к установке на телефон с Android 8.0+ / Vulkan).

## Управление на телефоне
* **3D NavBall («круг»)** перенесён в сторонку (в правый нижний угол), центр экрана полностью свободен.
* **Левый край:** плавный виртуальный джойстик тангажа/рысканья, кнопки крена `ROL-` / `ROL+`, слайдер тяги (перетаскивание по шкале `THR`) и кнопки `100%` / `CUT`.
* **Правый край (над NavBall):** `MENU`, `VAB`, `MAP/FLY`, `CAM/IVA`, `GNC`, `SAS`, `W-`/`W+`, `RCS` и большая кнопка **`STAGE` / `CHUTE`**.
* **Жесты в центре экрана:** 1 палец — вращение камеры / осмотр кабины Orion IVA; 2 пальца (щипок) — плавный зум.
* **В кабине Orion IVA:** вверху справа быстрые виды `V1–V4`, `EXT`, `MENU`, слева джойстик RHC, а все 64 тумблера, 60 кнопок безеля, 3 дисплея Honeywell и красная крышка `STAGE` нажимаются тапом прямо в 3D.

## Локальная сборка на Linux / Raspberry Pi 5 (не сломана!)
```bash
cd orbitsim
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
./build/orbitsim           # Обычный десктопный HUD
./build/orbitsim --mobile  # Превью мобильного HUD и бокового NavBall на мониторе
```
