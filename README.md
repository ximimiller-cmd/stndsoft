# stndsoft

ESP для Standoff 2 (arm64, Unity IL2CPP): боксы, скелет, HP, дистанция, радар.
Только чтение памяти, ничего не пишется в игру.

## Сборка

```bash
./gradlew assembleRelease
keytool -genkeypair -v -keystore my.jks -alias stnd -keyalg RSA -keysize 2048 \
  -validity 10000 -storepass 123456 -keypass 123456 -dname "CN=stnd"
```

## Вставка в APK

1. `apktool d app/build/outputs/apk/release/app-release-unsigned.apk -o mine`
2. `apktool d Standoff2.apk -o game`
3. `cp -r mine/smali/com/stndsoft game/smali/com/`
4. `cp mine/lib/arm64-v8a/libstndsoft.so game/lib/arm64-v8a/`
5. `game/AndroidManifest.xml`: добавить `SYSTEM_ALERT_WINDOW` и `android:extractNativeLibs="true"`
6. в `onCreate` главной активити после `invoke-super`:
   `invoke-static {p0}, Lcom/stndsoft/Main;->run(Landroid/app/Activity;)V`
7. `apktool b game -o out.apk`
8. `zipalign -p -f 4 out.apk fin.apk`
9. `apksigner sign --ks my.jks --ks-pass pass:123456 fin.apk`
10. `adb uninstall com.axlebolt.standoff2 && adb install fin.apk`

Перед каждой сборкой: `rm -rf game/lib`, `versionCode +1`, тот же keystore.

## Диагностика

| Симптом | Причина |
|---|---|
| `P:0` | класс `Player` переименован |
| `hp:0x0` | поле HP переименовано |
| `no source` | нет ни `Update`, ни статического списка |
| `screen 0 0` | у `Esp` не пришёл размер |
| статус с чужой датой | грузится старая либа |
