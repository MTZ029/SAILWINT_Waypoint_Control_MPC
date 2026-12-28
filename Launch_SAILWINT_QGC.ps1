$ErrorActionPreference = "Stop"

$qgc = "$HOME\Desktop\QGC-SAILWINT"
$qt = "C:\Qt\6.11.1\msvc2022_64"

if (-not (Test-Path "Q:\")) {
    subst Q: $qgc

    if ($LASTEXITCODE -ne 0) {
        throw "Q drive mapping failed."
    }
}

if ((Get-Item "Q:\").FullName -eq $null) {
    throw "Q drive unavailable."
}

$gst = "Q:\.cache\CPM\gstreamer-win-x86_64-1.28.4\sdk"
$release = "Q:\build-sailwint-clean\Release"

$required = @(
    "$gst\bin\gstrtsp-1.0-0.dll",
    "$qt\bin\Qt6Core.dll",
    "$qt\qml\QtQuick\Controls\qtquickcontrols2plugin.dll",
    "$release\QGroundControl.exe"
)

foreach ($file in $required) {
    if (-not (Test-Path -LiteralPath $file)) {
        throw "Missing runtime dependency: $file"
    }
}

if (Get-Process QGroundControl -ErrorAction SilentlyContinue) {
    throw "QGroundControl is already running."
}

$env:Path = "$gst\bin;$qt\bin;$env:Path"
$env:QT_PLUGIN_PATH = "$qt\plugins"
$env:QT_QPA_PLATFORM_PLUGIN_PATH = "$qt\plugins\platforms"
$env:QML_IMPORT_PATH = "$qt\qml"
$env:QML2_IMPORT_PATH = "$qt\qml"
$env:GSTREAMER_1_0_ROOT_MSVC_X86_64 = $gst
$env:GST_PLUGIN_PATH_1_0 = "$gst\lib\gstreamer-1.0"

Start-Process `
    -FilePath "$release\QGroundControl.exe" `
    -WorkingDirectory $release

Write-Host "SAILWINT QGC LAUNCHED" -ForegroundColor Green
