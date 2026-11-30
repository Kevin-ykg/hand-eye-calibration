param([string]$BuildFolder = 'bin/Release')

$ErrorActionPreference = 'Stop'
$workspace = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$destination = Join-Path $workspace 'release'
New-Item -ItemType Directory -Path $destination -Force | Out-Null

foreach ($name in 'EyeInHand', 'EyeToHand') {
    $source = Join-Path $workspace "app/$name/$BuildFolder/net10.0-windows"
    foreach ($filename in "$name.exe", "$name.dll", "$name.deps.json", "$name.runtimeconfig.json",
        'HandEyeNative.dll', 'opencv_world4120.dll') {
        Copy-Item -LiteralPath (Join-Path $source $filename) -Destination $destination -Force
    }
}

Copy-Item -LiteralPath (Join-Path $workspace 'docs/sources/OpenCV-LICENSE.txt') -Destination $destination -Force

