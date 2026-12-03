# MH-6 Little Bird Flight Model - web (itch.io) build script
#
# The demo level is authored for Forward+ with physical light units:
#   * project.godot   uses lights_and_shadows/use_physical_light_units=true
#   * the Day sun     only sets light_intensity_lux (ignored by Compatibility)
#   * the environment is a PhysicalSkyMaterial with SDFGI / SSIL / volumetrics
#   * the baked MH-6 materials enable emission with the albedo texture
#
# Web export always runs the Compatibility renderer, so those values have to be
# swapped for a Compatibility-friendly set at export time.  This script backs the
# original files up, patches them, exports, and restores them in `finally`:
# the checked-in project is never left modified.
#
# Usage:
#   pwsh -File tools/export_web.ps1
#   pwsh -File tools/export_web.ps1 -Godot "C:\path\to\Godot_v4.7.2-stable_win64_console.exe"
#   pwsh -File tools/export_web.ps1 -RestoreOnly     # recover from an interrupted run
#
# Requirements: Godot 4.7.x standard (non-.NET) build, export templates for the
# same version, and the Debug Draw 3D web libraries in addons/debug_draw_3d/libs
# (see THIRD_PARTY_NOTICES.txt).

[CmdletBinding()]
param(
    [string]$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path,
    [string]$Godot = $env:GODOT_BIN,
    [string]$OutDir = 'build/web',
    [switch]$SkipImport,
    [switch]$RestoreOnly,
    [switch]$ForcePatch
)

$ErrorActionPreference = 'Stop'
$RepoRoot = (Resolve-Path $RepoRoot).Path
$OutPath = Join-Path $RepoRoot $OutDir
$BackupDir = Join-Path $RepoRoot 'build/_web_patch_backup'

$PatchFiles = @(
    'project.godot',
    'levels/mh6_little_bird_demo.tscn',
    'environments/default_environment.tres',
    'vehicle/visuals/mh6/mh6_body_v2.tres',
    'vehicle/visuals/mh6/mh6_main_rotor_v2.tres',
    'vehicle/visuals/mh6/mh6_tail_rotor_v2.tres'
)

function Get-BackupPath([string]$rel) {
    return Join-Path $BackupDir ($rel -replace '[\\/]', '__')
}

function Restore-Patch {
    if (-not (Test-Path $BackupDir)) { return }
    foreach ($rel in $PatchFiles) {
        $bak = Get-BackupPath $rel
        if (Test-Path $bak) {
            Copy-Item $bak (Join-Path $RepoRoot $rel) -Force
        }
    }
    Remove-Item $BackupDir -Recurse -Force -ErrorAction SilentlyContinue
    Write-Host '[restore] original project files restored'
}

if ($RestoreOnly) {
    Restore-Patch
    return
}

# --- preflight -----------------------------------------------------------
if (-not $Godot) {
    $candidates = @(
        'C:\Users\17366\Desktop\build\Godot_v4.7.2-stable\Godot_v4.7.2-stable_win64_console.exe',
        'C:\Program Files\Godot\Godot_v4.7.2-stable_win64_console.exe'
    )
    $Godot = $candidates | Where-Object { Test-Path $_ } | Select-Object -First 1
}
if (-not $Godot -or -not (Test-Path $Godot)) {
    throw 'Godot 4.7.x console binary not found. Pass -Godot <path> or set $env:GODOT_BIN.'
}

$templateDir = Join-Path $env:APPDATA 'Godot\export_templates\4.7.2.stable'
if (-not (Test-Path (Join-Path $templateDir 'web_dlink_nothreads_release.zip'))) {
    throw "Web export templates not found in $templateDir. Install the 4.7.2 export templates first."
}

$dd3dWasm = Join-Path $RepoRoot 'addons/debug_draw_3d/libs/libdd3d.web.template_release.wasm32.wasm'
if (-not (Test-Path $dd3dWasm)) {
    throw "Missing $dd3dWasm. Copy the Debug Draw 3D 1.7.3 web libraries into addons/debug_draw_3d/libs first."
}

if ((Test-Path $BackupDir) -and -not $ForcePatch) {
    throw "A previous run left $BackupDir behind. Re-run with -RestoreOnly to recover, then retry."
}

# --- back up -------------------------------------------------------------
New-Item -ItemType Directory -Force -Path $BackupDir | Out-Null
foreach ($rel in $PatchFiles) {
    Copy-Item (Join-Path $RepoRoot $rel) (Get-BackupPath $rel) -Force
}

try {
    # --- patch -----------------------------------------------------------
    $p = Join-Path $RepoRoot 'project.godot'
    $c = Get-Content $p -Raw
    $c = $c -replace 'lights_and_shadows/use_physical_light_units=true', 'lights_and_shadows/use_physical_light_units=false'
    Set-Content $p -Value $c -NoNewline

    $l = Join-Path $RepoRoot 'levels/mh6_little_bird_demo.tscn'
    $c = Get-Content $l -Raw
    $c = $c -replace 'light_intensity_lux = 25864\.13', 'light_energy = 1.05'
    $c = $c -replace '(?m)^camera_attributes = SubResource\("CameraAttributesPhysical_f100d"\)\r?\n', ''
    $c = $c -replace '(?m)^attributes = SubResource\("CameraAttributesPhysical_38xo5"\)\r?\n', ''
    Set-Content $l -Value $c -NoNewline

    $envFile = @'
[gd_resource type="Environment" format=3 uid="uid://fu26fprl3d5v"]

[sub_resource type="ProceduralSkyMaterial" id="ProceduralSkyMaterial_1"]
sky_top_color = Color(0.29, 0.48, 0.77, 1)
sky_horizon_color = Color(0.72, 0.78, 0.86, 1)
ground_bottom_color = Color(0.19, 0.17, 0.14, 1)
ground_horizon_color = Color(0.72, 0.78, 0.86, 1)
sun_angle_max = 30.0

[sub_resource type="Sky" id="Sky_1"]
sky_material = SubResource("ProceduralSkyMaterial_1")

[resource]
background_mode = 2
sky = SubResource("Sky_1")
ambient_light_source = 3
ambient_light_color = Color(1, 1, 1, 1)
ambient_light_energy = 0.55
reflected_light_source = 2
tonemap_mode = 3
tonemap_exposure = 0.72
adjustment_enabled = true
adjustment_contrast = 1.05
'@
    Set-Content (Join-Path $RepoRoot 'environments/default_environment.tres') -Value $envFile -NoNewline

    foreach ($f in @('mh6_body_v2.tres', 'mh6_main_rotor_v2.tres', 'mh6_tail_rotor_v2.tres')) {
        $t = Join-Path $RepoRoot "vehicle/visuals/mh6/$f"
        $c = Get-Content $t -Raw
        $c = $c -replace '(?m)^emission_enabled = true\r?\n', ''
        $c = $c -replace '(?m)^emission = Color\(1, 1, 1, 1\)\r?\n', ''
        $c = $c -replace '(?m)^emission_operator = 1\r?\n', ''
        $c = $c -replace '(?m)^emission_texture = ExtResource\("[^"]+"\)\r?\n', ''
        Set-Content $t -Value $c -NoNewline
    }

    # The canopy glass uses alpha depth pre-pass (transparency = 4) with a
    # nearly clear albedo; Compatibility renders it as a bright cyan hole.
    # Plain alpha blending with more opacity keeps the green tint.
    $body = Join-Path $RepoRoot 'vehicle/visuals/mh6/mh6_body_v2.tres'
    $c = Get-Content $body -Raw
    $c = $c -replace '(?m)^transparency = 4\r?\n', "transparency = 1`n"
    $c = $c -replace 'albedo_color = Color\(1, 1, 1, 0\.1\)', 'albedo_color = Color(1, 1, 1, 0.45)'
    Set-Content $body -Value $c -NoNewline
    Write-Host '[patch] Compatibility lighting applied'

    # --- import + export -------------------------------------------------
    if (-not $SkipImport) {
        & $Godot --headless --path $RepoRoot --import 2>&1 | Out-Null
    }

    # The output folder lives inside the project, so anything left in it would be
    # imported as a resource and packed into the .pck. Start from an empty folder.
    if (Test-Path $OutPath) { Remove-Item (Join-Path $OutPath '*') -Recurse -Force }
    New-Item -ItemType Directory -Force -Path $OutPath | Out-Null
    $indexHtml = Join-Path $OutPath 'index.html'
    & $Godot --headless --path $RepoRoot --export-release 'Web' $indexHtml
    if ($LASTEXITCODE -ne 0 -or -not (Test-Path $indexHtml)) {
        throw "Godot web export failed (exit $LASTEXITCODE)"
    }
    Write-Host "[export] $indexHtml"
}
finally {
    Restore-Patch
}

# --- ship the notices next to the build ---------------------------------
foreach ($doc in @('LICENSE.txt', 'CREDITS.md', 'THIRD_PARTY_NOTICES.txt')) {
    $src = Join-Path $RepoRoot $doc
    if (Test-Path $src) { Copy-Item $src (Join-Path $OutPath $doc) -Force }
}

# --- zip for itch.io (index.html must sit at the archive root) -----------
$zip = Join-Path $RepoRoot 'build/mh6-little-bird-html5.zip'
if (Test-Path $zip) { Remove-Item $zip -Force }
Compress-Archive -Path (Join-Path $OutPath '*') -DestinationPath $zip -CompressionLevel Optimal
$sizeMb = [math]::Round((Get-Item $zip).Length / 1MB, 2)
Write-Host "[zip] $zip ($sizeMb MB)"
Write-Host '[done] Upload that zip to itch.io as an HTML5 project, 1280x720, "played in browser".'
