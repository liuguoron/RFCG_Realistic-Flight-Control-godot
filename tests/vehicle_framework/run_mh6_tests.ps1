# MH-6 flight-model regression runner.
#
# Runs the headless test suites that back the MH-6 implementation: assembly /
# module contracts, control-allocation chain, FCS, force ownership, the
# read-only MH-6 adapter, force-shadow logging and the five golden traces.
#
#   pwsh -File tests/vehicle_framework/run_mh6_tests.ps1
#   pwsh -File tests/vehicle_framework/run_mh6_tests.ps1 -Godot "C:\path\to\Godot_v4.7-stable_mono_win64_console.exe"
#   pwsh -File tests/vehicle_framework/run_mh6_tests.ps1 -Filter golden
#   pwsh -File tests/vehicle_framework/run_mh6_tests.ps1 -SkipRegressions
#
# Each suite runs in its own Godot process; full output is written under
# tests/vehicle_framework/output/logs/ and a summary next to it.
#
# The project targets Godot 4.7.x with Jolt Physics. It contains no C# code and
# does not declare the .NET feature, so a standard (non-mono) 4.7.x build works;
# pass any console binary with -Godot.

param(
    [string]$ProjectRoot = (Split-Path -Parent (Split-Path -Parent $PSScriptRoot)),
    [string]$Godot = $env:GODOT_BIN,
    [string]$Filter = '',
    [switch]$SkipRegressions
)

$ErrorActionPreference = 'Stop'

if (-not $Godot) {
    $candidates = @(
        (Get-Command 'godot' -ErrorAction SilentlyContinue).Source,
        (Get-Command 'godot4' -ErrorAction SilentlyContinue).Source,
        (Get-Command 'Godot_v4.7.2-stable_mono_win64_console.exe' -ErrorAction SilentlyContinue).Source
    ) | Where-Object { $_ }
    $Godot = $candidates | Select-Object -First 1
}
if (-not $Godot -or -not (Test-Path $Godot)) {
    throw "Godot executable not found. Pass -Godot <path to Godot 4.7 console binary> or set `$env:GODOT_BIN."
}

$logDir = Join-Path $ProjectRoot 'tests\vehicle_framework\output\logs'
New-Item -ItemType Directory -Force -Path $logDir | Out-Null
$summaryPath = Join-Path $ProjectRoot 'tests\vehicle_framework\output\test_summary.txt'
$lines = New-Object System.Collections.Generic.List[string]

$lines.Add('MH-6 flight model - regression suites')
$lines.Add("godot    : $Godot")
$lines.Add("project  : $ProjectRoot")
$lines.Add("started  : $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')")
$lines.Add('')

# name, extra args, log file, text that must appear in the output ('' = exit code only)
$suites = @(
    @{ n = 'import'; a = @('--import'); log = 'import.log'; m = '' },
    @{ n = 'script_integrity'; a = @('-s', 'res://tests/vehicle_framework/verify_script_integrity.gd'); log = 'script_integrity.log'; m = 'SCRIPT_INTEGRITY_RESULT PASS' },
    @{ n = 'assembly_lifecycle'; a = @('-s', 'res://tests/vehicle_framework/assembly/verify_assembly_lifecycle.gd'); log = 'assembly_lifecycle.log'; m = 'ASSEMBLY_LIFECYCLE_SUMMARY checks=25 fails=0' },
    @{ n = 'assembly_binding'; a = @('-s', 'res://tests/vehicle_framework/assembly/verify_assembly_binding.gd'); log = 'assembly_binding.log'; m = 'ASSEMBLY_BINDING_SUMMARY checks=18 fails=0' },
    @{ n = 'capability_validation'; a = @('-s', 'res://tests/vehicle_framework/assembly/verify_capability_validation.gd'); log = 'capability_validation.log'; m = 'CAPABILITY_SUMMARY checks=12 fails=0' },
    @{ n = 'mh6_assembly'; a = @('-s', 'res://tests/vehicle_framework/assembly/verify_mh6_assembly.gd'); log = 'mh6_assembly.log'; m = 'MH6_ASSEMBLY_SUMMARY checks=19 fails=0' },
    @{ n = 'fix01_enabled_modules'; a = @('-s', 'res://tests/vehicle_framework/assembly/verify_fix01_enabled_modules.gd'); log = 'fix01_tests.log'; m = 'FIX01_SUMMARY checks=15 fails=0' },
    @{ n = 'fix02_physical_profile'; a = @('-s', 'res://tests/vehicle_framework/assembly/verify_fix02_physical_profile.gd'); log = 'fix02_tests.log'; m = 'FIX02_SUMMARY checks=13 fails=0' },
    @{ n = 'fix03_rollback'; a = @('-s', 'res://tests/vehicle_framework/assembly/verify_fix03_rollback.gd'); log = 'fix03_tests.log'; m = 'FIX03_SUMMARY checks=37 fails=0' },
    @{ n = 'fix04_proxy_scene'; a = @('-s', 'res://tests/vehicle_framework/assembly/verify_fix04_proxy_scene.gd'); log = 'fix04_tests.log'; m = 'FIX04_SUMMARY checks=57 fails=0' },
    @{ n = 'cross_fix'; a = @('-s', 'res://tests/vehicle_framework/assembly/verify_cross_fix.gd'); log = 'cross_fix_tests.log'; m = 'CROSS_SUMMARY checks=31 fails=0' },
    @{ n = 'accumulator_application'; a = @('-s', 'res://tests/vehicle_framework/force_ownership/verify_accumulator_application.gd'); log = 'accumulator_application.log'; m = 'ACC_RESULT PASS' },
    @{ n = 'force_ownership'; a = @('-s', 'res://tests/vehicle_framework/force_ownership/verify_force_ownership.gd'); log = 'force_ownership.log'; m = 'FORCE_OWNERSHIP_RESULT PASS' },
    @{ n = 'force_ownership_ab'; a = @('-s', 'res://tests/vehicle_framework/force_ownership/verify_force_ownership_ab.gd'); log = 'force_ownership_ab.log'; m = 'FORCE_OWNERSHIP_AB_RESULT PASS' },
    @{ n = 'accumulator_soak'; a = @('-s', 'res://tests/vehicle_framework/force_ownership/verify_accumulator_soak.gd'); log = 'accumulator_soak.log'; m = 'ACC_SOAK_RESULT PASS' },
    # Closed-loop A/B on the 600-frame mouse dive: each mode is captured in its
    # own process, then compared offline from the two per-frame CSVs.
    @{ n = 'dive_capture_legacy'; a = @('-s', 'res://tests/vehicle_framework/force_ownership/verify_force_ownership_ab_dive.gd', '--', 'mode=legacy'); log = 'dive_capture_legacy.log'; m = 'DIVE_SINGLE mode=legacy' },
    @{ n = 'dive_capture_accumulator'; a = @('-s', 'res://tests/vehicle_framework/force_ownership/verify_force_ownership_ab_dive.gd', '--', 'mode=acc'); log = 'dive_capture_accumulator.log'; m = 'DIVE_SINGLE mode=accumulator' },
    @{ n = 'dive_compare'; a = @('-s', 'res://tests/vehicle_framework/force_ownership/verify_force_ownership_ab_dive.gd', '--', 'compare=1'); log = 'dive_compare.log'; m = 'DIVE_SUMMARY checks=11 fails=0' },
    @{ n = 'control_demand'; a = @('-s', 'res://tests/vehicle_framework/control/verify_control_demand.gd'); log = 'control_demand.log'; m = 'DEMAND_SUMMARY checks=20 fails=0' },
    @{ n = 'control_frame'; a = @('-s', 'res://tests/vehicle_framework/control/verify_actuator_frame.gd'); log = 'control_frame.log'; m = 'FRAME_SUMMARY checks=25 fails=0' },
    @{ n = 'control_allocator'; a = @('-s', 'res://tests/vehicle_framework/control/verify_control_allocator.gd'); log = 'control_allocator.log'; m = 'ALLOC_SUMMARY checks=30 fails=0' },
    @{ n = 'control_profile'; a = @('-s', 'res://tests/vehicle_framework/control/verify_control_allocation_profile.gd'); log = 'control_profile.log'; m = 'PROFILE_SUMMARY checks=21 fails=0' },
    @{ n = 'control_passthru'; a = @('-s', 'res://tests/vehicle_framework/control/verify_control_passthru.gd'); log = 'control_passthru.log'; m = 'PASSTHRU_SUMMARY checks=11 fails=0' },
    @{ n = 'fcs_state_boundary'; a = @('-s', 'res://tests/vehicle_framework/control/verify_fcs_state_boundary.gd'); log = 'fcs_state_boundary.log'; m = 'BOUNDARY_SUMMARY checks=24 fails=0' },
    @{ n = 'control_modes'; a = @('-s', 'res://tests/vehicle_framework/control/verify_control_modes.gd'); log = 'control_modes.log'; m = 'MODES_SUMMARY checks=10 fails=0' },
    @{ n = 'control_closed_loop'; a = @('-s', 'res://tests/vehicle_framework/control/verify_control_closed_loop.gd'); log = 'control_closed_loop.log'; m = 'CLOSED_LOOP_SUMMARY checks=12 fails=0' },
    @{ n = 'engine_startup'; a = @('-s', 'res://tests/vehicle_framework/control/verify_engine_startup.gd'); log = 'engine_startup.log'; m = 'ENGINE_SUMMARY checks=13 fails=0' }
)

if (-not $SkipRegressions) {
    $suites += @{ n = 'fcs_regression'; a = @('-s', 'res://tests/fcs/verify_regression.gd'); log = 'fcs_regression.log'; m = 'VERIFY DONE' }
    $suites += @{ n = 'fcs_config'; a = @('-s', 'res://tests/fcs/verify_config.gd'); log = 'fcs_config.log'; m = 'fail=0' }
    $suites += @{ n = 'contracts'; a = @('-s', 'res://tests/vehicle_framework/contracts/verify_contracts.gd'); log = 'contracts.log'; m = 'fails=0' }
    $suites += @{ n = 'configs'; a = @('-s', 'res://tests/vehicle_framework/contracts/verify_configs.gd'); log = 'configs.log'; m = 'fails=0' }
    $suites += @{ n = 'adapter_motion_state'; a = @('-s', 'res://tests/vehicle_framework/mh6_adapter/verify_motion_state.gd'); log = 'adapter_motion_state.log'; m = 'fails=0' }
    $suites += @{ n = 'adapter_command_mapping'; a = @('-s', 'res://tests/vehicle_framework/mh6_adapter/verify_command_mapping.gd'); log = 'adapter_command_mapping.log'; m = 'fails=0' }
    $suites += @{ n = 'adapter_read_only'; a = @('-s', 'res://tests/vehicle_framework/mh6_adapter/verify_read_only.gd'); log = 'adapter_read_only.log'; m = 'fails=0' }
    $suites += @{ n = 'adapter_sampling_timing'; a = @('-s', 'res://tests/vehicle_framework/mh6_adapter/verify_sampling_timing.gd'); log = 'adapter_sampling_timing.log'; m = 'fails=0' }
    $suites += @{ n = 'adapter_shadow_regression'; a = @('-s', 'res://tests/vehicle_framework/mh6_adapter/verify_shadow_regression.gd'); log = 'adapter_shadow_regression.log'; m = 'fails=0' }
    $suites += @{ n = 'force_capture'; a = @('-s', 'res://tests/vehicle_framework/mh6_force_shadow/verify_force_capture.gd'); log = 'force_capture.log'; m = 'fails=0' }
    $suites += @{ n = 'main_rotor_torque'; a = @('-s', 'res://tests/vehicle_framework/mh6_force_shadow/verify_main_rotor_torque.gd'); log = 'main_rotor_torque.log'; m = 'fails=0' }
    $suites += @{ n = 'tail_rotor_virtual_hub'; a = @('-s', 'res://tests/vehicle_framework/mh6_force_shadow/verify_tail_rotor_virtual_hub.gd'); log = 'tail_rotor_virtual_hub.log'; m = 'fails=0' }
    $suites += @{ n = 'fuselage_drag'; a = @('-s', 'res://tests/vehicle_framework/mh6_force_shadow/verify_fuselage_drag.gd'); log = 'fuselage_drag.log'; m = 'fails=0' }
    $suites += @{ n = 'timing_evidence'; a = @('-s', 'res://tests/vehicle_framework/mh6_force_shadow/verify_timing_evidence.gd'); log = 'timing_evidence.log'; m = 'fails=0' }
    $suites += @{ n = 'accumulator_shadow'; a = @('-s', 'res://tests/vehicle_framework/mh6_force_shadow/verify_force_accumulator_shadow.gd'); log = 'accumulator_shadow.log'; m = 'fails=0' }
    $suites += @{ n = 'shadow_regression'; a = @('-s', 'res://tests/vehicle_framework/mh6_force_shadow/verify_force_shadow_regression.gd'); log = 'shadow_regression.log'; m = 'fails=0' }
    $suites += @{ n = 'engine_forces'; a = @('-s', 'res://tests/vehicle_framework/mh6_force_shadow/verify_engine_forces.gd'); log = 'engine_forces.log'; m = 'fails=0' }
    # Regenerates the three force-shadow CSVs that csv_format reads.
    $suites += @{ n = 'force_shadow_capture'; a = @('-s', 'res://tests/vehicle_framework/mh6_force_shadow/capture_force_shadow.gd'); log = 'force_shadow_capture.log'; m = 'CAPTURE_FORCE_SHADOW DONE' }
    $suites += @{ n = 'csv_format'; a = @('-s', 'res://tests/vehicle_framework/mh6_force_shadow/verify_csv_format.gd'); log = 'csv_format.log'; m = 'fails=0' }
    foreach ($g in @('hover', 'attitude_step', 'yaw_response', 'pitch_dive_recovery', 'hover_direct')) {
        $suites += @{ n = "golden_$g"; a = @('-s', 'res://tests/vehicle_framework/golden/verify_golden.gd', '--', "test=$g"); log = "golden_$g.log"; m = 'fails=0' }
    }
    $suites += @{ n = 'camera'; a = @('-s', 'res://tests/fcs/verify_camera.gd'); log = 'camera.log'; m = 'PASS' }
    $suites += @{ n = 'camera_upgrade'; a = @('-s', 'res://tests/fcs/verify_camera_upgrade.gd'); log = 'camera_upgrade.log'; m = 'fail=0' }
    $suites += @{ n = 'camera_input'; a = @('-s', 'res://tests/fcs/verify_camera_input.gd'); log = 'camera_input.log'; m = 'fails=0' }
    $suites += @{ n = 'pitch_limit'; a = @('-s', 'res://tests/fcs/verify_pitch_limit.gd'); log = 'pitch_limit.log'; m = 'PASS' }
}

if ($Filter) {
    $suites = @($suites | Where-Object { $_.n -match $Filter })
}

$failed = 0
foreach ($s in $suites) {
    $logPath = Join-Path $logDir $s.log
    $args = @('--headless', '--fixed-fps', '60', '--path', '.') + $s.a
    Push-Location $ProjectRoot
    try {
        $out = & $Godot @args 2>&1
        $code = $LASTEXITCODE
    } finally {
        Pop-Location
    }
    $out | Set-Content -LiteralPath $logPath -Encoding utf8
    $ok = ($code -eq 0)
    if ($s.m -ne '') {
        $ok = $ok -and (($out | Select-String -SimpleMatch $s.m -Quiet) -eq $true)
    }
    if (-not $ok) { $failed++ }
    $line = '{0,-28} {1}  exit={2}  log={3}' -f $s.n, $(if ($ok) { 'PASS' } else { 'FAIL' }), $code, $s.log
    $lines.Add($line)
    Write-Host $line
}

$lines.Add('')
$lines.Add("suites   : $($suites.Count)")
$lines.Add("failed   : $failed")
$lines.Add("result   : $(if ($failed -eq 0) { 'PASS' } else { 'FAIL' })")
$lines.Add("finished : $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')")
$lines | Set-Content -LiteralPath $summaryPath -Encoding utf8
Write-Host "summary  : $summaryPath"
exit $(if ($failed -eq 0) { 0 } else { 1 })
