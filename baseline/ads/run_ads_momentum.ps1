<#
.SYNOPSIS
Headless Keysight ADS 2024.20 Momentum EM extraction and VTF evaluation flow (Windows).

.DESCRIPTION
Reads ADS_HOME, ADS_LICENSE_FILE, and ADS_WORK_DIR from repo-root `.env` or environment
variables. Converts a routed DEF + endpoint TXT pair into GDSII using the common
G-S-G stripline stackup (`baseline/ads/config/proj.ltd`), builds Momentum inputs,
runs `adsMomWrapper.bat` under a no-progress guard, exports Touchstone S-parameters, and
runs the pure-Python VTF post-processor (`experiment_result/scripts/compute_vtf.py`).
#>
param(
    [Parameter(Mandatory)][string]$DefPath,
    [Parameter(Mandatory)][string]$EndpointPath,
    [double[]]$FrequencyGHz = @(4.0, 8.0, 16.0),
    [double]$ViaDiameterUm = 0.0,
    [string]$CaseName = '',
    [string]$TemplateWorkspace = '',
    [string]$OutDir = ''
)

$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $false

$scriptDir = $PSScriptRoot
$repoRoot = Split-Path (Split-Path $scriptDir -Parent) -Parent
$configDir = Join-Path $scriptDir 'config'
$vtfScript = Join-Path $repoRoot 'experiment_result/scripts/compute_vtf.py'

# Load repo-root .env without overriding already-set environment variables.
$dotenvPath = Join-Path $repoRoot '.env'
if (Test-Path -LiteralPath $dotenvPath -PathType Leaf) {
    foreach ($raw in Get-Content -LiteralPath $dotenvPath) {
        $line = $raw.Trim()
        if (-not $line -or $line.StartsWith('#')) { continue }
        if ($line.StartsWith('export ')) { $line = $line.Substring(7).Trim() }
        $eq = $line.IndexOf('=')
        if ($eq -le 0) { continue }
        $key = $line.Substring(0, $eq).Trim()
        $val = $line.Substring($eq + 1).Trim().Trim('"').Trim("'")
        if (-not [Environment]::GetEnvironmentVariable($key)) {
            [Environment]::SetEnvironmentVariable($key, $val, 'Process')
        }
    }
}

$ads = $env:ADS_HOME
if (-not $ads) {
    throw "ADS_HOME is not set. Configure ADS_HOME in $dotenvPath or your environment."
}
if (-not (Test-Path -LiteralPath $ads -PathType Container)) {
    throw "Configured ADS_HOME does not exist: $ads"
}

$workBase = if ($OutDir) { $OutDir } elseif ($env:ADS_WORK_DIR) { $env:ADS_WORK_DIR } else { Join-Path $scriptDir 'runs' }
$template = if ($TemplateWorkspace) { $TemplateWorkspace } else { $env:ADS_TEMPLATE_WORKSPACE }

function Test-ExitCode($code, $step, $runDir) {
    if ($code -ne 0) { throw "$step exited with status $code. Run directory: $runDir" }
}

$def = (Get-Item -LiteralPath $DefPath).FullName
$endpoints = (Get-Item -LiteralPath $EndpointPath).FullName
if (-not $CaseName) {
    $stem = [System.IO.Path]::GetFileNameWithoutExtension($def)
    $CaseName = $stem -replace '__gr$', ''
}

$stamp = Get-Date -Format 'yyyyMMdd_HHmmss_fff'
$out = Join-Path $workBase "momentum_${CaseName}_$stamp"
$solver = Join-Path $out 'solver'
$gds = Join-Path $out "${CaseName}__gr.gds"
$map = Join-Path $out 'layers.map'
$pins = Join-Path $out 'pins.json'
New-Item -ItemType Directory -Path $out -Force | Out-Null
Write-Output "Run directory: $out"

$oldPythonPath = $env:PYTHONPATH
$oldAdsPath = $env:HPEESOF_DIR
$oldLicense = $env:ADS_LICENSE_FILE
$oldPath = $env:PATH
Push-Location $out
try {
    $env:HPEESOF_DIR = $ads
    if (-not $env:ADS_LICENSE_FILE) {
        throw "ADS_LICENSE_FILE is not set. Configure ADS_LICENSE_FILE in $dotenvPath or your environment."
    }
    $env:PATH = "$ads/bin;$oldPath"

    # 1. Convert routed DEF to flat GDSII + layer map
    $gdsArgs = @("$scriptDir/def_to_gds.py", $def, $gds, '--map-out', $map, '--cell-name', $CaseName)
    if ($ViaDiameterUm -gt 0.0) { $gdsArgs += @('--via-diameter', $ViaDiameterUm.ToString([Globalization.CultureInfo]::InvariantCulture)) }
    & python @gdsArgs *> "$out/def_to_gds.log"
    Test-ExitCode $LASTEXITCODE 'DEF to GDS conversion' $out

    # 2. Generate pin manifest (via OA workspace if ADS_TEMPLATE_WORKSPACE is configured,
    #    or directly from endpoint coordinates matching the canonical M2/M4/M6/M8 mask IDs).
    if ($template -and (Test-Path -LiteralPath $template -PathType Container)) {
        $workspace = Join-Path $out 'case_wrk'
        New-Item -ItemType Directory -Path "$workspace/MyLibrary_lib" -Force | Out-Null
        foreach ($file in 'workspace.ads', 'lib.defs', 'cds.lib') {
            $srcFile = Join-Path $template $file
            if (Test-Path -LiteralPath $srcFile -PathType Leaf) {
                Copy-Item -LiteralPath $srcFile -Destination $workspace
            }
        }
        Get-ChildItem -LiteralPath "$template/MyLibrary_lib" -File -Force | ForEach-Object {
            Copy-Item -LiteralPath $_.FullName -Destination "$workspace/MyLibrary_lib"
        }
        Push-Location $workspace
        try {
            $translator = "$ads/thermal/openaccess/bin/win32_64/release/strm2oa.exe"
            & $translator -lib MyLibrary_lib -techLib MyLibrary_lib -libDefFile "$workspace/lib.defs" -gds $gds -layerMap $map -overwrite -dbuPerUU 1000 -view layout -logFile "$out/gds_import.log"
            Test-ExitCode $LASTEXITCODE 'GDS import (strm2oa)' $out
            $env:PYTHONPATH = "$ads/tools/python/packages"
            & "$ads/tools/python/python.exe" -u "$scriptDir/add_layout_pins.py" $workspace $CaseName $endpoints $pins *> "$out/layout_pins.log"
            Test-ExitCode $LASTEXITCODE 'ADS layout pins' $out
        } finally {
            $env:PYTHONPATH = $oldPythonPath
            Pop-Location
        }
    } else {
        # Direct pin manifest generation from endpoint file (M2->39, M4->41, M6->43, M8->45).
        & python -c "import json, re, sys; from pathlib import Path; hdr, *rows = Path(sys.argv[1]).read_text().splitlines(); assert hdr.split()==['Nets', str(len(rows))]; out=[]; [out.append({'number': 2*i+1+o, 'channel': r[0], 'layer': 37+int(re.fullmatch(r'M([2468])', r[1])[1]), 'x_um': float(xy[0]), 'y_um': float(xy[1])}) for i, r in enumerate(l.split() for l in rows) for o, xy in enumerate(((r[2], r[3]), (r[4], r[5])))]; Path(sys.argv[2]).write_text(json.dumps(out, indent=2)+'\n')" $endpoints $pins
        Test-ExitCode $LASTEXITCODE 'Direct pin manifest generation' $out
    }

    # 3. Generate Momentum solver inputs using canonical common stack (proj.ltd)
    $frequencies = $FrequencyGHz | ForEach-Object { $_.ToString([Globalization.CultureInfo]::InvariantCulture) }
    & python "$scriptDir/build_momentum_inputs.py" $gds $pins $map $solver --stack-dir $configDir --frequency-ghz $frequencies *> "$out/build_momentum.log"
    Test-ExitCode $LASTEXITCODE 'Momentum input generation' $out

    # 4. Run full-wave ADS Momentum solver under no-progress guard
    $outForAds = $out.Replace('\', '/')
    $dsName = "${CaseName}_MomUW"
    $dataset = Join-Path $out "$dsName.ds"
    Push-Location $solver
    try {
        & python "$scriptDir/guard_momentum.py" --log "$out/momentum.log" -- "$ads/bin/adsMomWrapper.bat" -O -3D "--dsName=$dsName" "--dsDir=$outForAds" proj proj
        Test-ExitCode $LASTEXITCODE 'ADS Momentum' $out
    } finally { Pop-Location }
    if (-not (Test-Path -LiteralPath $dataset -PathType Leaf)) {
        throw "Momentum dataset is missing: $dataset"
    }

    # 5. Export Touchstone S-parameters
    $numPorts = 2 * [int]((Get-Content -LiteralPath $endpoints -TotalCount 1) -split '\s+')[1]
    $touchstone = Join-Path $out "$CaseName.s${numPorts}p"
    & "$ads/bin/ds_export.exe" $touchstone -t touchstone -f RI -d $dataset -e *> "$out/export.log"
    if (-not (Test-Path -LiteralPath $touchstone -PathType Leaf)) {
        throw "ADS dataset export failed. See $out/export.log"
    }

    # 6. Compute UCIe VTF metrics using the pure-Python VTF script
    $vtfOut = Join-Path $out 'vtf'
    & python $vtfScript $touchstone --txt $endpoints --def-file $def --out-dir $vtfOut *> "$out/vtf.log"
    Test-ExitCode $LASTEXITCODE 'VTF evaluation' $out
    Write-Output "Completed ADS Momentum + VTF: $touchstone"
} finally {
    $env:PYTHONPATH = $oldPythonPath
    $env:HPEESOF_DIR = $oldAdsPath
    $env:ADS_LICENSE_FILE = $oldLicense
    $env:PATH = $oldPath
    Pop-Location
}
