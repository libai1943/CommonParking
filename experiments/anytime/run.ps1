[CmdletBinding()]
param(
    [string]$Output,
    [string]$Planner,
    [ValidateRange(1,12)][int]$CaseId,
    [ValidateRange(1,30)][int]$Trial,
    [ValidateRange(1,61)][int]$Workers = 1,
    [switch]$Resume,
    [switch]$ListOnly,
    [switch]$Interactive,
    [string]$Python = $env:COMMONPARKING_PYTHON,
    [string]$MatlabRoot = $env:COMMONPARKING_MATLAB_ROOT,
    [string]$Hsl = $env:COMMONPARKING_HSL,
    [string]$HslDeps = $env:COMMONPARKING_HSL_DEPS,
    [string]$Zig = $env:COMMONPARKING_ZIG
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$roster = Get-Content -Raw -LiteralPath (Join-Path $PSScriptRoot 'roster.json') | ConvertFrom-Json
$methods = @($roster.PSObject.Properties.Name)
$registry = Get-Content -Raw -LiteralPath (Join-Path $root 'protocol\evaluated_methods.json') | ConvertFrom-Json
$survey = Get-Content -Raw -LiteralPath (Join-Path $root 'survey\roster.json') | ConvertFrom-Json
$repeats = @{}
foreach ($entry in $registry) {
    if ($entry.planner -cnotin $methods) { continue }
    if ($repeats.ContainsKey($entry.planner) -or $entry.trials -notin 1,30 -or
        $roster.($entry.planner) -ne $entry.trials -or $survey.($entry.planner).repetitions -ne $entry.trials) {
        throw "Unregistered survey planner or trial count mismatch for $($entry.planner)."
    }
    $repeats[$entry.planner] = $entry.trials
}
if ($methods.Count -ne 12 -or $repeats.Count -ne $methods.Count -or ($repeats.Values | Measure-Object -Sum).Sum * 12 -ne 2580) {
    throw 'The design requires 12 methods and 2580 calls.'
}
if ($Planner -and $Planner -cnotin $methods) { throw "Choose one planner from $($methods -join ', ')." }
if ($CaseId -and !$Planner) { throw 'Use -CaseId with -Planner.' }
if ($Trial -and (!$CaseId -or $Trial -gt $repeats[$Planner])) { throw 'Choose a registered trial with -Planner and -CaseId.' }
if ($Resume -and !$Output) { throw 'Specify the existing directory with -Output when resuming.' }

# Round-robin order gives every method and case a first attempt before repeat 2.
$tasks = @(foreach ($r in 1..30) {
    if ($Trial -and $Trial -ne $r) { continue }
    foreach ($c in 1..12) {
        if ($CaseId -and $CaseId -ne $c) { continue }
        foreach ($name in $methods) {
            if (($Planner -and $name -ne $Planner) -or $r -gt $repeats[$name]) { continue }
            '{0}_{1:00}_{2:00}' -f $name,$c,$r
        }
    }
})
Write-Host "Selected $($tasks.Count) calls."
if ($ListOnly) { $tasks; return }
if ($env:COMMONPARKING_TUNING) { throw 'Clear COMMONPARKING_TUNING to use the registered settings.' }

if (!$Output) { $Output = Join-Path (Split-Path $root) ('CommonParking-anytime-' + (Get-Date -Format 'yyyyMMdd-HHmmss')) }
$outDir = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Output)
$calls = Join-Path $outDir 'calls'
$stamp = Join-Path $outDir 'anytime-sources.json'
$lock = Join-Path $outDir 'anytime.lock'
if (Test-Path -LiteralPath $lock) { throw "Check the previous worker before resuming. Lock found at $lock" }
if ($Resume -and (!(Test-Path -LiteralPath $stamp -PathType Leaf) -or
                  !(Test-Path -LiteralPath (Join-Path $outDir 'build.json') -PathType Leaf))) {
    throw 'Resume requires a previously initialized anytime experiment.'
}
$options = @{Output=$outDir; Python=$Python; MatlabRoot=$MatlabRoot; Hsl=$Hsl; HslDeps=$HslDeps; Zig=$Zig}
& (Join-Path $root 'protocol\start.ps1') @options -CheckOnly -Resume:$Resume -Interactive:$Interactive

# The preflight resolves Python (possibly a local venv), MATLAB and all native libraries.
$exe = $env:COMMONPARKING_PYTHON
$matlab = Join-Path $env:CP_BUILD_MATLAB 'bin\matlab.exe'
$worker = [IO.File]::Open($lock, 'CreateNew', 'Write', 'None')
Push-Location -LiteralPath $root
try {
    $probe = @'
from pathlib import Path
import json, sys
sys.path.insert(0, 'protocol')
from source_manifest import digest, source_manifest
from experiments.anytime.score import METHODS, registry
if tuple(sys.argv[1:]) != METHODS:
    raise SystemExit('Planner list differs from score.py')
registry()
data = source_manifest()
data['experiment'] = digest(p for sub in ('experiments/anytime','scoring','evaluation')
                            for p in Path(sub).resolve().rglob('*') if p.suffix in ('.m','.py','.c','.h','.json'))
print(json.dumps(data, sort_keys=True))
'@
    $identity = & $exe -B -c $probe @methods
    if ($LASTEXITCODE -ne 0) { throw 'Could not verify experiment sources.' }
    if ($Resume) {
        if ([IO.File]::ReadAllText($stamp) -cne $identity) { throw 'Experiment sources changed. Use a new directory.' }
    } else {
        [IO.File]::WriteAllText($stamp, $identity)
    }
    [IO.Directory]::CreateDirectory($calls) | Out-Null
    $attempt = Join-Path $outDir ('logs\' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff'))
    [IO.Directory]::CreateDirectory($attempt) | Out-Null
    $queue = Join-Path $attempt 'queue.txt'
    [IO.File]::WriteAllLines($queue, [string[]]$tasks, [Text.Encoding]::ASCII)
    $env:FULL_TRIALS = $calls
    $env:FULL_QUEUE = $queue
    $log = Join-Path $attempt 'capture.log'
    $batch = '"addpath(fullfile(''experiments'',''anytime''));CaptureQueue(getenv(''FULL_TRIALS''),getenv(''FULL_QUEUE''))"'
    $process = Start-Process -FilePath $matlab -WorkingDirectory $root -WindowStyle Hidden -Wait -PassThru -ArgumentList @(
        '-wait','-singleCompThread','-logfile',('"' + $log + '"'),'-batch',$batch)
    if ($process.ExitCode -ne 0) { throw "Capture stopped. Inspect $log and any incomplete call before resuming." }

    # Keep prior summaries. The scorer skips calls which already have scores.json.
    foreach ($artifact in 'candidates.csv','figure') {
        $path = Join-Path $outDir $artifact
        if (Test-Path -LiteralPath $path) { Copy-Item -LiteralPath $path -Destination $attempt -Recurse }
    }
    & $exe -B experiments/anytime/score.py $outDir --workers $Workers --plot
    if ($LASTEXITCODE -ne 0) { throw 'Offline evaluation failed. Inspect evaluation_error.txt in the reported call.' }
    $missing = @($tasks | Where-Object { !(Test-Path -LiteralPath (Join-Path $calls "$_\scores.json") -PathType Leaf) })
    if (Test-Path -LiteralPath (Join-Path $calls 'STOP')) {
        Write-Host "Paused. $($missing.Count) selected calls remain."
    } elseif ($missing.Count) {
        throw "Missing scores for $($missing.Count) selected calls, starting with $($missing[0])."
    }
    Write-Host "Experiment files in $outDir"
} finally {
    Pop-Location
    $worker.Dispose()
    Remove-Item -LiteralPath $lock
}
