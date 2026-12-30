[CmdletBinding()]
param(
    [Parameter(Mandatory=$true)] [string] $MatlabRoot,
    [Parameter(Mandatory=$true)] [string] $Python,
    [Parameter(Mandatory=$true)] [string] $Zig,
    [Parameter(Mandatory=$true)] [string] $Hsl,
    [Parameter(Mandatory=$true)] [string] $Output,
    [string] $HslDeps = '',
    [switch] $Resume,
    [switch] $CheckOnly
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
function Resolve-CPFile([string]$Path) {
    if (!(Test-Path -LiteralPath $Path -PathType Leaf)) { throw "Required file missing: $Path" }
    return (Resolve-Path -LiteralPath $Path).Path
}
function Invoke-CPPython {
    & $Python -B @args
    if ($LASTEXITCODE -ne 0) { throw "Python failed with exit code $LASTEXITCODE" }
}
function Invoke-CPMatlab([string]$Expression, [string]$LogName) {
    $log = Join-Path $outDir $LogName
    $process = Start-Process -FilePath $matlab -ArgumentList @('-wait','-singleCompThread','-logfile',('"' + $log + '"'),'-batch',('"' + $Expression + '"')) -WorkingDirectory $root -WindowStyle Hidden -PassThru -Wait
    if ($process.ExitCode -ne 0) { throw "MATLAB failed. Read $log" }
}
$matlab = Resolve-CPFile (Join-Path $MatlabRoot 'bin\matlab.exe')
$MatlabRoot = (Resolve-Path -LiteralPath $MatlabRoot).Path
$Python = Resolve-CPFile $Python
$Zig = Resolve-CPFile $Zig
$Hsl = Resolve-CPFile $Hsl
$outDir = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Output)
& $Python -B -c 'from pathlib import Path; import sys; a,b=map(lambda x:Path(x).resolve(),sys.argv[1:]);sys.exit(1 if a.is_relative_to(b) or b.is_relative_to(a) else 0)' $outDir $root
if ($LASTEXITCODE -ne 0) { throw 'Choose an output directory separate from the source checkout.' }
if ((Test-Path -LiteralPath $outDir) -and !$Resume -and (Get-ChildItem -LiteralPath $outDir -Force | Select-Object -First 1)) {
    throw 'Use an empty output directory or -Resume for this exact experiment.'
}
$run = Join-Path $outDir 'run'
$native = Join-Path $outDir 'native'
$release = Join-Path $outDir 'publication'
foreach ($dir in @($outDir,$native,$run)) { New-Item -ItemType Directory -Force -Path $dir | Out-Null }
if (Test-Path -LiteralPath (Join-Path $run 'running.lock')) { throw 'Worker lock present.' }
$env:OMP_NUM_THREADS = '1'
$env:OPENBLAS_NUM_THREADS = '1'
$env:MKL_NUM_THREADS = '1'
$env:PYTHONUTF8 = '1'
$env:COMMONPARKING_PYTHON = $Python
$env:COMMONPARKING_WORK = Join-Path $outDir 'solver_jobs'
$env:COMMONPARKING_TUNING = ''
$env:COMMONPARKING_REPEAT_SEED = ''
$env:COMMONPARKING_PLANNER_SHA256 = ''
$env:COMMONPARKING_NATIVE_DIR = $native
$env:COMMONPARKING_HSL = $Hsl
$env:COMMONPARKING_HSL_DEPS = $HslDeps
$env:COMMONPARKING_NMPC_LIB = Join-Path $native 'segment_nmpc.dll'
$env:COMMONPARKING_RUN = $run
$env:COMMONPARKING_ZIG = $Zig
$env:ZIG_GLOBAL_CACHE_DIR = Join-Path $native 'zig-cache'
$env:ZIG_LOCAL_CACHE_DIR = Join-Path $native 'zig-local-cache'
foreach ($tag in @('CC','HC','HCR','BL_DIJKSTRA','BICCHI_TANGENTS','HJBA')) {
    [Environment]::SetEnvironmentVariable(('COMMONPARKING_'+$tag+'_DIR'), $native, 'Process')
}
Push-Location -LiteralPath $root
try {
    Invoke-CPPython common/casadi/check_ma57.py
    Invoke-CPPython -c 'import matplotlib, xlsxwriter, scipy, numpy, casadi'
    $env:CP_BUILD_NATIVE = $native
    $env:CP_BUILD_MATLAB = $MatlabRoot
    $env:CP_BUILD_ZIG = $Zig
    $stampFile = Join-Path $outDir 'build.json'
    if ($Resume -and (Test-Path -LiteralPath $stampFile)) {
        Invoke-CPPython protocol/build_manifest.py --check $stampFile
        Invoke-CPMatlab "c=CheckPlannerSetup();assert(all(c.Found))" 'preflight.log'
    } else {
        Invoke-CPPython scoring/build_nmpc.py --cc $Zig --output $env:COMMONPARKING_NMPC_LIB
        Invoke-CPMatlab "BuildNativeModules(getenv('COMMONPARKING_ZIG'));c=CheckPlannerSetup();assert(all(c.Found))" 'build.log'
        Invoke-CPPython protocol/build_manifest.py --write $stampFile
    }
    if ($CheckOnly) { return }
    Invoke-CPMatlab "RunCampaign(getenv('COMMONPARKING_RUN'))" 'planner.log'
    if (Test-Path -LiteralPath (Join-Path $run 'pause')) { Write-Output 'Paused between calls.'; return }
    Invoke-CPPython results/audit_fresh.py --run $run
    Invoke-CPMatlab "ExportBatch(getenv('COMMONPARKING_RUN'))" 'receipts.log'
    Invoke-CPPython scoring/fresh_batch.py --native (Join-Path $run 'native') --receipts (Join-Path $run 'receipts') --out (Join-Path $run 'evaluated')
    $checkout = Join-Path $outDir 'CommonParking'
    if (Test-Path -LiteralPath $release) {
        $suffix = [Guid]::NewGuid().ToString('N').Substring(0,8)
        $release = Join-Path $outDir "publication-$suffix"
        $checkout = Join-Path $outDir "CommonParking-$suffix"
    }
    Invoke-CPPython results/release_fresh.py --run $run --out $release
    Invoke-CPPython results/workbook.py --stage $release
    Invoke-CPPython results/assemble_release.py --stage $release --dest $checkout
    Write-Output "Verified results and checkout in $release and $checkout"
} finally { Pop-Location }
