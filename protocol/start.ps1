[CmdletBinding()]
param(
    [string]$Python = $env:COMMONPARKING_PYTHON,
    [string]$MatlabRoot = $env:COMMONPARKING_MATLAB_ROOT,
    [string]$Hsl = $env:COMMONPARKING_HSL,
    [string]$HslDeps = $env:COMMONPARKING_HSL_DEPS,
    [string]$Zig = $env:COMMONPARKING_ZIG,
    [string]$Output,
    [switch]$Replay,
    [string]$Planner,
    [switch]$VerifyOnly,
    [switch]$CheckOnly,
    [switch]$Smoke,
    [switch]$Resume,
    [switch]$Interactive
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
if ($Planner -and !$Replay) { throw 'Use -Planner with -Replay.' }
if (([int]$Replay.IsPresent + [int]$VerifyOnly.IsPresent + [int]$CheckOnly.IsPresent + [int]$Smoke.IsPresent) -gt 1) { throw 'Choose one mode.' }
if ($Resume -and (!$Output -or $Replay -or $Smoke -or $VerifyOnly)) { throw 'Resume requires an explicit full-campaign Output directory.' }
$env:PYTHONUTF8='1'
$env:PYTHONDONTWRITEBYTECODE='1'
$env:PYTHONNOUSERSITE='1'
$env:PYTHONPATH=''
$env:PYTHONHOME=''
function Select-CPFile([string]$Prompt,[string]$Filter) {
    if (!$Interactive) { throw $Prompt }
    Add-Type -AssemblyName System.Windows.Forms
    $dialog = New-Object System.Windows.Forms.OpenFileDialog
    try {
        $dialog.Title=$Prompt
        $dialog.Filter=$Filter
        if ($dialog.ShowDialog() -ne 'OK') { throw $Prompt }
        return $dialog.FileName
    } finally { $dialog.Dispose() }
}
function Find-CPInterpreter {
    $paths = @()
    if ($Python) { $paths += $Python }
    else {
        $py = Get-Command py.exe -ErrorAction SilentlyContinue
        if ($py -and $py.Source -notmatch '\\WindowsApps\\') {
            $paths += & $py.Source -3.12 -c 'import sys;print(sys.executable)' 2>$null
        }
        $paths += @(Get-Command python.exe -All -ErrorAction SilentlyContinue | Select-Object -ExpandProperty Source)
        foreach ($reg in @('HKCU:\Software\Python\PythonCore\3.12\InstallPath','HKLM:\Software\Python\PythonCore\3.12\InstallPath')) {
            if (Test-Path $reg) { $paths += Join-Path (Get-Item $reg).GetValue('') 'python.exe' }
        }
        $paths += Join-Path $env:LOCALAPPDATA 'Programs\Python\Python312\python.exe'
    }
    foreach ($candidate in $paths) {
        if (!$candidate -or $candidate -match '\\WindowsApps\\' -or !(Test-Path -LiteralPath $candidate -PathType Leaf)) {continue}
        $ok = & $candidate -c 'import sys;print(int(sys.version_info[:2]==(3,12) and sys.maxsize>2**32))'
        if ($LASTEXITCODE -eq 0 -and $ok -eq '1') { return (Resolve-Path -LiteralPath $candidate).Path }
    }
    $p = Select-CPFile 'Select 64-bit Python 3.12 (python.exe), or supply -Python.' 'Python|python.exe'
    & $p -c 'import sys;sys.exit(0 if sys.version_info[:2]==(3,12) and sys.maxsize>2**32 else 1)'
    if ($LASTEXITCODE) {throw 'Expected 64-bit Python 3.12.'}
    return $p
}
$Python = Find-CPInterpreter
Write-Host "Python: $Python"
if ($VerifyOnly) {
    Push-Location -LiteralPath $root
    try {
        & $Python -B protocol/verify_download.py
        if ($LASTEXITCODE) { throw 'Download verification failed.' }
    } finally { Pop-Location }
    return
}
if (!$MatlabRoot) {
    $mat = Get-Command matlab.exe -ErrorAction SilentlyContinue
    if ($mat) { $MatlabRoot=Split-Path (Split-Path $mat.Source) }
    else {
        $mat = Get-ChildItem (Join-Path $env:ProgramFiles 'MATLAB\R*\bin\matlab.exe') -File -ErrorAction SilentlyContinue | Sort-Object FullName -Descending | Select-Object -First 1
        if ($mat) { $MatlabRoot=Split-Path (Split-Path $mat.FullName) }
    }
}
if (!$MatlabRoot) { $MatlabRoot=Split-Path (Split-Path (Select-CPFile 'Select MATLAB bin\matlab.exe or supply -MatlabRoot.' 'MATLAB|matlab.exe')) }
if (!$Replay) {
if (!$Hsl) {
    foreach ($dir in ($env:PATH -split ';')) {
        if ($dir -and [IO.Directory]::Exists($dir) -and [IO.File]::Exists([IO.Path]::Combine($dir,'libhsl.dll'))) {
            $Hsl=[IO.Path]::Combine($dir,'libhsl.dll');break
        }
    }
}
if (!$Hsl) { $Hsl=Select-CPFile 'Select a licensed COIN-HSL DLL with MA57 or supply -Hsl.' 'HSL library|*.dll' }
if (!(Test-Path -LiteralPath $Hsl -PathType Leaf)) {throw 'Supply a licensed HSL library with MA57.'}
}
if (!$Output) { $Output=Join-Path (Split-Path $root) ('CommonParking-run-'+(Get-Date -Format 'yyyyMMdd-HHmmss')) }
$Output=$ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Output)
Write-Host "Output: $Output"
if (!$Zig) {
    $zigCmd=Get-Command zig.exe -ErrorAction SilentlyContinue
    if ($zigCmd -and ((& $zigCmd.Source version) -eq '0.13.0')) { $Zig=$zigCmd.Source }
}
$requirements=Join-Path $PSScriptRoot 'requirements.txt'
function Test-CPEnvironment([string]$Exe) {
    if (!(Test-Path -LiteralPath $Exe -PathType Leaf)) {return $false}
    & $Exe -B (Join-Path $PSScriptRoot 'check_environment.py') ([int](!$Zig))
    return ($LASTEXITCODE -eq 0)
}
if (!(Test-CPEnvironment $Python)) {
    $venv=Join-Path $env:LOCALAPPDATA 'CommonParking\py312-casadi372'
    $exe=Join-Path $venv 'Scripts\python.exe'
    if (!(Test-Path -LiteralPath $exe -PathType Leaf)) {
        & $Python -m venv $venv
        if ($LASTEXITCODE){throw 'Creating the private Python environment failed.'}
    }
    if (!(Test-CPEnvironment $exe)) {
        $argsInstall=@('-m','pip','install','--only-binary=:all:','-r',$requirements)
        if (!$Zig){$argsInstall+='ziglang==0.13.0'}
        & $exe @argsInstall
        if ($LASTEXITCODE -or !(Test-CPEnvironment $exe)){throw 'Python package installation failed. See SETUP.md.'}
    }
    $Python=$exe
}
if (!$Zig) { $Zig=& $Python -B -c 'import sys, ziglang, pathlib; print(pathlib.Path(ziglang.__file__).parent / sys.argv[1])' zig.exe }
if (!(Test-Path -LiteralPath $Zig -PathType Leaf) -or ((& $Zig version) -ne '0.13.0')) {throw 'Expected Zig 0.13.0.'}
if ($Replay) {
    if (Test-Path -LiteralPath $Output) {throw 'Use a new replay directory.'}
    & $Python -B -c 'from pathlib import Path; import sys; a,b=map(lambda x:Path(x).resolve(),sys.argv[1:]);sys.exit(1 if a.is_relative_to(b) or b.is_relative_to(a) else 0)' $Output $root
    if ($LASTEXITCODE) {throw 'Choose a replay directory outside the repository.'}
    $run=Join-Path $Output 'replay'
    $env:COMMONPARKING_NATIVE_DIR=Join-Path $Output 'native'
    $env:COMMONPARKING_RUN=$run
    $env:COMMONPARKING_PYTHON=$Python
    $env:COMMONPARKING_ZIG=$Zig
    $env:COMMONPARKING_NMPC_LIB=Join-Path $env:COMMONPARKING_NATIVE_DIR 'segment_nmpc.dll'
    $env:ZIG_GLOBAL_CACHE_DIR=Join-Path $Output 'zig-cache'
    $env:ZIG_LOCAL_CACHE_DIR=Join-Path $Output 'zig-local-cache'
    $env:OMP_NUM_THREADS='1';$env:OPENBLAS_NUM_THREADS='1';$env:MKL_NUM_THREADS='1'
    $env:CP_PUBLIC_PLANNER=[string]$Planner
    $pick=@()
    if ($Planner) {$pick=@('--planner',$Planner)}
    Push-Location -LiteralPath $root
    try {
        New-Item -ItemType Directory -Path $env:COMMONPARKING_NATIVE_DIR -Force | Out-Null
        & $Python -B results/trial_evidence.py --verify --archives results/evidence --unpack-to $run @pick
        if ($LASTEXITCODE){throw 'Archive verification failed.'}
        & $Python -B scoring/build_nmpc.py --cc $Zig --output $env:COMMONPARKING_NMPC_LIB
        if ($LASTEXITCODE){throw 'Controller build failed.'}
        $log=Join-Path $Output 'export.log'
        $batch='"BuildNativeModules(getenv(''COMMONPARKING_ZIG''));addpath(''scoring'');ExportPublishedReceipts(getenv(''COMMONPARKING_RUN''),getenv(''CP_PUBLIC_PLANNER''))"'
        $proc=Start-Process -FilePath (Join-Path $MatlabRoot 'bin\matlab.exe') -Wait -WindowStyle Hidden -PassThru -WorkingDirectory $root -ArgumentList @('-wait','-singleCompThread','-logfile',('"'+$log+'"'),'-batch',$batch)
        if ($proc.ExitCode){throw "MATLAB export failed. Read $log"}
        & $Python -B results/replay_portable.py --work $run --report (Join-Path $Output 'replayed.csv') @pick
        if ($LASTEXITCODE){throw 'Recorded controls and scores did not match.'}
    } finally {Pop-Location}
    Write-Host "Replay complete. Files: $Output"
    return
}
$opt=@{MatlabRoot=$MatlabRoot;Python=$Python;Zig=$Zig;Hsl=$Hsl;HslDeps=$HslDeps;Output=$Output}
& (Join-Path $PSScriptRoot 'run_windows.ps1') @opt -CheckOnly:($Smoke -or $CheckOnly) -Resume:$Resume
if ($Smoke) {
    Push-Location -LiteralPath $root
    try {
        $log=Join-Path $Output 'smoke.log'
        $proc=Start-Process -FilePath (Join-Path $MatlabRoot 'bin\matlab.exe') -Wait -WindowStyle Hidden -PassThru -WorkingDirectory $root -ArgumentList @('-wait','-singleCompThread','-logfile',('"'+$log+'"'),'-batch','"addpath(''protocol'');SmokePlanners"')
        if ($proc.ExitCode){throw "MATLAB failed. Read $log"}
        $run=Join-Path $Output 'run'
        & $Python -B scoring/fresh_batch.py --native (Join-Path $run 'native') --receipts (Join-Path $run 'receipts') --out (Join-Path $run 'evaluated') --partial
        if ($LASTEXITCODE){throw 'Smoke evaluation failed.'}
        & $Python -B protocol/check_smoke.py $run
        if ($LASTEXITCODE){throw 'Smoke coverage failed.'}
    } finally {Pop-Location}
}
Write-Host "Completed. Files: $Output"
