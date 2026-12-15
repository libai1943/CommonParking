param(
 [Parameter(Mandatory=$true)][string]$Zig,
 [Parameter(Mandatory=$true)][string]$Casadi,
 [Parameter(Mandatory=$true)][string]$MATLAB,
 [string]$OutputDirectory = (Join-Path ([System.IO.Path]::GetTempPath()) 'CommonParking/point-potential/win64')
)
$ErrorActionPreference='Stop'
New-Item -ItemType Directory -Force -Path $OutputDirectory | Out-Null
$OutputDirectory=(Resolve-Path -LiteralPath $OutputDirectory).Path
Push-Location -LiteralPath $PSScriptRoot
try {
  & $Zig cc -O3 -ffp-contract=off -Wno-dll-attribute-on-redeclaration -I "$Casadi/include/coin-or" 'interval.c' 'full_ipopt.c' "$Casadi/libipopt.dll.a" -o "$OutputDirectory/full_ipopt.exe"
  if($LASTEXITCODE -ne 0){throw 'IPOPT adapter build failed'}
  & $Zig cc -shared -O3 -ffp-contract=off -static -Wno-dll-attribute-on-redeclaration -I "$MATLAB/extern/include" 'point_full_mex.c' "$MATLAB/extern/lib/win64/microsoft/libmex.lib" "$MATLAB/extern/lib/win64/microsoft/libmx.lib" -o "$OutputDirectory/point_full_mex.mexw64"
  if($LASTEXITCODE -ne 0){throw 'MATLAB full-point check build failed'}
} finally {
  Pop-Location
}
