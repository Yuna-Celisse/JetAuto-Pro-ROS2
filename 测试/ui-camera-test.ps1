$ErrorActionPreference='Stop'
$root=Split-Path $PSScriptRoot -Parent
$env:JETAUTO_CAMERA_TEST='1'
try{
 & powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$root\Arm\Panel.ps1"
 if($LASTEXITCODE -ne 0){throw "Dual camera UI test failed, exit code $LASTEXITCODE"}
}finally{
 Remove-Item Env:JETAUTO_CAMERA_TEST -ErrorAction SilentlyContinue
}
