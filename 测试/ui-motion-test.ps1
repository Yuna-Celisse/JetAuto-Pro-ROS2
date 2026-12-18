$ErrorActionPreference='Stop'
$root=Split-Path $PSScriptRoot -Parent
$env:JETAUTO_MOTION_TEST='1'
try{
 & powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$root\Arm\Panel.ps1"
 if($LASTEXITCODE -ne 0){throw "3D 动效测试失败，退出码 $LASTEXITCODE"}
}finally{
 Remove-Item Env:JETAUTO_MOTION_TEST -ErrorAction SilentlyContinue
}
