# 一键打包脚本：先 PyInstaller 瘦身打包，再调用 NSIS (zlib 开源免费商用) 生成单个 Setup.exe 安装包
$ErrorActionPreference = "Stop"

$ProjectRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $ProjectRoot

$CondaEnv = "D:\Miniforge3\envs\rebot_assistant"
$env:PATH = "$CondaEnv\Library\bin;" + $env:PATH

Write-Host "[1/2] Running PyInstaller..." -ForegroundColor Cyan
& "$CondaEnv\python.exe" -m PyInstaller --noconfirm --clean ReBotAssistant.spec
if ($LASTEXITCODE -ne 0) {
    throw "PyInstaller failed with exit code $LASTEXITCODE"
}

$MakensisCandidates = @(
    "C:\Program Files (x86)\NSIS\makensis.exe",
    "C:\Program Files\NSIS\makensis.exe",
    "D:\NSIS\makensis.exe"
)
$Makensis = $MakensisCandidates | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $Makensis) {
    $cmd = Get-Command makensis -ErrorAction SilentlyContinue
    if ($cmd) { $Makensis = $cmd.Source }
}

if ($Makensis) {
    New-Item -ItemType Directory -Force -Path "$ProjectRoot\dist_installer" | Out-Null
    Write-Host "[2/2] Building single-file installer with NSIS ($Makensis)..." -ForegroundColor Cyan
    & $Makensis "installer\reBotAssistant.nsi"
    if ($LASTEXITCODE -ne 0) {
        throw "NSIS failed with exit code $LASTEXITCODE"
    }
    Write-Host "[DONE] Installer created under: $ProjectRoot\dist_installer\" -ForegroundColor Green
} else {
    Write-Host "[INFO] PyInstaller build complete: $ProjectRoot\dist\reBot Assistant\" -ForegroundColor Green
    Write-Host "[INFO] NSIS not detected. Install via: winget install NSIS.NSIS, then re-run this script." -ForegroundColor Yellow
}
