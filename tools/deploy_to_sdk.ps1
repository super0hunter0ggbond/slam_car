<#
.SYNOPSIS
    把仓库里的 firmware/ 铺进 TI MSPM0 SDK 根目录，让 Keil 的 ..\..\source 相对路径能解析。

.NOTES
    本文件必须保存为 UTF-8 with BOM。
    Windows PowerShell 5.1 对无 BOM 的 .ps1 会按系统 ANSI(GBK) 解析，中文注释直接导致语法错误。
    若提示"未对文件进行数字签名"：
        powershell -ExecutionPolicy Bypass -File .\tools\deploy_to_sdk.ps1 -SdkPath C:\ti\mspm0_sdk_2_09_00_00

.DESCRIPTION
    Keil 工程的包含路径是 ..\..\source\...，syscfg.bat 还会从工程目录逐级向上找
    .metadata\product.json。所以 firmware\keil\ 必须在 <SDK>\firmware\keil\。

.EXAMPLE
    .\deploy_to_sdk.ps1 -SdkPath C:\ti\mspm0_sdk_2_09_00_00 -RepoPath D:\code\slam_car

.EXAMPLE
    # 只检查不复制
    .\deploy_to_sdk.ps1 -SdkPath C:\ti\mspm0_sdk_2_09_00_00 -WhatIf
#>
[CmdletBinding(SupportsShouldProcess)]
param(
    [Parameter(Mandatory)][string]$SdkPath,
    [string]$RepoPath = (Split-Path -Parent $PSScriptRoot)
)

$ErrorActionPreference = 'Stop'

function Info($m) { Write-Host "  $m" }
function Ok($m)   { Write-Host "  [OK] $m"   -ForegroundColor Green }
function Fail($m) { Write-Host "  [!!] $m"   -ForegroundColor Red }

Write-Host "`n== 1/3 校验 SDK ==" -ForegroundColor Cyan
if (-not (Test-Path -LiteralPath $SdkPath)) {
    Fail "SDK 目录不存在：$SdkPath"
    exit 1
}
$SdkPath = (Resolve-Path -LiteralPath $SdkPath).Path

$marker = Join-Path $SdkPath '.metadata\product.json'
if (-not (Test-Path -LiteralPath $marker)) {
    Fail "找不到 $marker —— 这不是 MSPM0 SDK 根目录"
    Info "SDK 根目录下应有 .metadata\ 和 source\ 两个文件夹"
    exit 1
}
Ok ".metadata\product.json"

$driverlib = Join-Path $SdkPath 'source\ti\driverlib'
if (-not (Test-Path -LiteralPath $driverlib)) {
    Fail "找不到 source\ti\driverlib —— SDK 不完整"
    exit 1
}
Ok "source\ti\driverlib"

$product = Get-Content -LiteralPath $marker -Raw | ConvertFrom-Json
if ($product.PSObject.Properties.Name -contains 'version') {
    Info "SDK 版本：$($product.version)（本项目验证过 2.09.00.00）"
}

Write-Host "`n== 2/3 校验仓库 ==" -ForegroundColor Cyan
$src = Join-Path $RepoPath 'firmware'
if (-not (Test-Path -LiteralPath (Join-Path $src 'empty.syscfg'))) {
    Fail "找不到 $src\empty.syscfg —— -RepoPath 指错了吗？"
    exit 1
}
Ok "firmware\empty.syscfg"
$projFile = Get-ChildItem -LiteralPath (Join-Path $src 'keil') -Filter '*.uvprojx' -ErrorAction SilentlyContinue | Select-Object -First 1
if (-not $projFile) {
    Fail "firmware\keil 下没有 .uvprojx"
    exit 1
}
Ok $projFile.Name

Write-Host "`n== 3/3 复制到 <SDK>\firmware ==" -ForegroundColor Cyan
$dst = Join-Path $SdkPath 'firmware'
if (-not $PSCmdlet.ShouldProcess($dst, 'robocopy firmware')) {
    Info "WhatIf：将复制 $src → $dst"
    exit 0
}

# /MIR 会删掉目标里多余的文件，保证仓库是唯一真源
$rc = robocopy $src $dst /MIR /XD Objects Listings __pycache__ .git `
    /XF '*.uvguix.*' '*.bak' '*.map' '*.log' /NFL /NDL /NJH /NJS /NP
if ($LASTEXITCODE -ge 8) {
    Fail "robocopy 失败，退出码 $LASTEXITCODE"
    exit 1
}
Ok "已同步（robocopy 退出码 $LASTEXITCODE）"

# 复制后复查关键文件
$check = @(
    (Join-Path $dst 'keil\empty_LP_MSPM0G3507_nortos_keil.uvprojx'),
    (Join-Path $dst 'empty.c'),
    (Join-Path $dst 'ti_msp_dl_config.h'),
    (Join-Path $dst 'app\pid_app.c'),
    (Join-Path $dst 'syscfg.bat')
)
foreach ($f in $check) {
    if (-not (Test-Path -LiteralPath $f)) { Fail "缺文件：$f"; exit 1 }
}
Ok "关键文件齐全"

Write-Host ""
Write-Host "下一步：" -ForegroundColor Cyan
Info "1) Keil 打开 $dst\keil\$($projFile.Name)"
Info "2) F7 编译（会自动调用 syscfg.bat 生成 ti_msp_dl_config.c/h）"
Info "3) 接 SWD（PA19 SWDIO / PA20 SWCLK）烧录"
Info "4) 上电后静止 3~5 秒等 IMU 校准，再插雷达"
Write-Host ""
