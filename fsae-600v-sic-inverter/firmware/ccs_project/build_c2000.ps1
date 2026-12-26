<#
.SYNOPSIS
  Command-line TI C2000 (cl2000) build script for TMS320F280049CPMS Firmware.
.PARAMETER Profile
  QS20KW_DEMO (Phase 1 120V Hall) or EMRAX208_HV (Phase 2 600V Resolver).
.PARAMETER OpenLoopVf
  Set -OpenLoopVf to compile Stage-A no-sensor open-loop V/f bring-up build.
#>
param(
    [ValidateSet("QS20KW_DEMO", "EMRAX208_HV")]
    [string]$Profile = "QS20KW_DEMO",
    [switch]$OpenLoopVf
)

$ErrorActionPreference = "Stop"

$CL2000   = "C:\ti\ccs2100\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\bin\cl2000.exe"
$C2000W   = "C:\ti\c2000\C2000Ware_5_00_00_00"
$CGT_INC  = "C:\ti\ccs2100\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\include"
$CGT_LIB  = "C:\ti\ccs2100\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\lib"
$ROOT     = Split-Path -Parent $PSScriptRoot
$SRC      = Join-Path $ROOT "src"
$OUT_DIR  = Join-Path $PSScriptRoot "build_$Profile"
New-Item -ItemType Directory -Force -Path $OUT_DIR | Out-Null

$defines = @(
    "--define=CPU1",
    "--define=_FLASH",
    "--define=TARGET_PROFILE_$Profile"
)
if ($OpenLoopVf) {
    $defines += "--define=CTRL_MODE_OPEN_LOOP_VF=1"
}

$includes = @(
    "--include_path=$CGT_INC",
    "--include_path=$C2000W\driverlib\f28004x\driverlib",
    "--include_path=$C2000W\device_support\f28004x\common\include",
    "--include_path=$SRC"
)

$sources = @(
    "$SRC\main.c",
    "$SRC\bsp\board_init.c",
    "$SRC\hal\hal_inverter.c",
    "$SRC\motor_ctrl\foc_math.c",
    "$SRC\safety\safety_sm.c",
    "$SRC\comms\can_protocol.c",
    "$C2000W\device_support\f28004x\common\source\device.c",
    "$C2000W\device_support\f28004x\common\source\f28004x_codestartbranch.asm"
)

$cmdFile = "$C2000W\device_support\f28004x\common\cmd\28004x_generic_flash_lnk.cmd"
$drvLib  = "$C2000W\driverlib\f28004x\driverlib\ccs\Release\driverlib_eabi.lib"
$outElf  = Join-Path $OUT_DIR "fsae_600v_sic_inverter_$Profile.out"
$outMap  = Join-Path $OUT_DIR "fsae_600v_sic_inverter_$Profile.map"

Write-Host "Building TMS320F280049CPMS ELF [$Profile]..." -ForegroundColor Cyan
& $CL2000 `
    -v28 -ml -mt --cla_support=cla2 --float_support=fpu32 --tmu_support=tmu0 --vcu_support=vcu0 `
    --abi=eabi -O2 --opt_for_speed=5 `
    $defines $includes `
    --obj_directory=$OUT_DIR `
    $sources `
    -z -m $outMap --stack_size=0x400 --heap_size=0x200 `
    -i $CGT_LIB --reread_libs --diag_wrap=off --xml_link_info="$OUT_DIR\link_info.xml" `
    --rom_model -o $outElf $cmdFile $drvLib -llibc.a

if ($LASTEXITCODE -ne 0) {
    throw "cl2000 build failed with exit code $LASTEXITCODE"
}
Write-Host "SUCCESS: Built $outElf" -ForegroundColor Green
