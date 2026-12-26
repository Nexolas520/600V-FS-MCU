# TI Code Composer Studio (CCS 21.0) & C2000Ware Build Guide

## 1. Local Toolchain Paths (Pre-Configured in `build_c2000.ps1`)
- **TI CCS:** `C:\ti\ccs2100\ccs`
- **TI C2000 Compiler:** `C:\ti\ccs2100\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\bin\cl2000.exe`
- **C2000Ware:** `C:\ti\c2000\C2000Ware_5_00_00_00` (`driverlib\f28004x`, `device_support\f28004x`)

## 2. One-Command CLI Build (PowerShell)
```powershell
# Phase 1 Bench/Demo (120 V QS Motor 20 kW, Hall):
powershell -ExecutionPolicy Bypass -File .\firmware\ccs_project\build_c2000.ps1 -Profile QS20KW_DEMO

# Stage-A Bring-Up (No-HV Open-Loop V/f on LAUNCHXL-F280049C):
powershell -ExecutionPolicy Bypass -File .\firmware\ccs_project\build_c2000.ps1 -Profile QS20KW_DEMO -OpenLoopVf

# Phase 2 Competition (600 V Emrax 208 HV, AD2S1210 Resolver):
powershell -ExecutionPolicy Bypass -File .\firmware\ccs_project\build_c2000.ps1 -Profile EMRAX208_HV
```

## 3. Importing into TI CCS 21.0 GUI
1. Open **CCS 21.0** → *File → New → CCS Project* → Target: `TMS320F280049C`, Connection: `Texas Instruments XDS110 USB Debug Probe` (2-pin cJTAG `1149.7` mode!).
2. Link `firmware/src/` folders (`config/`, `bsp/`, `hal/`, `motor_ctrl/`, `safety/`, `comms/`, `main.c`) plus `C2000Ware\device_support\f28004x\common\source\device.c` and `f28004x_codestartbranch.asm`.
3. Add include paths: `${C2000WARE}/driverlib/f28004x/driverlib`, `${C2000WARE}/device_support/f28004x/common/include`, and `${PROJECT_ROOT}/../src`.
4. Link `${C2000WARE}/driverlib/f28004x/driverlib/ccs/Release/driverlib_eabi.lib` and `28004x_generic_flash_lnk.cmd`.
5. Define `CPU1`, `_FLASH`, and either `TARGET_PROFILE_QS20KW_DEMO` or `TARGET_PROFILE_EMRAX208_HV`.

## 4. Host-Side C99 Unit Tests (`gcc`)
```powershell
$srcs = @("firmware/tests/test_firmware.c","firmware/src/motor_ctrl/foc_math.c","firmware/src/safety/safety_sm.c","firmware/src/comms/can_protocol.c","firmware/src/hal/hal_inverter.c","firmware/src/bsp/board_init.c","firmware/src/main.c")
gcc -std=c99 -O2 -Wall -Wextra -Werror -DUNIT_TEST_BUILD -DTARGET_PROFILE_EMRAX208_HV -Ifirmware/src $srcs -lm -o test_emrax.exe
.\test_emrax.exe
```
