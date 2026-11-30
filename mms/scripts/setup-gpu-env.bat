@echo off
setlocal enabledelayedexpansion
chcp 65001 >nul 2>&1

REM ============================================================================
REM PPF-Bone Multi-GPU Sparse Tier Detector & Environment Setup (Windows x64)
REM
REM Automatically detects:
REM   1. NVIDIA GPU name, driver version, Compute Capability (SM), max CUDA ver
REM   2. Best matching sparse CUDA tier (cu13 / cu12 / cpu)
REM   3. Optional external Python environment (--setup-python)
REM
REM Usage:
REM   setup-gpu-env.bat [--check-only] [--tier auto|cu13|cu12|cpu]
REM                     [--setup-python] [--non-interactive]
REM ============================================================================

set "ROOT=%~dp0"
if "%ROOT:~-1%"=="\" set "ROOT=%ROOT:~0,-1%"
set "PLUGIN_DIR=%ROOT%\PPFBone"
set "TIERS_DIR=%ROOT%\cuda_tiers"

set "CHECK_ONLY=0"
set "REQUESTED_TIER=auto"
set "SETUP_PYTHON=0"
set "NON_INTERACTIVE=0"

:parse_args
if "%~1"=="" goto :args_done
if /i "%~1"=="--check-only" (
    set "CHECK_ONLY=1"
    shift
    goto :parse_args
)
if /i "%~1"=="--setup-python" (
    set "SETUP_PYTHON=1"
    shift
    goto :parse_args
)
if /i "%~1"=="--non-interactive" (
    set "NON_INTERACTIVE=1"
    shift
    goto :parse_args
)
if /i "%~1"=="--tier" (
    if "%~2"=="" (
        echo [ERROR] --tier requires a value: auto, cu13, cu12, or cpu
        exit /b 2
    )
    set "REQUESTED_TIER=%~2"
    shift
    shift
    goto :parse_args
)
if /i "%~1"=="--help" goto :usage
if /i "%~1"=="-h" goto :usage
echo [ERROR] Unknown option: %~1
goto :usage

:usage
echo Usage: %~nx0 [--check-only] [--tier auto^|cu13^|cu12^|cpu] [--setup-python] [--non-interactive]
exit /b 0

:args_done
echo ============================================================
echo   PPF-Bone GPU / CUDA Environment Detector ^& Tier Setup
echo ============================================================
echo   Package root : %ROOT%
echo   Plugin dir   : %PLUGIN_DIR%
echo.

REM --- Step 1: Probe NVIDIA GPU via nvidia-smi ---
set "HAS_GPU=0"
set "GPU_NAME=None"
set "DRIVER_VER=0.0"
set "COMPUTE_CAP=0.0"
set "SM_INT=0"
set "MAX_CUDA_MAJOR=0"
set "MAX_CUDA_MINOR=0"

where nvidia-smi >nul 2>&1
if errorlevel 1 (
    if exist "%ProgramFiles%\NVIDIA Corporation\NVSMI\nvidia-smi.exe" (
        set "NVIDIA_SMI=%ProgramFiles%\NVIDIA Corporation\NVSMI\nvidia-smi.exe"
    ) else if exist "%SystemRoot%\System32\nvidia-smi.exe" (
        set "NVIDIA_SMI=%SystemRoot%\System32\nvidia-smi.exe"
    ) else (
        set "NVIDIA_SMI="
    )
) else (
    set "NVIDIA_SMI=nvidia-smi"
)

if not defined NVIDIA_SMI goto :after_gpu_probe
for /f "usebackq tokens=1-3 delims=," %%A in (`"%NVIDIA_SMI%" --query-gpu=name^,driver_version^,compute_cap --format=csv^,noheader 2^>nul`) do (
    if "!HAS_GPU!"=="0" (
        set "HAS_GPU=1"
        set "GPU_NAME=%%A"
        set "DRIVER_VER=%%B"
        set "COMPUTE_CAP=%%C"
    )
)
if "!HAS_GPU!"=="1" (
    for /f "tokens=1 delims=." %%D in ("!DRIVER_VER!") do set /a "DRIVER_MAJOR=%%D" 2>nul
    if !DRIVER_MAJOR! GEQ 580 (
        set "MAX_CUDA_MAJOR=13"
        set "MAX_CUDA_MINOR=0"
    ) else if !DRIVER_MAJOR! GEQ 528 (
        set "MAX_CUDA_MAJOR=12"
        set "MAX_CUDA_MINOR=0"
    )
)
:after_gpu_probe

REM Trim leading spaces
for /f "tokens=* delims= " %%A in ("!GPU_NAME!") do set "GPU_NAME=%%A"
for /f "tokens=* delims= " %%A in ("!DRIVER_VER!") do set "DRIVER_VER=%%A"
for /f "tokens=* delims= " %%A in ("!COMPUTE_CAP!") do set "COMPUTE_CAP=%%A"

if "!HAS_GPU!"=="1" (
    for /f "tokens=1,2 delims=." %%M in ("!COMPUTE_CAP!") do (
        set /a "SM_INT=%%M*10 + %%N" 2>nul
    )
    echo   [GPU] Detected      : !GPU_NAME!
    echo   [GPU] Driver        : !DRIVER_VER!
    echo   [GPU] Compute Cap   : !COMPUTE_CAP! ^(sm_!SM_INT!^)
    echo   [GPU] Driver CUDA   : !MAX_CUDA_MAJOR!.!MAX_CUDA_MINOR!
) else (
    echo   [GPU] No NVIDIA GPU / nvidia-smi detected. Will use CPU mode.
)

REM --- Step 2: Recommend Release asset & check locally extracted sparse tiers ---
set "RECOMMENDED_TIER=cpu"
set "RECOMMENDED_ZIP=PPFBone-MMS-win64-cpu.zip ^(CPU only^)"
if "!HAS_GPU!"=="1" (
    if !SM_INT! GEQ 75 if !MAX_CUDA_MAJOR! GEQ 13 (
        set "RECOMMENDED_TIER=cu13"
        set "RECOMMENDED_ZIP=PPFBone-MMS-win64-cuda-cu13.zip"
    ) else if !SM_INT! GEQ 61 if !MAX_CUDA_MAJOR! GEQ 12 (
        set "RECOMMENDED_TIER=cu12"
        set "RECOMMENDED_ZIP=PPFBone-MMS-win64-cuda-cu12.zip"
    ) else if !SM_INT! GEQ 61 (
        set "RECOMMENDED_TIER=cu12"
        set "RECOMMENDED_ZIP=PPFBone-MMS-win64-cuda-cu12.zip ^(upgrade NVIDIA driver to 528+^)"
    )
)

set "HAS_CU13=0"
set "HAS_CU12=0"
if exist "%TIERS_DIR%\cu13\ppf_mms_bridge_cuda.dll" if exist "%TIERS_DIR%\cu13\libsimbackend_cuda.dll" set "HAS_CU13=1"
if exist "%TIERS_DIR%\cu12\ppf_mms_bridge_cuda.dll" if exist "%TIERS_DIR%\cu12\libsimbackend_cuda.dll" set "HAS_CU12=1"

echo.
echo   [RECOMMEND] Best Release pack : !RECOMMENDED_ZIP!
echo   [LOCAL]     cu13 ^(SM 7.5-12.0, CUDA 13.0+^): !HAS_CU13!
echo   [LOCAL]     cu12 ^(SM 6.1-12.0, CUDA 12.x^):  !HAS_CU12!

REM --- Step 3: Select optimal tier ---
set "SELECTED_TIER=cpu"
set "SELECT_REASON=No compatible CUDA GPU or tier available"

if /i not "!REQUESTED_TIER!"=="auto" (
    set "SELECTED_TIER=!REQUESTED_TIER!"
    set "SELECT_REASON=Explicitly requested via --tier !REQUESTED_TIER!"
    goto :tier_selected
)
if not "!HAS_GPU!"=="1" goto :tier_selected

if !SM_INT! GEQ 75 if !MAX_CUDA_MAJOR! GEQ 13 if "!HAS_CU13!"=="1" (
    set "SELECTED_TIER=cu13"
    set "SELECT_REASON=SM !SM_INT! >= 75 and driver supports CUDA !MAX_CUDA_MAJOR!.!MAX_CUDA_MINOR! >= 13.0"
    goto :tier_selected
)
if !SM_INT! GEQ 61 if !MAX_CUDA_MAJOR! GEQ 12 if "!HAS_CU12!"=="1" (
    set "SELECTED_TIER=cu12"
    set "SELECT_REASON=SM !SM_INT! >= 61 and driver supports CUDA !MAX_CUDA_MAJOR!.!MAX_CUDA_MINOR! >= 12.0"
    goto :tier_selected
)
if !SM_INT! GEQ 61 if "!HAS_CU12!"=="1" (
    set "SELECTED_TIER=cu12"
    set "SELECT_REASON=Fallback to cu12 tier for SM !SM_INT!"
    goto :tier_selected
)
set "SELECTED_TIER=cpu"
set "SELECT_REASON=GPU SM !SM_INT! or driver CUDA !MAX_CUDA_MAJOR!.!MAX_CUDA_MINOR! not covered by packaged tiers"

:tier_selected

echo.
echo   [DECISION] Selected tier : !SELECTED_TIER!
echo   [DECISION] Reason        : !SELECT_REASON!

if "!CHECK_ONLY!"=="1" (
    echo.
    echo   [--check-only] No files were modified.
    goto :python_check
)

REM --- Step 4: Deploy selected tier into PPFBone\ ---
if not exist "%PLUGIN_DIR%" (
    echo.
    echo   [INFO] No local "PPFBone\" folder found beside this script yet.
    echo          Download "PPFBone-MMS-win64-cpu.zip" and "!RECOMMENDED_ZIP!"
    echo          from GitHub Releases, extract both here, and run this script again.
    goto :python_check
)

echo.
echo   [DEPLOY] Updating %PLUGIN_DIR% for tier: !SELECTED_TIER! ...
REM Always remove stale CUDA DLLs first so cu12 and cu13 never mix
del /q "%PLUGIN_DIR%\ppf_mms_bridge_cuda.dll" 2>nul
del /q "%PLUGIN_DIR%\libsimbackend_cuda.dll" 2>nul
del /q "%PLUGIN_DIR%\cudart64_12.dll" 2>nul
del /q "%PLUGIN_DIR%\cudart64_13.dll" 2>nul

if /i "!SELECTED_TIER!"=="cpu" (
    echo   [DEPLOY] CPU-only mode active ^(MmsPPFBone.dll + ppf_mms_bridge.dll^).
) else (
    set "SRC_TIER=%TIERS_DIR%\!SELECTED_TIER!"
    if not exist "!SRC_TIER!\ppf_mms_bridge_cuda.dll" (
        echo [ERROR] Requested tier !SELECTED_TIER! is not packaged under !SRC_TIER!
        exit /b 1
    )
    copy /y "!SRC_TIER!\ppf_mms_bridge_cuda.dll" "%PLUGIN_DIR%\" >nul || exit /b 1
    copy /y "!SRC_TIER!\libsimbackend_cuda.dll" "%PLUGIN_DIR%\" >nul || exit /b 1
    if exist "!SRC_TIER!\cudart64_12.dll" copy /y "!SRC_TIER!\cudart64_12.dll" "%PLUGIN_DIR%\" >nul || exit /b 1
    if exist "!SRC_TIER!\cudart64_13.dll" copy /y "!SRC_TIER!\cudart64_13.dll" "%PLUGIN_DIR%\" >nul || exit /b 1
    echo   [DEPLOY] Staged !SELECTED_TIER! CUDA backend into %PLUGIN_DIR%
)

:python_check
if "!SETUP_PYTHON!"=="1" (
    echo.
    echo   [PYTHON] Detecting external Python environment...
    set "EXT_PY="
    for /f "usebackq tokens=*" %%P in (`where python 2^>nul`) do (
        if not defined EXT_PY (
            echo %%P | findstr /i "WindowsApps" >nul
            if errorlevel 1 set "EXT_PY=%%P"
        )
    )
    if not defined EXT_PY (
        for /f "usebackq tokens=*" %%P in (`py -3 -c "import sys; print(sys.executable)" 2^>nul`) do (
            if not defined EXT_PY set "EXT_PY=%%P"
        )
    )
    if not defined EXT_PY (
        echo   [PYTHON] No external Python 3 found on PATH or via py launcher.
        echo            Install Python 3.10+ from https://www.python.org/ if you need frontend/tooling scripts.
    ) else (
        for /f "usebackq tokens=*" %%V in (`"!EXT_PY!" --version 2^>^&1`) do set "PY_VER=%%V"
        echo   [PYTHON] Found external Python: !EXT_PY! ^(!PY_VER!^)
        if "!CHECK_ONLY!"=="0" (
            "!EXT_PY!" -c "import json, pathlib, sys; p=pathlib.Path(sys.argv[1]); tier=sys.argv[2]; py=sys.argv[3]; cfg={'schema':'ppf.external-env.v1','active_tier':tier,'plugin_dir':'PPFBone','external_python':py,'cuda_enabled':(tier not in ('cpu',))}; (p/'PPF_ENV_CONFIG.json').write_text(json.dumps(cfg,indent=2),encoding='utf-8'); print('  [PYTHON] Wrote', p/'PPF_ENV_CONFIG.json')" "%ROOT%" "!SELECTED_TIER!" "!EXT_PY!"
        )
    )
)

echo.
echo ============================================================
echo   Done. Active tier: !SELECTED_TIER!
echo   Copy "%PLUGIN_DIR%" into your MMS PLUGINS directory,
echo   then enable "Upstream PPF" + "CUDA" in Physics Settings.
echo ============================================================
if "!NON_INTERACTIVE!"=="0" pause
endlocal
exit /b 0
