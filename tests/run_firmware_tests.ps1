param([string]$Compiler = 'g++')
$ErrorActionPreference = 'Stop'

$compilerPath = (Get-Command $Compiler -ErrorAction Stop).Source
$env:PATH = (Split-Path -Parent $compilerPath) + ';' + $env:PATH
$repo = Split-Path -Parent $PSScriptRoot
$outputDir = Join-Path $repo '.pio/host-tests'
New-Item -ItemType Directory -Force $outputDir | Out-Null
$includes = @('-I', (Join-Path $PSScriptRoot 'balance_car_new/fakes'), '-I', (Join-Path $repo 'firmware/include'))
$balanceUnits = (Get-ChildItem (Join-Path $repo 'firmware/src/balance/*.cpp') | Where-Object Name -ne 'main.cpp').FullName

function Build-Test([string]$testPath, [string[]]$sources, [string]$suffix = '') {
    $binary = Join-Path $outputDir ([IO.Path]::GetFileNameWithoutExtension($testPath) + $suffix + '.exe')
    & $compilerPath '-std=c++17' '-Wall' '-Wextra' '-Werror' @includes (Join-Path $PSScriptRoot $testPath) @sources '-o' $binary
    if ($LASTEXITCODE -ne 0) { throw "Host test compilation failed: $testPath" }
    return $binary
}

foreach ($test in @('balance_behavior_new_test', 'shared_i2c_mt6701_test', 'calibration_angle_span_test', 'autotune_guard_test')) {
    $binary = Build-Test "balance_car_new/$test.cpp" $balanceUnits
    & $binary
    if ($LASTEXITCODE -ne 0) { throw "Host test failed: $test" }
}

$lqrTest = Build-Test 'balance_car_new/lqr_test.cpp' ($balanceUnits + @('-DROBOT_LQR'))
& $lqrTest
if ($LASTEXITCODE -ne 0) { throw 'LQR test failed' }

foreach ($mode in @('pid', 'lqr')) {
    $wifiUnits = $balanceUnits + @('-DROBOT_WIFI_REMOTE')
    if ($mode -eq 'lqr') { $wifiUnits += '-DROBOT_LQR' }
    $wifiTest = Build-Test 'balance_car_new/wifi_balance_test.cpp' $wifiUnits "-$mode"
    & $wifiTest
    if ($LASTEXITCODE -ne 0) { throw "Wi-Fi balance test failed: $mode" }
}

$remoteTest = Build-Test 'balance_car_new/remote_speed_test.cpp' @((Join-Path $repo 'firmware/src/balance/balance_controller.cpp'))
& $remoteTest
if ($LASTEXITCODE -ne 0) { throw 'Travel PI test failed' }

$sensorTest = Build-Test 'sensor_viewer_test.cpp' @()
& $sensorTest
if ($LASTEXITCODE -ne 0) { throw 'Sensor viewer host test failed' }

$motorTest = Build-Test 'dual_motor_test_new/dual_motor_test_new_test.cpp' @()
foreach ($scenario in @('healthy', 'encoder-failure', 'serial-stop', 'startup-stop', 'runtime-encoder-failure', 'overspeed')) {
    & $motorTest $scenario
    if ($LASTEXITCODE -ne 0) { throw "Dual motor host test failed: $scenario" }
}

$stepTest = Build-Test 'motor_identification_firmware_test.cpp' @() '-step'
$coastTest = Build-Test 'motor_identification_firmware_test.cpp' @('-DTEST_COASTDOWN') '-coast'
foreach ($binary in @($stepTest, $coastTest)) {
    foreach ($scenario in @('runtime-fault', 'alignment-fault')) {
        & $binary $scenario
        if ($LASTEXITCODE -ne 0) { throw "Motor identification host test failed: $binary $scenario" }
    }
}

Write-Output 'PASS: balance, diagnostics, and motor identification host checks.'
