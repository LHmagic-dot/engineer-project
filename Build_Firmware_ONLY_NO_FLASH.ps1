param([ValidateSet('factory','ki001','ki002','kp2','baseline','speed','speed_p_only','speed_high','speed_teleop','speed_teleop_bw80','speed_point_delay18','speed_remote_trial','speed_remote')][string]$YawNativeProfile='speed_remote',[switch]$WithOPS,[string]$CMakeExecutable='cmake',[string]$NinjaExecutable='ninja')
$manual=if($WithOPS){'OFF'}else{'ON'}
$ErrorActionPreference='Stop'
$cmake=$CMakeExecutable
$source=$PSScriptRoot
$directory='cmake-build-debug'
$build=Join-Path $PSScriptRoot $directory
& $cmake -S $source -B $build -G Ninja "-DCMAKE_MAKE_PROGRAM=$NinjaExecutable" -DCMAKE_BUILD_TYPE=Debug "-DRC_YAW_NATIVE_PROFILE=$YawNativeProfile" "-DRC_ENCODER_MANUAL=$manual" '-DRC_YAW_BREAKAWAY_CAP_MNM=0' '-DRC_YAW_HOST_SPEED_CAP_MNM=0'
if($LASTEXITCODE -ne 0){throw 'Configure failed'}
& $cmake --build $build
if($LASTEXITCODE -ne 0){throw 'Build failed'}
Get-ChildItem -LiteralPath $build -File | Where-Object Extension -in '.elf','.bin','.hex' | Get-FileHash -Algorithm SHA256
