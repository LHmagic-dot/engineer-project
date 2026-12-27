# Host-only virtual bench. No serial enumeration, probe driver or flash utility.
param(
 [string]$Gcc='gcc',
 [string]$Python='python',
 [ValidateRange(0,1800)][int]$Seconds=0,
 [ValidateRange(0.32,0.8)][double]$Hold=0.55,
 [ValidateRange(0.05,0.2)][double]$Neutral=0.075,
 [switch]$Stagger,
 [switch]$Uneven,
 [switch]$Inertia,
 [switch]$ReplaySaved,
 [switch]$RebuildPlayer,
 [switch]$Irregular,
 [string]$Report=''
)
$ErrorActionPreference='Stop'
if($RebuildPlayer){$ReplaySaved=$true}
if($Inertia -and $Uneven){throw 'Select one wheel model'}
if($Seconds -gt 0 -and $Seconds -lt 10){throw 'Use at least 10 seconds for real-time Tk.'}
$root=$PSScriptRoot
$work=Join-Path $root 'cmake-build-debug\host_tests'
[void][IO.Directory]::CreateDirectory($work)
$build=Join-Path $work ('yaw_'+[Guid]::NewGuid().ToString('N'))
$originalPath=$env:PATH
$oldTmp=$env:TMP
$oldTemp=$env:TEMP
$gccDir=Split-Path -Parent $Gcc
if($gccDir){$env:PATH=$gccDir+';'+$env:PATH}
$base=@('-std=c11','-O2','-Wall','-Wextra','-Werror','-ICore/Inc','-Itests_offline')
# Match the default EN1 / speed_remote target. Quote decimal-valued macros.
$flags=@(
  '-DRC_ENCODER_MANUAL=1',
  '-DRC_YAW_COMMAND_MAX_EFFORT=5000',
  '-DRC_YAW_COMMISSIONING=0',
  '-DRC_YAW_HIGH_SPEED_OPERATION=1',
  '-DRC_YAW_NATIVE_BW_HZ=40.0f',
  '-DRC_YAW_NATIVE_BW_TUNING=1',
  '-DRC_YAW_NATIVE_KI_ASR=0.002f',
  '-DRC_YAW_NATIVE_KI_TUNING=1',
  '-DRC_YAW_NATIVE_KP_ASR=0.00744f',
  '-DRC_YAW_NATIVE_KP_TUNING=1',
  '-DRC_YAW_NATIVE_POSITION_VELOCITY=1',
  '-DRC_YAW_NATIVE_SPEED_SERVO=1',
  '-DRC_YAW_POINT_DELAY_MS=18',
  '-DRC_YAW_TELEOP_VELOCITY=1'
)
$plant=@(
  'tests_offline/linked_yaw_chassis.c',
  'tests_offline/linked_yaw_plant.c',
  'Core/Src/ops.c',
  'Core/Src/mechanism_remote.c',
  'Core/Src/mechanism_parallel.c',
  'Core/Src/dm_j4310_yaw_guard.c',
  'Core/Src/yaw_point_plan.c',
  'Core/Src/velocity_reference.c',
  'Core/Src/actuator_frames.c',
  'Core/Src/x_step_tracker.c',
  'Core/Src/x_step_observer.c'
)
$reference=@('-DTEST_YAW_REFERENCE')+($plant -replace '^Core/Src/dm_j4310_yaw_guard\.c$','tests_offline/yaw_reference_80ms.c')
$cases=@(
 @{name='rise';files=@(
  'tests_offline/test_yaw_reversal.c',
  'Core/Src/dm_j4310_yaw_guard.c',
  'Core/Src/yaw_point_plan.c',
  'Core/Src/velocity_reference.c'
 )},
 @{name='slots';files=@('tests_offline/test_yaw_dispatch.c','Core/Src/mechanism_parallel.c')},
 @{name='previous';files=$reference},
 @{name='current';files=$plant}
)
if($Report){$Report=$ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Report)}
Push-Location -LiteralPath $root
try {
 [void](New-Item -ItemType Directory -Path $build)
 $env:TMP=$build
 $env:TEMP=$build
 foreach($case in $cases){
  $program=Join-Path $build ($case.name+'.exe')
  & $Gcc @($base+$flags+$case.files+@('-lm','-o',$program))
  if($LASTEXITCODE -ne 0){throw "Build failed for $($case.name)"}
  if($case.name -in 'rise','slots'){
   & $program
   if($LASTEXITCODE -ne 0){throw "Unit test failed for $($case.name)"}
  }
 }
 $current=Join-Path $build 'current.exe'
 $previous=Join-Path $build 'previous.exe'
 $options=@()
 if($Irregular){$options+='--irregular'}
 if($Report){$options+=@('--report',$Report)}
 if($ReplaySaved){
  $saved=Join-Path $root 'validation_link_20261226\yaw_reversal'
  foreach($name in 'sync55','edge35','stagger55','sync45','uneven','inertia'){
   if(-not (Test-Path -LiteralPath (Join-Path $saved ($name+'.json.gz')))){throw 'Saved replay NOT RUN: private trace files are not included in the public checkpoint.'}
  }
  $options+='--trace'
  foreach($name in 'sync55','edge35','stagger55','sync45','uneven','inertia'){
   $options+=(Join-Path $saved ($name+'.json.gz'))
  }
 }
 & $Python -I -B -X utf8 tests_offline/verify_yaw_reversal.py $current $previous @options
 if($LASTEXITCODE -ne 0){throw 'C virtual bench failed'}
 if($RebuildPlayer){
  & $Python -I -B -X utf8 (Join-Path $saved 'build_replay.py') $current $previous
  if($LASTEXITCODE -ne 0){throw 'Replay page build failed'}
 }
 if($Seconds){
  $culture=[Globalization.CultureInfo]::InvariantCulture
  $options=@('--hold',$Hold.ToString($culture),'--neutral',$Neutral.ToString($culture))
  if($Stagger){$options+='--stagger'}
  if($Uneven){$options+='--uneven'}
  if($Inertia){$options+='--inertia'}
  & $Python -I -B -X utf8 tests_offline/linked_tk_bench.py $current $Seconds @options
  if($LASTEXITCODE -ne 0){throw 'Tk integration failed'}
 }
} finally {
 $env:PATH=$originalPath
 $env:TMP=$oldTmp
 $env:TEMP=$oldTemp
 Pop-Location
 # Only clean this invocation's four binaries. No recursive removal.
 if(Test-Path -LiteralPath $build -PathType Container){
  $dir=Get-Item -LiteralPath $build -Force
  if($dir.Parent.FullName -ne $work -or $dir.Name -notmatch '^yaw_[0-9a-f]{32}$' -or
     ($dir.Attributes -band [IO.FileAttributes]::ReparsePoint)){throw 'Invalid temporary directory'}
  foreach($case in $cases){
   $program=Join-Path $dir.FullName ($case.name+'.exe')
   if(Test-Path -LiteralPath $program -PathType Leaf){Remove-Item -LiteralPath $program -Force}
  }
  if(-not (Get-ChildItem -LiteralPath $dir.FullName -Force)){Remove-Item -LiteralPath $dir.FullName}
 }
}
