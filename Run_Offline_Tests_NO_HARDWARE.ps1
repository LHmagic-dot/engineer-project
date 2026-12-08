param([string]$Gcc='gcc.exe',[string]$Python='python.exe')
$ErrorActionPreference='Stop'
$root=$PSScriptRoot
$out=Join-Path $root 'cmake-build-debug\host_tests'
[IO.Directory]::CreateDirectory($out)|Out-Null
$env:PATH=(Split-Path -Parent (Get-Command $Gcc -CommandType Application -ErrorAction Stop | Select-Object -First 1 -ExpandProperty Source))+';'+$env:PATH
$env:PYTHONPATH=(Join-Path $root 'pc_remote')+';'+(Join-Path $root 'tests_offline')
$env:PYTHONIOENCODING='utf-8';$env:PYTHONDONTWRITEBYTECODE='1';$env:TMP=$out;$env:TEMP=$out
Push-Location $root
try{
 $cases=@(
 @{name='x_host_integration';sources=@('tests_offline/test_x_host_integration.c','Core/Src/mechanism_parallel.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
 @{name='x_step_observer';sources=@('tests_offline/test_x_step_observer.c','Core/Src/x_step_observer.c')},
 @{name='x_step_tracker';sources=@('tests_offline/test_x_step_tracker.c','Core/Src/x_step_tracker.c')},
 @{name='mechanism_parallel';sources=@('tests_offline/test_mechanism_parallel.c','Core/Src/mechanism_parallel.c')},
 @{name='mechanism';sources=@('tests_offline/test_mechanism_remote.c','Core/Src/mechanism_remote.c','Core/Src/actuator_frames.c')},
  @{name='mechanism_protocol';sources=@('tests_offline/test_mechanism_app.c','Core/Src/mechanism_remote.c','Core/Src/mechanism_parallel.c')},
  @{name='mechanism_port';sources=@('tests_offline/test_mechanism_port.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
  @{name='deployed_1m_manual_jog';sources=@('-DTEST_DEPLOYED_CONFIG','tests_offline/test_mechanism_port.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
  @{name='mechanism_port_500k';sources=@('-DRC_CAN2_COMMON_BITRATE=500000u','tests_offline/test_mechanism_port.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
  @{name='mechanism_port_bitrate_unconfirmed';sources=@('-DRC_CAN2_COMMON_BITRATE=0u','tests_offline/test_mechanism_port.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
  @{name='dm_j4310_yaw';sources=@('tests_offline/test_dm_j4310_yaw_guard.c','Core/Src/dm_j4310_yaw_guard.c')},
 @{name='nav';sources=@('tests_offline/test_nav.c','Core/Src/nav_core.c','Core/Src/nav_bus.c')},
 @{name='nav_can';sources=@('tests_offline/test_nav_can.c')},
 @{name='pi_link';sources=@('tests_offline/test_pi_link.c')},
 @{name='screen_ui';sources=@('tests_offline/test_tjc6_ui.c','Core/Src/tjc6_ui.c')},
 @{name='screen_recovery';sources=@('tests_offline/test_tjc6_recovery.c','Core/Src/tjc6_ui.c','Core/Src/tjc6_wire.c')}
 )
 foreach($case in $cases){
  $exe=Join-Path $out ($case.name+'.exe')
  & $Gcc @(@('-std=c11','-O2','-Wall','-Wextra','-Werror','-ICore/Inc')+$case.sources+@('-lm','-o',$exe))
  if($LASTEXITCODE -ne 0){throw "Compile failed: $($case.name)"}
  & $exe
  if($LASTEXITCODE -ne 0){throw "Test failed: $($case.name)"}
 }
 foreach($test in @('test_extension_prepare.py','test_parallel_client.py','test_mechanism_client.py','test_keyboard_drive.py','test_sensor_view.py','test_sensor_log.py','test_remote_ui.py')){
  & $Python -B (Join-Path 'tests_offline' $test)
  if($LASTEXITCODE -ne 0){throw "Python test failed: $test"}
 }
 Write-Output 'PASS: offline tests only; no serial, flash or hardware access.'
}finally{Pop-Location}
