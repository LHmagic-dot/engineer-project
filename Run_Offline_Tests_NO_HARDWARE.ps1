param([string]$Gcc = 'gcc', [string]$Python = 'python')
$ErrorActionPreference='Stop'
$root=$PSScriptRoot
$out=Join-Path $root 'cmake-build-debug\host_tests'
[IO.Directory]::CreateDirectory($out)|Out-Null
$gccDir=Split-Path -Parent $Gcc
if($gccDir){$env:PATH=$gccDir+';'+$env:PATH}
$env:PYTHONPATH=(Join-Path $root 'pc_remote')+';'+(Join-Path $root 'tests_offline')
$env:PYTHONIOENCODING='utf-8';$env:PYTHONDONTWRITEBYTECODE='1';$env:TMP=$out;$env:TEMP=$out
Push-Location $root
try{
 $cases=@(
 @{name='encoder_linked_replay';sources=@('-DRC_ENCODER_MANUAL=1','-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_OPERATION=1','-DRC_YAW_TELEOP_VELOCITY=1','-DRC_YAW_COMMAND_MAX_EFFORT=5000','tests_offline/test_encoder_replay.c','tests_offline/replay_mechanism.c','Core/Src/ops.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/velocity_reference.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')}
 @{name='recorded_link';sources=@('-DRC_ENCODER_MANUAL=1','-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_OPERATION=1','-DRC_YAW_TELEOP_VELOCITY=1','-DRC_YAW_COMMAND_MAX_EFFORT=5000','tests_offline/test_recorded_link.c','Core/Src/mechanism_parallel.c','tests_offline/replay_mechanism.c','Core/Src/ops.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/velocity_reference.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')}
 @{name='encoder_pipeline';sources=@('-DRC_ENCODER_MANUAL=1','tests_offline/test_encoder_pipeline.c','Core/Src/ops.c')}
 @{name='ops_pipeline';sources=@('tests_offline/test_ops_pipeline.c','Core/Src/ops.c')}
 @{name='ops_port';sources=@('tests_offline/test_ops_port.c','Core/Src/ops.c')}
 @{name='competition_task';sources=@('tests_offline/test_competition_task.c','Core/Src/competition_task.c')}
 @{name='pi_task';sources=@('tests_offline/test_pi_task.c','Core/Src/competition_task.c')}
 @{name='pi_dma';sources=@('tests_offline/test_pi_dma.c')}
 @{name='yaw_point_hold_bound';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_OPERATION=1','-DRC_YAW_TELEOP_VELOCITY=1','-DRC_YAW_POINT_DELAY_MS=18','-DRC_YAW_COMMISSIONING=1','tests_offline/test_yaw_point_hold_bound.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/velocity_reference.c')},
 @{name='yaw_hold_limit';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_OPERATION=1','-DRC_YAW_TELEOP_VELOCITY=1','tests_offline/test_yaw_hold_limit.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/velocity_reference.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
 @{name='yaw_point_hold';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_OPERATION=1','-DRC_YAW_TELEOP_VELOCITY=1','-DRC_YAW_POINT_DELAY_MS=18','tests_offline/test_yaw_point_hold.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/velocity_reference.c')},
 @{name='yaw_remote_bound';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_OPERATION=1','-DRC_YAW_TELEOP_VELOCITY=1','-DRC_YAW_COMMISSIONING=1','tests_offline/test_yaw_remote_bound.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/velocity_reference.c')},
 @{name='velocity_reference';sources=@('tests_offline/test_velocity_reference.c','Core/Src/velocity_reference.c')},
 @{name='yaw_remote';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_OPERATION=1','-DRC_YAW_TELEOP_VELOCITY=1','tests_offline/test_yaw_remote.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/velocity_reference.c')},
 @{name='yaw_remote_port';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_OPERATION=1','-DRC_YAW_TELEOP_VELOCITY=1','-DRC_YAW_COMMAND_MAX_EFFORT=5000','tests_offline/test_yaw_remote_port.c','Core/Src/mechanism_remote.c','Core/Src/mechanism_parallel.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/velocity_reference.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
 @{name='yaw_remote_point';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_OPERATION=1','-DRC_YAW_TELEOP_VELOCITY=1','-DRC_YAW_POINT_DELAY_MS=18','tests_offline/test_yaw_point_motion.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/velocity_reference.c')},

 @{name='yaw_point_prediction';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_TRIAL=1','-DRC_YAW_TELEOP_VELOCITY=1','-DRC_YAW_POINT_DELAY_MS=18','tests_offline/test_yaw_point_motion.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c')},
 @{name='yaw_point_port';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_TRIAL=1','-DRC_YAW_TELEOP_VELOCITY=1','-DRC_YAW_COMMAND_MAX_EFFORT=5000','tests_offline/test_yaw_point_port.c','Core/Src/mechanism_remote.c','Core/Src/mechanism_parallel.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
 @{name='yaw_point_motion';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_TRIAL=1','-DRC_YAW_TELEOP_VELOCITY=1','tests_offline/test_yaw_point_motion.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c')},
 @{name='yaw_point_plan';sources=@('tests_offline/test_yaw_point_plan.c','Core/Src/yaw_point_plan.c')},
 @{name='yaw_native_all_tuning_80';sources=@('-DRC_YAW_NATIVE_KP_TUNING=1','-DRC_YAW_NATIVE_KP_ASR=0.00744f','-DRC_YAW_NATIVE_KI_TUNING=1','-DRC_YAW_NATIVE_KI_ASR=0.002f','-DRC_YAW_NATIVE_BW_TUNING=1','-DRC_YAW_NATIVE_BW_HZ=80.0f','tests_offline/test_dm_j4310_yaw_guard.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c')},
 @{name='yaw_native_all_tuning_40';sources=@('-DRC_YAW_NATIVE_KP_TUNING=1','-DRC_YAW_NATIVE_KP_ASR=0.00744f','-DRC_YAW_NATIVE_KI_TUNING=1','-DRC_YAW_NATIVE_KI_ASR=0.002f','-DRC_YAW_NATIVE_BW_TUNING=1','-DRC_YAW_NATIVE_BW_HZ=40.0f','tests_offline/test_dm_j4310_yaw_guard.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c')},
 @{name='x_host_integration';sources=@('tests_offline/test_x_host_integration.c','Core/Src/mechanism_parallel.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
 @{name='x_step_observer';sources=@('tests_offline/test_x_step_observer.c','Core/Src/x_step_observer.c')},
 @{name='x_step_tracker';sources=@('tests_offline/test_x_step_tracker.c','Core/Src/x_step_tracker.c')},
 @{name='step_proof';sources=@('-DRC_ENCODER_MANUAL=1','tests_offline/test_step_proof.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
 @{name='manual_response';sources=@('-DRC_ENCODER_MANUAL=1','-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_OPERATION=1','-DRC_YAW_COMMAND_MAX_EFFORT=5000','tests_offline/test_manual_response.c','Core/Src/mechanism_parallel.c')},
 @{name='mechanism_parallel';sources=@('tests_offline/test_mechanism_parallel.c','Core/Src/mechanism_parallel.c')},
 @{name='mechanism';sources=@('tests_offline/test_mechanism_remote.c','Core/Src/mechanism_remote.c','Core/Src/actuator_frames.c')},
  @{name='mechanism_protocol';sources=@('tests_offline/test_mechanism_app.c','Core/Src/mechanism_remote.c','Core/Src/mechanism_parallel.c')},
  @{name='mechanism_port';sources=@('tests_offline/test_mechanism_port.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
  @{name='mechanism_stop_integration';sources=@('tests_offline/test_mechanism_stop_integration.c','Core/Src/mechanism_remote.c','Core/Src/mechanism_parallel.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
  @{name='deployed_1m_manual_jog';sources=@('-DTEST_DEPLOYED_CONFIG','tests_offline/test_mechanism_port.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
  @{name='mechanism_port_500k';sources=@('-DRC_CAN2_COMMON_BITRATE=500000u','tests_offline/test_mechanism_port.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
  @{name='mechanism_port_bitrate_unconfirmed';sources=@('-DRC_CAN2_COMMON_BITRATE=0u','tests_offline/test_mechanism_port.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
  @{name='dm_j4310_yaw';sources=@('tests_offline/test_dm_j4310_yaw_guard.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c')},
 @{name='dm_j4310_yaw_ki001';sources=@('-DRC_YAW_NATIVE_KI_TUNING=1','-DRC_YAW_NATIVE_KI_ASR=0.001f','tests_offline/test_dm_j4310_yaw_guard.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c')},
 @{name='dm_j4310_yaw_kp_only';sources=@('-DRC_YAW_NATIVE_KP_TUNING=1','-DRC_YAW_NATIVE_KP_ASR=0.00744f','tests_offline/test_dm_j4310_yaw_guard.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c')},
 @{name='dm_j4310_yaw_kp2';sources=@('-DRC_YAW_NATIVE_KP_TUNING=1','-DRC_YAW_NATIVE_KP_ASR=0.00744f','-DRC_YAW_NATIVE_KI_TUNING=1','-DRC_YAW_NATIVE_KI_ASR=0.002f','tests_offline/test_dm_j4310_yaw_guard.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c')},
 @{name='yaw_native_speed';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_NATIVE_KP_TUNING=1','-DRC_YAW_NATIVE_KP_ASR=0.00744f','-DRC_YAW_NATIVE_KI_TUNING=1','-DRC_YAW_NATIVE_KI_ASR=0.002f','tests_offline/test_yaw_native_speed.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c')},
 @{name='yaw_native_speed_port';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','tests_offline/test_yaw_native_speed_port.c','Core/Src/mechanism_remote.c','Core/Src/mechanism_parallel.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
 @{name='yaw_native_speed_p_only';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_NATIVE_KP_TUNING=1','-DRC_YAW_NATIVE_KP_ASR=0.00744f','-DRC_YAW_NATIVE_KI_TUNING=1','-DRC_YAW_NATIVE_KI_ASR=0.0f','tests_offline/test_yaw_native_speed.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c')},
 @{name='yaw_native_high';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_TRIAL=1','tests_offline/test_yaw_native_high.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c')},
 @{name='mechanism_high_protocol';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_TRIAL=1','-DRC_YAW_COMMAND_MAX_EFFORT=5000','tests_offline/test_mechanism_high_protocol.c','Core/Src/mechanism_remote.c','Core/Src/mechanism_parallel.c')},
 @{name='yaw_native_high_port';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_TRIAL=1','-DRC_YAW_COMMAND_MAX_EFFORT=5000','tests_offline/test_yaw_native_high_port.c','Core/Src/mechanism_remote.c','Core/Src/mechanism_parallel.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c','Core/Src/actuator_frames.c','Core/Src/x_step_tracker.c','Core/Src/x_step_observer.c')},
 @{name='yaw_teleop';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_TRIAL=1','-DRC_YAW_TELEOP_VELOCITY=1','tests_offline/test_yaw_teleop.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c')},
 @{name='yaw_teleop_bw80';sources=@('-DRC_YAW_NATIVE_SPEED_SERVO=1','-DRC_YAW_HIGH_SPEED_TRIAL=1','-DRC_YAW_TELEOP_VELOCITY=1','-DRC_YAW_NATIVE_BW_TUNING=1','-DRC_YAW_NATIVE_BW_HZ=80.0f','tests_offline/test_yaw_teleop.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c')},
 @{name='yaw_native_bandwidth';sources=@('-DRC_YAW_NATIVE_BW_TUNING=1','-DRC_YAW_NATIVE_BW_HZ=80.0f','tests_offline/test_dm_j4310_yaw_guard.c','Core/Src/dm_j4310_yaw_guard.c','Core/Src/yaw_point_plan.c')},
 @{name='nav';sources=@('tests_offline/test_nav.c','Core/Src/nav_core.c','Core/Src/nav_bus.c')},
 @{name='nav_can';sources=@('tests_offline/test_nav_can.c')},
 @{name='pi_link';sources=@('tests_offline/test_pi_link.c')},
 @{name='screen_ui';sources=@('tests_offline/test_tjc6_ui.c','Core/Src/tjc6_ui.c')},
 @{name='screen_recovery';sources=@('tests_offline/test_tjc6_recovery.c','Core/Src/tjc6_ui.c','Core/Src/tjc6_wire.c')}
 )
 foreach($case in $cases){
  if ($case.name -eq 'recorded_link' -and (-not (Test-Path -LiteralPath 'validation_link_20261226/verify.py') -or -not (Test-Path -LiteralPath 'validation_link_20261226/evidence.zip'))) { Write-Output 'recorded_link: NOT RUN (private measured evidence absent)'; continue }
  $exe=Join-Path $out ($case.name+'.exe')
  & $Gcc @(@('-std=c11','-O2','-Wall','-Wextra','-Werror','-ICore/Inc')+$case.sources+@('-lm','-o',$exe))
  if($LASTEXITCODE -ne 0){throw "Compile failed: $($case.name)"}
  if ($case.name -eq 'recorded_link') {
   & $Python -I -B tests_offline/replay_linked.py --with-c
  } else {
   & $exe
  }
  if($LASTEXITCODE -ne 0){throw "Test failed: $($case.name)"}
 }
 & $Python -B ops/verify.py
 if($LASTEXITCODE -ne 0){throw 'OPS stream regression failed'}
 # Keep even unmocked Tk constructors away from the host's serial ports.
 $offlineRunner=@'
import runpy, sys
from unittest.mock import patch
sys.argv = sys.argv[1:]
with patch('serial.tools.list_ports.comports', return_value=[]), patch('serial.Serial', side_effect=AssertionError('no device access in host tests')):
    runpy.run_path(sys.argv[0], run_name='__main__')
'@
 foreach($test in @('test_wheel_sync.py','test_linked_main.py','test_linked_interleavings.py','test_encoder_manual.py','test_ops_heading.py','test_ops_track.py','test_arm_coordinates.py','test_remote_bench_proof.py','test_compact_ack.py','test_yaw_validation.py','test_extension_prepare.py','test_parallel_client.py','test_mechanism_client.py','test_keyboard_drive.py','test_sensor_view.py','test_sensor_log.py','test_remote_ui.py')){
  if ($test -in 'test_remote_bench_proof.py','test_yaw_validation.py' -and -not (Test-Path -LiteralPath (Join-Path 'tests_offline' $test))) { Write-Output "$test`: NOT RUN (local validation dependencies absent)"; continue }
  & $Python -B -c $offlineRunner (Join-Path 'tests_offline' $test)
  if($LASTEXITCODE -ne 0){throw "Python test failed: $test"}
 }
 if ((Test-Path -LiteralPath 'validation_link_20261226/verify.py') -and (Test-Path -LiteralPath 'validation_link_20261226/evidence.zip')) {
  & $Python -B validation_link_20261226/verify.py
  if($LASTEXITCODE -ne 0){throw 'Linked drive capture regression failed'}
 }else{Write-Output 'Linked drive capture regression: NOT RUN (private measured evidence absent)'}
 & (Join-Path $root 'Run_Yaw_Reversal_NO_HARDWARE.ps1') -Gcc $Gcc -Python $Python
 if($LASTEXITCODE -ne 0){throw 'Linked yaw bench failed'}
 Write-Output 'PASS: offline tests only; no serial, flash or hardware access.'
}finally{Pop-Location}
