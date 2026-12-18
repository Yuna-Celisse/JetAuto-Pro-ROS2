param([switch]$PadTest,[switch]$UartTest,[switch]$PreviewTest,[switch]$Test,[switch]$RenderTest)
Add-Type -AssemblyName System.Windows.Forms
Add-Type -AssemblyName System.Drawing
if(-not ('JetAutoDpi' -as [type])){
 Add-Type 'using System.Runtime.InteropServices; public static class JetAutoDpi { [DllImport("user32.dll")] public static extern bool SetProcessDPIAware(); }'
}
[void][JetAutoDpi]::SetProcessDPIAware()
$MotionTest=($env:JETAUTO_MOTION_TEST -eq '1')
$ChassisTest=($env:JETAUTO_CHASSIS_TEST -eq '1')
$ExecuteTest=($env:JETAUTO_PANEL_EXECUTE_TEST -eq '1')
$CameraTest=($env:JETAUTO_CAMERA_TEST -eq '1')
$ErrorActionPreference='Stop'
$form=New-Object Windows.Forms.Form
$form.Text='JetAuto Pro   /   机械臂与底盘控制台   ·   LAN P2P   192.168.1.122'
$form.ClientSize='710,560'
$form.Font=New-Object Drawing.Font('Microsoft YaHei UI',10)
$form.BackColor='#F1F5F9'
$form.FormBorderStyle='FixedSingle'
$form.MaximizeBox=$false
$doubleBuffered=[Windows.Forms.Control].GetProperty('DoubleBuffered',[Reflection.BindingFlags]'Instance,NonPublic')
$doubleBuffered.SetValue($form,$true,$null)
function New-Widget($type,$label,$x,$y,$w,$h){
 $c=New-Object "Windows.Forms.$type"
 $c.SetBounds($x,$y,$w,$h)
 $c.Text=$label
 $form.Controls.Add($c)
 return $c
}
function New-Choice($choices,$x,$width){
 $c=New-Widget ComboBox '' $x 79 $width 32
 $c.DropDownStyle='DropDownList'
 $c.Items.AddRange([object[]]$choices)
 $c.SelectedIndex=0
 return $c
}
$title=New-Widget Label 'JET AUTO    /    机械臂示教与动作预览' 22 19 500 42
$title.Font=New-Object Drawing.Font('Microsoft YaHei UI',16,[Drawing.FontStyle]::Bold)
$addr=New-Widget Label 'SSH  ·  局域网直连 192.168.1.122' 516 23 170 30
$actions=@('pick_init','pick','place_left','place_center','place_right')
$choice=New-Choice @('原厂准备位','夹取','左侧投放','中间投放','右侧投放','实机单步','示教准备位') 22 150
$speed=New-Choice @('150 脉冲/s','200 脉冲/s','100 脉冲/s','70 脉冲/s','50 脉冲/s') 183 120
function Get-JogSpeed {return @(150,200,100,70,50)[$speed.SelectedIndex]}

$joint=New-Choice @('1  夹爪开合','2  腕部俯仰','3  肘部俯仰','4  肩部俯仰','5  底座旋转','7  夹爪旋转') 316 138
$step=New-Widget TextBox '+5' 465 79 83 30
$step.TextAlign='Center'
$caption=New-Widget Label '单步 / 脉冲' 463 54 96 24
$caption.Font=New-Object Drawing.Font('Microsoft YaHei UI',9)
function Get-JogDelta {
 $v=0
 if($step.Text.Trim() -match '^[+-]?[0-9]+$' -and [int]::TryParse($step.Text.Trim(),[ref]$v) -and $v -ge -1000 -and $v -le 1000){return $v}
 return 0
}
function Get-JogMs {return [Math]::Max(200,[int][math]::Ceiling(1000.0*[Math]::Abs((Get-JogDelta))/(Get-JogSpeed)))}
$preview=New-Widget Button '连接并预览' 560 73 126 39
$log=New-Widget RichTextBox '' 22 132 664 273
$log.ReadOnly=$true
$log.BackColor='#10253B'
$log.ForeColor='#B4F4E1'
$log.Font=New-Object Drawing.Font('Consolas',11)
$log.Text='选择动作，再点击「连接并预览」。仅预览不会驱动机械臂。'
$status=New-Widget Label '等待连接' 22 418 660 33
$enable=New-Widget CheckBox '已检查动作范围，允许执行一次' 22 456 298 40
$run=New-Widget Button '执行一次' 330 454 146 44
$stop=New-Widget Button '取消后续帧' 491 454 195 44
$stop.BackColor='#FCD3CF'
$note=New-Widget Label '取消无法撤回已下发的动作。请保持现场可断电，禁止与其他控制程序同时使用。' 22 517 675 33
$stop.Visible=$false
$enable.SetBounds(22,504,315,36)
$enable.Text='已清场并核对路径，允许执行一次'
$run.SetBounds(340,503,345,38)
$run.Text='选择「实机单步」后连接并预览'
$run.BackColor='#FAD395'
$note.SetBounds(22,547,670,30)
$note.Visible=$false
$readout=New-Widget Label 'UART   /   尚未读取实机位置' 22 457 663 42
$readout.BackColor='#D6EDEB';$readout.TextAlign='MiddleCenter'
$note.Text='舵机限位不包含连杆碰撞和线缆限制 · 大幅度动作发出后无法撤回 · 保持可断电'
$timer=New-Object Windows.Forms.Timer
$timer.Interval=35
$uart=New-Widget Button '读取实机姿态' 345 12 150 40
. "$PSScriptRoot\Teach.ps1"
$progressLabel=New-Widget Label '' 0 0 480 30
$teach=New-Widget ComboBox '' 22 589 219 36
$teach.DropDownStyle='DropDownList'
$capture=New-Widget Button '采集当前姿态' 248 582 166 41
$progressLabel.Visible=$false
$teach.Visible=$false
$capture.Visible=$false
$stop.SetBounds(435,582,248,41)
$stop.Visible=$true
$stop.Text='取消后续帧（非急停）'
$smartGrasp=New-Widget Button '智能视觉夹取' 22 582 195 41
$smartGrasp.BackColor='#BBF7D0'
$smartStop=New-Widget Button '停止智能夹取' 228 582 195 41
$smartStop.BackColor='#FED7AA'
$smartGrasp.Add_Click({
 $smartGrasp.Enabled=$false
 $status.Text='正在启动智能视觉夹取 (/sort/grasp)…'
 $remote="docker exec jetauto bash -lc 'source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && ros2 service call /sort/grasp std_srvs/srv/Trigger {}'"
 $psi=New-Object Diagnostics.ProcessStartInfo('ssh.exe',"-T -o BatchMode=yes -o ConnectTimeout=5 -o HostName=192.168.1.122 -o HostKeyAlias=192.168.1.120 -o StrictHostKeyChecking=yes jetson `"$remote`"")
 $psi.UseShellExecute=$false;$psi.CreateNoWindow=$true;$psi.RedirectStandardOutput=$true;$psi.RedirectStandardError=$true
 $proc=[Diagnostics.Process]::Start($psi)
 $t=New-Object Windows.Forms.Timer;$t.Interval=200
 $t.Add_Tick({
  if($proc.HasExited){
   $t.Stop();$t.Dispose()
   $out=$proc.StandardOutput.ReadToEnd()
   $err=$proc.StandardError.ReadToEnd()
   $smartGrasp.Enabled=$true
   if($proc.ExitCode -eq 0){
    $status.Text='智能视觉夹取已触发，请观察双路相机预览'
    $log.AppendText("`r`n[智能夹取] 已触发 /sort/grasp`r`n")
   }else{
    $status.Text='智能视觉夹取触发失败'
    $log.AppendText("`r`n[智能夹取失败] $err $out`r`n")
   }
  }
 })
 $t.Start()
})
$smartStop.Add_Click({
 $status.Text='正在停止智能夹取 (/sort/stop)…'
 $remote="docker exec jetauto bash -lc 'source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && ros2 service call /sort/stop std_srvs/srv/Trigger {}'"
 $psi=New-Object Diagnostics.ProcessStartInfo('ssh.exe',"-T -o BatchMode=yes -o ConnectTimeout=5 -o HostName=192.168.1.122 -o HostKeyAlias=192.168.1.120 -o StrictHostKeyChecking=yes jetson `"$remote`"")
 $psi.UseShellExecute=$false;$psi.CreateNoWindow=$true
 [void][Diagnostics.Process]::Start($psi)
 $log.AppendText("`r`n[智能夹取] 已发送 /sort/stop`r`n")
})
Update-Points
. "$PSScriptRoot\Calibration.ps1"
$calButton=New-Widget Button '六轴标定' 515 12 166 40
$addr.Visible=$false
$calButton.Add_Click({Show-Calibration})
$inputs=@($calButton,$teach,$capture,$uart,$choice,$speed,$joint,$step,$addr,$preview)
$script:rosUnavailable=($env:JETAUTO_ARM_BACKEND -eq 'direct')
$script:usingRos=$false
$script:activeTolerance=3
function Reset-Panel {
 $script:token=''
 $enable.Checked=$false
 $enable.Enabled=$false
 $run.Enabled=$false
 $run.Text="请先连接并预览"
 $stop.Enabled=$false
 $joint.Enabled=$step.Enabled=($choice.SelectedIndex -eq 5)
 $status.Text='请连接并预览当前选择'
 $ok=(!$joint.Enabled -or (Get-JogDelta) -ne 0)
 $preview.Enabled=$ok
 $step.BackColor=if($ok){'White'}else{'MistyRose'}
 if(!$ok){$status.Text='请输入非零整数脉冲，实际范围由舵机限位和当前位置决定。'}
}
function Start-PanelRequest($mode,[switch]$Direct){

 $script:requestMode=$mode
 $i=$choice.SelectedIndex
 if($i -eq 5 -and $mode -notin 'pad','uart' -and !(Get-JogDelta)){Reset-Panel;return}
 $name=if($i -eq 6){'pick_init'}elseif($i -lt 5){$actions[$i]}else{'jog'}
 if($mode -notin 'uart','preview','jog','capture','execute','pad'){throw 'Invalid request'}
 Stop-Replay
 $play.Enabled=$seek.Enabled=$false
 $readout.Text='正在读取 UART …'
 $useRos=!$Direct -and !$script:rosUnavailable -and $env:JETAUTO_ARM_BACKEND -ne 'direct'
 $script:usingRos=$useRos
 $directCommand=$null
 $rosArgs=''
 if(!$useRos){
  $src=(Get-Content "$PSScriptRoot\Sequence.py" -Raw)+"`n"+(Get-Content "$PSScriptRoot\ReadUART.py" -Raw)
  $fresh=Read-Calibration
  $limitsText=($fresh|ForEach-Object {"[$([int]$_.min),$([int]$_.max)]"}) -join ','
  $src="jog_speed=$(Get-JogSpeed)`nsoft=[$limitsText]`n"+$src
  $bytes=[Text.Encoding]::ASCII.GetBytes($src)
  $directCommand="echo $([Convert]::ToBase64String($bytes)) | base64 -d | sudo -n python3 -"
 }elseif($mode -in 'uart','capture' -or ($mode -eq 'preview' -and $i -eq 5)){
  $rosArgs='state'
 }
 if($mode -eq 'jog'){
  if(!$enable.Checked -or !$script:token -or $i -ne 5 -or ([datetime]::UtcNow-$script:stamp).TotalSeconds -gt 60){
   Reset-Panel
   foreach($c in $inputs){$c.Enabled=$true}
   $play.Enabled=$seek.Enabled=$true
   $readout.Text='预览已过期，请重新连接并预览'
   return
  }
  $deadline=[DateTimeOffset]::UtcNow.ToUnixTimeSeconds()+10
  if($useRos){$rosArgs="jog $script:sid $script:delta $deadline $script:token"}
  else{$directCommand+=" jog $script:sid $script:delta $deadline $script:token"}
 }
 if($mode -eq 'preview' -and $i -ne 5){
  $cfg=@{name=$name;speed=(Get-JogSpeed);points=(Get-Content $pathPoints -Raw|ConvertFrom-Json);factory=(Get-Content "$PSScriptRoot\factory-map.json" -Raw|ConvertFrom-Json).$name}
  if($i -eq 0){$cfg.name="factory_ready";$cfg.factory=(Get-Content "$PSScriptRoot\factory-map.json" -Raw|ConvertFrom-Json).factory_ready}
  $cfg|Add-Member NoteProperty tolerance $(if($name -eq 'pick'){30}else{3})
  $cfg|Add-Member NoteProperty allow_gripper_contact ($name -eq 'pick')
  $encodedPlan=Encode-Plan $cfg
  if($useRos){$rosArgs="preview $encodedPlan"}
  else{$directCommand+=" preview $encodedPlan"}
 }
 if($mode -eq 'execute'){
  if(!$enable.Checked -or $script:token -ne 'preset' -or ([datetime]::UtcNow-$script:stamp).TotalSeconds -gt 60){
   Reset-Panel;$play.Enabled=$seek.Enabled=$true;$readout.Text='预览已过期，请重新连接';return
  }
  $cfg=Decode-Plan $script:planToken
  $script:activeTolerance=if($cfg.PSObject.Properties['tolerance']){[int]$cfg.tolerance}elseif($cfg.name -eq 'pick'){30}else{3}
  $cfg|Add-Member NoteProperty expires ([DateTimeOffset]::UtcNow.ToUnixTimeSeconds()+13)
  $encodedPlan=Encode-Plan $cfg
  if($cfg.start){
   $view.ShowActual([ArmView]::ModelPose([double[]]$cfg.start))
   $xyz.Text=$view.CoordinatesText().Replace('Grip','ID1')
   $sourceLabel.Text='实机实际位置 · 轨迹即将开始'
  }
  if($useRos){$rosArgs="execute $encodedPlan"}
  else{$directCommand="sudo -n python3 -c 'import sys,base64;exec(base64.b64decode(sys.argv.pop(1)))' $([Convert]::ToBase64String($bytes)) execute $encodedPlan"}
 }
 if($mode -eq 'pad'){
  $script:stride=Get-PadSize
  $script:once=$padMode.SelectedIndex -eq 0
  $script:tap=0
  $padSize.Enabled=$padMode.Enabled=$false
  $padArgs="pad $($axisIds[$joint.SelectedIndex]) $script:stride $([int]$script:once)"
  if($useRos){$rosArgs=$padArgs}
  else{
   $src=(Get-Content "$PSScriptRoot\Joystick.py" -Raw)+"`n"+$src
   $code=[Convert]::ToBase64String([Text.Encoding]::ASCII.GetBytes($src))
   $directCommand="sudo -n python3 -u -c 'import sys,base64;exec(base64.b64decode(sys.argv.pop(1)))' $code $padArgs"
  }
 }
 if($useRos){
  $rosPrefix="docker exec -i jetauto bash -lc 'source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && export JETAUTO_SPEED=$(Get-JogSpeed) && exec python3 -m jetauto_arm.ros_client"
  $command="$rosPrefix $rosArgs'"
 }else{$command=$directCommand}
 $p=New-Object Diagnostics.Process
 $p.StartInfo.FileName='ssh.exe'
 $p.StartInfo.Arguments="-T -o ServerAliveInterval=5 -o ServerAliveCountMax=3 -o BatchMode=yes -o ProxyCommand=none -o ProxyJump=none -o ConnectTimeout=5 -o HostName=192.168.1.122 -o HostKeyAlias=192.168.1.120 -o StrictHostKeyChecking=yes jetson `"$command`""
 $p.StartInfo.UseShellExecute=$false
 $p.StartInfo.CreateNoWindow=$true
 $p.StartInfo.RedirectStandardInput=$p.StartInfo.RedirectStandardOutput=$p.StartInfo.RedirectStandardError=$true
 $null=$p.Start()
 $script:proc=$p
 if($mode -eq 'pad'){
  $script:padActive=$true;$script:ending=$false;$script:neutral=$false
  $script:sign=if($reverse.Checked){-1}else{1}
  $script:report='';$script:reply=$p.StandardOutput.ReadLineAsync()
  $timer.Interval=20;$pad.Text='退出键控 · Esc';$reverse.Enabled=$false
  [void]$pad.Focus()
 }elseif($mode -eq 'execute'){
  $script:liveOutput=''
  $script:liveLine=$p.StandardOutput.ReadLineAsync()
  $script:frameTotal=$cfg.frames.Count
  $log.Clear()
  $seek.Value=0
 }else{$script:outTask=$p.StandardOutput.ReadToEndAsync()}
 $script:errTask=$p.StandardError.ReadToEndAsync()
 Reset-Panel
 foreach($c in $inputs){$c.Enabled=$false}
 $transport=if($useRos){'ROS 2 arm_node'}else{'局域网直连 UART'}
 $status.Text="正在通过 $transport 读取机械臂位置…"
 if($mode -eq "jog"){$status.Text="正在发送单步并复测，请保持距离，勿重复操作"}
 if($mode -eq 'execute' -and $choice.SelectedIndex -eq 0){
  $stop.Enabled=$false
  $status.Text='正在校验原厂终点 · 下发后无法软件取消'
 }elseif($mode -eq 'execute'){$stop.Enabled=$true;$status.Text='执行中 · 每帧回读，取消只阻止后续帧。'}
 if($mode -eq 'pad'){$stop.Enabled=$true;$stop.Text='退出键控 · Esc'}else{$pad.Enabled=$false}
 if($mode -eq 'jog'){$status.Text="单步指令时长 $((Get-JogMs)/1000) 秒，正在校验、执行并复测…"}
 $timer.Start()
}
function Finish-PanelRequest {
 if($script:requestMode -eq 'execute'){
  while($script:liveLine -and $script:liveLine.IsCompleted){
   $line=$script:liveLine.Result
   if($null -eq $line){$script:liveLine=$null;break}
   $script:liveLine=$proc.StandardOutput.ReadLineAsync()
   $script:liveOutput+=$line+"`n"
   if($line -notmatch '^LIVE '){
    $log.AppendText($line+"`n");$log.ScrollToCaret()
   }
   if($line -match '^FRAME (\d+) TARGET'){
    $script:frameNo=[int]$Matches[1]
    if($choice.SelectedIndex -eq 0){$status.Text="原厂终点已下发 · 等待到位回读，无法撤回"}else{$status.Text="执行中 · 第 $script:frameNo / $script:frameTotal 段 · 取消只阻止后续段"}
   }
   if($line -match '^LIVE ([0-9 ]+)$'){
    $feedback=[double[]]($Matches[1] -split ' ')
    $view.ShowActual([ArmView]::ModelPose($feedback))
    $xyz.Text=$view.CoordinatesText()
    $readout.Text="实时实测 ID 1 / 2 / 3 / 4 / 5 / 7    "+($feedback -join '  ')
    $sourceLabel.Text="实机实时位置 · 第 $script:frameNo / $script:frameTotal 段"
   }
   if($line -match '^(ACTUAL|RECHECK) ([0-9 ]+)$'){
    $feedback=[double[]]($Matches[2] -split ' ')
    $view.ShowActual([ArmView]::ModelPose($feedback))
    $xyz.Text=$view.CoordinatesText()
    $readout.Text="实测 ID 1 / 2 / 3 / 4 / 5 / 7    "+($feedback -join '  ')
    $sourceLabel.Text="实测反馈 · 第 $script:frameNo / $script:frameTotal 段"
    $seek.Value=[int]($seek.Maximum*$script:frameNo/$script:frameTotal)
    $clockLabel.Text="$script:frameNo / $script:frameTotal 段"
   }
  }
  if($script:liveLine){return}
 }
 if(!$proc.HasExited){return}
 $timer.Stop();$pad.Enabled=$true
 $s=if($script:requestMode -eq 'execute'){$script:liveOutput+$errTask.Result}else{$outTask.Result+$errTask.Result}
 if($script:usingRos -and $proc.ExitCode -eq 86 -and $s -match 'ROS_UNAVAILABLE'){
  $script:rosUnavailable=$true
  $fallbackMode=$script:requestMode
  $proc.Dispose()
  Start-PanelRequest $fallbackMode -Direct
  return
 }
 $log.Text=$s -replace '(?m)^(?:PLAN|LIVE) .*\r?\n',''
 foreach($c in $inputs){$c.Enabled=$true}
 $play.Enabled=$seek.Enabled=$true
 Reset-Panel
 $readout.Text='未获得完整回读，请保持机械臂静止后重试'
 $status.Text='未更新姿态，请查看连接日志。' 
 if($s -match 'Arm busy|port busy'){
  $readout.Text='未回读 · 串口由 ROS 2 机械臂节点占用'
  $status.Text='ROS 2 机械臂节点仍在占用串口，已阻止旧驱动并发访问。请稍后重新连接。'
 }
 if($s -match "Invalid or missing servo limits"){$status.Text="未取得一致的舵机限位，已锁定。请重新连接并预览。"}
 if($s -match '(?m)^READBACK ((?:\d+ ){5}\d+)\r?$'){
  $pulse=[double[]]($Matches[1] -split ' ')
  $script:snapshot=$pulse.Clone();$script:sampleTime=Get-Date -Format HH:mm:ss
  $readout.Text="实测 $(Get-Date -Format HH:mm:ss)    "+((0..5 | ForEach-Object {"ID$(@(1,2,3,4,5,7)[$_])  $($pulse[$_])"}) -join '     ')
  # The action library has ID10. Never treat ID7 as its initial pulse.
  $model=[ArmView]::ModelPose($pulse)
  $start=if($choice.SelectedIndex -eq 5){$pulse -join ' '}else{$model -join ' '}
  if($script:requestMode -eq 'preview'){
   Set-Sequence ("NOW $start`n"+$s)
   $view.MoveTo($model,$true)
  }else{
   $view.ShowActual($model)
  }
  $xyz.Text=$view.CoordinatesText().Replace('Grip','ID1')
  $sourceLabel.Text=if($script:requestMode -eq 'execute'){'实机最终位置 · 六轴实测回读'}else{'UART 实测快照 · 五轴姿态按模型估算'}
  $status.Text='已回读 6 路。点击模拟播放可从当前五轴姿态预览，实机不会动作。'
  if($choice.SelectedIndex -eq 5 -and !(Get-JogDelta)){$play.Enabled=$seek.Enabled=$false}
  if($script:requestMode -eq 'jog'){
   $actual=$pulse[$joint.SelectedIndex]
   $status.Text="ID $script:sid   目标 $script:goal   回读 $actual   偏差 $($actual-$script:goal) 脉冲。再次单步请重新预览。"
  }elseif($choice.SelectedIndex -eq 5 -and $script:requestMode -eq 'preview' -and $proc.ExitCode -eq 0){
   $k=$joint.SelectedIndex
   $script:sid=@(1,2,3,4,5,7)[$k]
   $script:delta=Get-JogDelta
   $script:goal=[int]$pulse[$k]+$script:delta
   $valid=$false
   if($s -match "(?m)^LIMIT $script:sid ([0-9]+) ([0-9]+)\r?$"){
    $low=[int]$Matches[1];$high=[int]$Matches[2]
    $lo=$low-[int]$pulse[$k];$hi=$high-[int]$pulse[$k]
    $valid=($low -ge 0 -and $low -lt $high -and $high -le 1000 -and $lo -le 0 -and $hi -ge 0)
   }
   if(!$valid){
    $status.Text='限位回读无效或当前位置越界，禁止执行。'
    $play.Enabled=$seek.Enabled=$false
   }elseif($script:delta -ge $lo -and $script:delta -le $hi){
    $script:token=$pulse -join ' '
    $script:stamp=[datetime]::UtcNow
    $enable.Enabled=$true
    $run.Text="实机执行 ID $script:sid   $($pulse[$k]) → $script:goal   /   $( (Get-JogMs)/1000 ) 秒"
    $status.Text="ID $script:sid · 可调 $lo 到 $hi 脉冲 · 预览有效 60 秒"
   }else{
    $play.Enabled=$seek.Enabled=$false
    $status.Text="超出舵机限位 $low ~ $high。当前 ID $script:sid 可输入 $lo 到 $hi 脉冲（不含 0）。"
   }
  }
  if($proc.ExitCode -eq 0){
   if($script:requestMode -eq 'capture'){Save-Point $pulse}
   if($script:requestMode -eq 'preview' -and $choice.SelectedIndex -ne 5){Apply-Preset $s $model}
   if($script:requestMode -eq 'execute'){
    $status.Text="本次轨迹已进入 ±$($script:activeTolerance) 脉冲容差。再次执行需重新预览。"
    $play.Enabled=$seek.Enabled=$false
   }
  }
 }
 if($script:requestMode -in 'jog','execute' -and $proc.ExitCode -ne 0){
  $status.Text='执行未确认，可能已移动。请检查实机并重新读取，勿直接重发。'
 }
 if($script:requestMode -eq 'execute' -and $s -match '(?m)^NOT_REACHED (\d+) ([0-9 ]+)'){
  $frameNo=$Matches[1];$targets=[int[]]($Matches[2] -split ' +')
  $faults=@{}
  if($s -match '(?m)^STOP_AXES ([^\r\n]+)'){
   foreach($pair in $Matches[1].Split(' ')){
    $key,$why=$pair.Split(':')
    $faults[$key]=@{limit='越界';endpoint='终点偏差';tracking='跟踪偏差';diverging='偏差变大';low_progress='进展不足'}[$why]
   }
  }
  $diffs=for($j=0;$j -lt 6;$j++){
   $diff=$pulse[$j]-$targets[$j]
   $axis=[string]$axisIds[$j]
   if($faults.ContainsKey($axis)){"ID $axis $($faults[$axis]) $diff"}
   elseif(!$faults.Count -and [math]::Abs($diff) -gt $script:activeTolerance){"ID $axis 差 $diff"}
  }
  $status.Text="第 $frameNo 帧未到位 · "+($diffs -join '，')+' · 未自动补发'
  $sourceLabel.Text='未到位 · 显示末次回读姿态'
  $seek.Value=[int]($seek.Maximum*[int]$frameNo/$script:frameTotal)
  $clockLabel.Text="$frameNo / $script:frameTotal 段"
  $play.Enabled=$seek.Enabled=$false
 }elseif($script:requestMode -eq 'execute' -and $choice.SelectedIndex -eq 0 -and $proc.ExitCode -eq 0){
  $gap=Get-FactoryGap $pulse
  $status.Text=if($gap -le 3){'已到原厂脉冲目标 ±3，请核实实物姿态。'}else{"未到原厂终点 · 最大差 $gap 脉冲。"}
 }
 if($script:requestMode -eq 'execute' -and $proc.ExitCode -eq 0){
  $seek.Value=$seek.Maximum
  $clockLabel.Text="$script:frameTotal / $script:frameTotal 段"
 }
 $proc.Dispose()
}
$timer.Add_Tick({if($script:padActive){Update-Pad}else{Finish-PanelRequest}})
foreach($c in @($choice,$speed,$joint)){$c.Add_SelectedIndexChanged({Reset-Panel})}
$step.Add_TextChanged({Reset-Panel})
$enable.Add_CheckedChanged({$run.Enabled=$enable.Checked -and !!$script:token})
$preview.Add_Click({Start-PanelRequest preview})
$uart.Add_Click({Start-PanelRequest uart})
$capture.Add_Click({Start-PanelRequest capture})
$run.Add_Click({if($enable.Checked -and $script:token){
 if($script:token -eq 'preset'){
  if($choice.SelectedIndex -eq 0 -and [Windows.Forms.MessageBox]::Show($form,'一次下发原厂终点，途中不复测，取消无法中止已发动作。实机机械零位未校准，请先核实方向、全程间隙、温升及断电条件。确认执行整条轨迹？','原厂准备位 · 整段执行','YesNo','Warning','Button2') -ne 'Yes'){return}
  Start-PanelRequest execute
 }else{Start-PanelRequest jog}
}})
$stop.Add_Click({if($script:padActive){Close-Pad;return};if(!$proc.HasExited){$proc.StandardInput.Close();$status.Text='已请求取消后续帧'}})
$form.Add_FormClosing({param($sender,$e) if($timer.Enabled){$e.Cancel=$true;$stop.PerformClick()}})
Reset-Panel
. "$PSScriptRoot\Scene.ps1"
$progressLabel.SetBounds(16,590,500,32)
Apply-Calibration
. "$PSScriptRoot\Pad.ps1"
. "$PSScriptRoot\Chassis.ps1"
. "$PSScriptRoot\Camera.ps1"
if($PadTest){
 $choice.SelectedIndex=5
 Start-PanelRequest pad
 while($timer.Enabled){Update-Pad;Start-Sleep -Milliseconds 15}
 $status.Text;$log.Text
}elseif($UartTest){
 Start-PanelRequest uart
 $uartWatch=[Diagnostics.Stopwatch]::StartNew()
 while($timer.Enabled -and $uartWatch.Elapsed.TotalSeconds -lt 20){
  [Windows.Forms.Application]::DoEvents();Start-Sleep -Milliseconds 15
 }
 if($timer.Enabled){throw 'UART/ROS request timeout'}
 $log.Text;$status.Text;$xyz.Text
 if($enable.Enabled -or $run.Enabled){throw 'Unsafe state'}
}elseif($ExecuteTest){
 $form.Show();[Windows.Forms.Application]::DoEvents()
 $choice.SelectedIndex=0
 Start-PanelRequest preview
 $previewWatch=[Diagnostics.Stopwatch]::StartNew()
 while($timer.Enabled -and $previewWatch.Elapsed.TotalSeconds -lt 15){
  [Windows.Forms.Application]::DoEvents();Start-Sleep -Milliseconds 15
 }
 if($timer.Enabled -or !$script:token){throw 'Execute test preview failed'}
 $enable.Checked=$true
 Start-PanelRequest execute
 $execWatch=[Diagnostics.Stopwatch]::StartNew()
 while($timer.Enabled -and $execWatch.Elapsed.TotalSeconds -lt 20){
  [Windows.Forms.Application]::DoEvents();Start-Sleep -Milliseconds 15
 }
 $execLog=$log.Text;$execStatus=$status.Text
 Write-Output $execLog
 Write-Output $execStatus
 $form.Close()
 if($timer.Enabled -or $execLog -notmatch 'READBACK' -or $execStatus -notmatch '脉冲目标'){throw 'Execute test failed'}
}elseif($MotionTest){
 $form.Show();[Windows.Forms.Application]::DoEvents()
 $choice.SelectedIndex=1;$play.PerformClick()
 $firstFrames=$view.TotalRenderedFrames
 $bench=New-Object Diagnostics.Stopwatch
 $bench.Start()
 while($bench.ElapsedMilliseconds -lt 1600){[Windows.Forms.Application]::DoEvents();Start-Sleep -Milliseconds 2}
 $frames=$view.TotalRenderedFrames-$firstFrames
 $advance=$seek.Value
 $measuredFps=$view.RenderFps
 $play.PerformClick()
 $beforePose=$view.TotalRenderedFrames
 $view.MoveTo([ArmView]::ModelPose([double[]]@(525,200,143,654,740,556)),$true)
 $poseWatch=New-Object Diagnostics.Stopwatch
 $poseWatch.Start()
 while($poseWatch.ElapsedMilliseconds -lt 320){[Windows.Forms.Application]::DoEvents();Start-Sleep -Milliseconds 2}
 $poseFrames=$view.TotalRenderedFrames-$beforePose
 $result="native_frames=$frames advance_ms=$advance render_fps=$([Math]::Round($measuredFps,1)) feedback_frames=$poseFrames"
 Write-Output $result
 if($env:JETAUTO_UI_SNAPSHOT){
  $form.TopMost=$true;$form.Activate();[Windows.Forms.Application]::DoEvents();Start-Sleep -Milliseconds 120
  $bounds=$form.Bounds
  $bmp=New-Object Drawing.Bitmap $bounds.Width,$bounds.Height
  $gfx=[Drawing.Graphics]::FromImage($bmp)
  $gfx.CopyFromScreen($bounds.Location,[Drawing.Point]::Empty,$bounds.Size)
  $bmp.Save($env:JETAUTO_UI_SNAPSHOT,[Drawing.Imaging.ImageFormat]::Png)
  $gfx.Dispose();$bmp.Dispose()
  $form.TopMost=$false
 }
 $form.Close()
 if($frames -lt 35 -or $advance -lt 500 -or $advance -gt $seek.Maximum -or $poseFrames -lt 8){throw "Motion test failed: $result"}
}elseif($RenderTest){
 $form.Show();[Windows.Forms.Application]::DoEvents()
 foreach($i in 0..5){$choice.SelectedIndex=$i;$seek.Value=$seek.Maximum;Show-Frame;$xyz.Text;$sourceLabel.Text}
  $choice.SelectedIndex=1
 $play.PerformClick();Start-Sleep -Milliseconds 180;[Windows.Forms.Application]::DoEvents()
 if($seek.Value -le 0){throw "Playback failed"}
 $play.PerformClick()
 $seek.Value=4000;Show-Frame
 [Windows.Forms.Application]::DoEvents()
 $view.Snap("$PSScriptRoot\..\work\render.png")
 $form.Close()
}elseif($PreviewTest){
 Start-PanelRequest preview
 $proc.WaitForExit()
 Finish-PanelRequest
 $status.Text;$sourceLabel.Text;$seek.Maximum;$log.Text; if($log.Text -notmatch "READBACK" -or $log.Text -match "NO_RRC"){throw "Preview failed"}; $seek.Value=$seek.Maximum;Show-Frame;$xyz.Text;$sourceLabel.Text
}elseif($CameraTest){
 $form.Show();[Windows.Forms.Application]::DoEvents()
 if(!$script:cameraRunning){Start-CameraPreview}
 $uiCpuStart=[Diagnostics.Process]::GetCurrentProcess().TotalProcessorTime.TotalMilliseconds
 $camSeconds=3.0
 if($env:JETAUTO_CAMERA_TEST_SECONDS -and $env:JETAUTO_CAMERA_TEST_SECONDS -match '^\d+(\.\d+)?$'){
  $camSeconds=[Math]::Max(1.0,[Math]::Min(30.0,[double]$env:JETAUTO_CAMERA_TEST_SECONDS))
 }
 $playWithCamera=($env:JETAUTO_CAMERA_PLAY_TEST -eq '1')
 if($playWithCamera){
  $choice.SelectedIndex=1
  $play.PerformClick()
  $playFramesStart=$view.TotalRenderedFrames
  $playWatch=[Diagnostics.Stopwatch]::StartNew()
 }
 $camWatch=[Diagnostics.Stopwatch]::StartNew()
 $camDeadline=[Math]::Max(15.0,$camSeconds+5.0)
 while($camWatch.Elapsed.TotalSeconds -lt $camDeadline){
  [Windows.Forms.Application]::DoEvents();Start-Sleep -Milliseconds 2
  $dStats=$script:cameraDepthClient.GetStats()
  $gStats=$script:cameraGripperClient.GetStats()
  if($camWatch.Elapsed.TotalSeconds -ge $camSeconds -and $dStats.TotalFrames -ge 20 -and $gStats.TotalFrames -ge 20){break}
 }
 [Windows.Forms.Application]::DoEvents()
 $dStats=$script:cameraDepthClient.GetStats()
 $gStats=$script:cameraGripperClient.GetStats()
 $totalKib=$dStats.Kbps+$gStats.Kbps
 $totalMbps=$totalKib*1024.0*8.0/1000000.0
 $uiCpuMs=[Diagnostics.Process]::GetCurrentProcess().TotalProcessorTime.TotalMilliseconds-$uiCpuStart
 $uiCpuPct=$uiCpuMs/[Math]::Max(1.0,$camWatch.Elapsed.TotalMilliseconds)*100.0
 $cameraRenderFps=0.0
 if($playWithCamera){
  $play.PerformClick()
  $cameraRenderFps=($view.TotalRenderedFrames-$playFramesStart)/[Math]::Max(.001,$playWatch.Elapsed.TotalSeconds)
 }
 $camResult=(
  'depth_fps={0:F1} depth_kib_s={1:F1} gripper_fps={2:F1} gripper_kib_s={3:F1} total_mbps={4:F2} frames={5}/{6} ui_cpu_one_core_pct={7:F1} render_fps={8:F1}' -f `
   $dStats.Fps,$dStats.Kbps,$gStats.Fps,$gStats.Kbps,$totalMbps,$dStats.TotalFrames,$gStats.TotalFrames,$uiCpuPct,$cameraRenderFps
 )
 if($env:JETAUTO_UI_SNAPSHOT){
  $form.TopMost=$true;$form.Activate();[Windows.Forms.Application]::DoEvents();Start-Sleep -Milliseconds 120
  $bounds=$form.Bounds
  $bmp=New-Object Drawing.Bitmap $bounds.Width,$bounds.Height
  $gfx=[Drawing.Graphics]::FromImage($bmp)
  $gfx.CopyFromScreen($bounds.Location,[Drawing.Point]::Empty,$bounds.Size)
  $bmp.Save($env:JETAUTO_UI_SNAPSHOT,[Drawing.Imaging.ImageFormat]::Png)
  $gfx.Dispose();$bmp.Dispose()
  $form.TopMost=$false
 }
 Write-Output $camResult
 $form.Close()
 if($dStats.TotalFrames -lt 20 -or $gStats.TotalFrames -lt 20){throw "Camera preview failed: $camResult"}
}elseif($ChassisTest){
 $form.Show();[Windows.Forms.Application]::DoEvents()
 try{
  $chassisConnect.PerformClick()
  $connectWatch=[Diagnostics.Stopwatch]::StartNew()
  while(!$script:chassisConnected -and $connectWatch.Elapsed.TotalSeconds -lt 10){
   [Windows.Forms.Application]::DoEvents();Start-Sleep -Milliseconds 20
  }
  if(!$script:chassisConnected){throw 'Chassis UI connection failed'}
  Start-ChassisVelocity 'forward'
  $moveWatch=[Diagnostics.Stopwatch]::StartNew()
  while($moveWatch.ElapsedMilliseconds -lt 280){[Windows.Forms.Application]::DoEvents();Start-Sleep -Milliseconds 10}
  Stop-ChassisVelocity
  $settleWatch=[Diagnostics.Stopwatch]::StartNew()
  while($settleWatch.ElapsedMilliseconds -lt 350){[Windows.Forms.Application]::DoEvents();Start-Sleep -Milliseconds 10}
  $chassisCount.Text='50'
  Start-ChassisCountDrive -1
  $driveWatch=[Diagnostics.Stopwatch]::StartNew()
  while($script:chassisDriveActive -and $driveWatch.Elapsed.TotalSeconds -lt 8){
   [Windows.Forms.Application]::DoEvents();Start-Sleep -Milliseconds 20
  }
  if($script:chassisDriveActive){throw 'Chassis UI closed-loop timeout'}
  Write-Output ($chassisStatus.Text+' | '+$chassisMotion.Text+' | '+$chassisEncoder.Text+' | '+$chassisBattery.Text)
 }finally{
  $form.Close()
 }
}elseif($Test){
 foreach($i in 0..5){$choice.SelectedIndex=$i;Start-PanelRequest preview;$proc.WaitForExit();Finish-PanelRequest;$status.Text;$log.Text;$run.Text;if($i -eq 5){$enable.Checked=$true;if(!$run.Enabled){throw "Arm failed"};$step.Text="-7";if($run.Enabled){throw "Reset failed"}}}
}else{[void]$form.ShowDialog()}






























