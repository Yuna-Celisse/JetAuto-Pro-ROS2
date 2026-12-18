$form.ClientSize='1220,858'
$chassisBox=New-Object Windows.Forms.GroupBox
$chassisBox.Text='底盘运动控制'
$chassisBox.SetBounds(16,638,1188,207)
$chassisBox.BackColor='#F8FAFC'
$form.Controls.Add($chassisBox)

function New-ChassisWidget($type,$label,$x,$y,$w,$h){
 $c=New-Object "Windows.Forms.$type"
 $c.SetBounds($x,$y,$w,$h)
 $c.Text=$label
 $chassisBox.Controls.Add($c)
 return $c
}

$chassisStatus=New-ChassisWidget Label '底盘未连接 · 点击右侧按钮建立 ROS 2 控制通道' 14 24 860 26
$chassisStatus.ForeColor='#475569'
$chassisConnect=New-ChassisWidget Button '连接底盘' 898 17 128 36
$chassisConnect.BackColor='#93C5FD'
$chassisConnect.FlatStyle='Flat'
$chassisStop=New-ChassisWidget Button '立即停车' 1038 17 132 36
$chassisStop.BackColor='#DC2626'
$chassisStop.ForeColor='White'
$chassisStop.FlatStyle='Flat'
$chassisStop.Font=New-Object Drawing.Font('Microsoft YaHei UI',10,[Drawing.FontStyle]::Bold)

$chassisForward=New-ChassisWidget Button '↑ 前进' 98 62 76 36
$chassisRotateLeft=New-ChassisWidget Button '↺ 左转' 14 62 76 36
$chassisLeft=New-ChassisWidget Button '← 左移' 14 102 76 36
$chassisMiddleStop=New-ChassisWidget Button '■ 停' 98 102 76 36
$chassisMiddleStop.BackColor='#FDE68A'
$chassisBackward=New-ChassisWidget Button '↓ 后退' 98 142 76 36
$chassisRight=New-ChassisWidget Button '→ 右移' 182 102 76 36
$chassisRotateRight=New-ChassisWidget Button '↻ 右转' 182 62 76 36
$chassisSpeedCaption=New-ChassisWidget Label '连续速度' 280 57 110 24
$chassisSpeed=New-ChassisWidget ComboBox '' 280 82 184 32
$chassisSpeed.DropDownStyle='DropDownList'
$chassisSpeed.Items.AddRange([object[]]@(
 '0.06 m/s · 慢速',
 '0.10 m/s · 标准',
 '0.14 m/s · 较快',
 '0.18 m/s · 快速'
))
$chassisSpeed.SelectedIndex=1
$chassisVelocityButtons=@(
 $chassisForward,$chassisBackward,$chassisLeft,$chassisRight,
 $chassisRotateLeft,$chassisRotateRight
)
$chassisVelocityScript=@($chassisForward,$chassisRotateLeft,$chassisLeft,$chassisMiddleStop,$chassisBackward,$chassisRight,$chassisRotateRight)
$chassisSpeedHint=New-ChassisWidget Label '按住方向按钮连续运动，松开即停' 280 119 240 24
$chassisSpeedHint.ForeColor='#64748B'

$chassisCountCaption=New-ChassisWidget Label '闭环计数' 280 148 70 26
$chassisCount=New-ChassisWidget TextBox '500' 350 145 72 30
$chassisCount.TextAlign='Center'
$chassisCount.MaxLength=4
$chassisDriveForward=New-ChassisWidget Button '闭环前进' 430 143 86 34
$chassisDriveBackward=New-ChassisWidget Button '闭环后退' 522 143 86 34
$chassisDriveForward.BackColor='#BBF7D0'
$chassisDriveBackward.BackColor='#FED7AA'

$chassisEncoder=New-ChassisWidget Label '编码器    --    --    --    --' 632 57 520 32
$chassisEncoder.BackColor='#10253B'
$chassisEncoder.ForeColor='#78E5CF'
$chassisEncoder.TextAlign='MiddleLeft'
$chassisEncoder.Font=New-Object Drawing.Font('Consolas',11,[Drawing.FontStyle]::Bold)
$chassisBattery=New-ChassisWidget Label '电池    -- mV' 632 94 520 28
$chassisBattery.ForeColor='#0F766E'
$chassisBattery.Font=New-Object Drawing.Font('Consolas',10,[Drawing.FontStyle]::Bold)
$chassisMotion=New-ChassisWidget Label '运动反馈：等待连接' 632 127 520 28
$chassisMotion.ForeColor='#334155'
$chassisHint=New-ChassisWidget Label '闭环运动自动停车并校验 ±2 计数 · 松开方向按钮立即命令停车' 632 159 520 26
$chassisHint.ForeColor='#64748B'
$chassisHint.Font=New-Object Drawing.Font('Microsoft YaHei UI',8.5)

$script:chassisProc=$null
$script:chassisLine=$null
$script:chassisErrTask=$null
$script:chassisConnected=$false
$script:chassisVelocity=''
$script:chassisDriveActive=$false
$script:chassisDriveTargets=@()
$script:chassisTimer=New-Object Windows.Forms.Timer
$script:chassisTimer.Interval=50

function Set-ChassisControlsEnabled([bool]$connected){
 foreach($c in $chassisVelocityButtons){$c.Enabled=$connected -and !$script:chassisDriveActive}
 $chassisMiddleStop.Enabled=$connected
 $chassisSpeed.Enabled=$connected
 $chassisCount.Enabled=$connected
 $chassisDriveForward.Enabled=$connected -and !$script:chassisDriveActive
 $chassisDriveBackward.Enabled=$connected -and !$script:chassisDriveActive
 $chassisStop.Enabled=($null -ne $script:chassisProc)
}

function Get-ChassisSpeed {
 return @(0.06,0.10,0.14,0.18)[$chassisSpeed.SelectedIndex]
}

function Get-ChassisAngularSpeed {
 return @(0.20,0.35,0.50,0.65)[$chassisSpeed.SelectedIndex]
}

function Format-ChassisVelocity([double]$vx,[double]$vy,[double]$wz){
 $culture=[Globalization.CultureInfo]::InvariantCulture
 return [string]::Format(
  $culture,'{0:F3} {1:F3} {2:F3}',$vx,$vy,$wz)
}

function Send-ChassisCommand([string]$line){
 $p=$script:chassisProc
 if($null -eq $p -or $p.HasExited){return $false}
 try{
  $p.StandardInput.WriteLine($line)
  $p.StandardInput.Flush()
  return $true
 }catch{
  $chassisStatus.Text='底盘控制通道已断开'
  return $false
 }
}

function Stop-ChassisVelocity {
 $script:chassisVelocity=''
 if($script:chassisConnected){[void](Send-ChassisCommand '0 0 0')}
}

function Start-ChassisVelocity([string]$direction){
 if(!$script:chassisConnected -or $script:chassisDriveActive){
  if($script:chassisDriveActive){$chassisStatus.Text='闭环运动执行中，请等待到位或点击立即停车'}
  return
 }
 $linear=Get-ChassisSpeed
 $angular=Get-ChassisAngularSpeed
 switch($direction){
  'forward'{$line=Format-ChassisVelocity $linear 0 0}
  'backward'{$line=Format-ChassisVelocity (-$linear) 0 0}
  'left'{$line=Format-ChassisVelocity 0 $linear 0}
  'right'{$line=Format-ChassisVelocity 0 (-$linear) 0}
  'rotateLeft'{$line=Format-ChassisVelocity 0 0 $angular}
  'rotateRight'{$line=Format-ChassisVelocity 0 0 (-$angular)}
  default{return}
 }
 $script:chassisVelocity=$line
 [void](Send-ChassisCommand $line)
 $labels=@{forward='前进';backward='后退';left='左移';right='右移';rotateLeft='左转';rotateRight='右转'}
 $chassisStatus.Text="连续运动 · $($labels[$direction]) · 松开按钮即停车"
 $chassisMotion.Text="运动反馈：$($labels[$direction]) · $($chassisSpeed.Text)"
}

function Stop-ChassisAll {
 Stop-ChassisVelocity
 if($script:chassisConnected){[void](Send-ChassisCommand 'stop')}
}

function Invoke-ChassisLine([string]$line){
 if($line -match '^READY$'){
  $script:chassisConnected=$true
  $chassisConnect.Text='断开底盘'
  $chassisStatus.Text='底盘已连接 · ROS 2 / jetauto_chassis_i2c'
  $chassisStatus.ForeColor='#0F766E'
  Set-ChassisControlsEnabled $true
 }elseif($line -match '^STATE (-?\d+) (-?\d+) (-?\d+) (-?\d+) (\d+)$'){
  $a=[int]$Matches[1];$b=[int]$Matches[2];$c=[int]$Matches[3];$d=[int]$Matches[4]
  $chassisEncoder.Text="编码器  {0,6}  {1,6}  {2,6}  {3,6}" -f $a,$b,$c,$d
  $chassisBattery.Text="电池    $($Matches[5]) mV"
 }elseif($line -match '^DRIVE_START ([-\d ]+)$'){
  $script:chassisDriveActive=$true
  $script:chassisDriveTargets=[int[]]($Matches[1] -split ' +')
  Stop-ChassisVelocity
  Set-ChassisControlsEnabled $true
  $target=$script:chassisDriveTargets[0]
  $action=if($target -lt 0){'后退'}else{'前进'}
  $chassisStatus.Text="闭环$action执行中 · 目标 $([Math]::Abs($target)) 计数 · 可点击立即停车"
  $chassisMotion.Text="运动反馈：闭环$action中"
 }elseif($line -match '^DRIVE_RESULT ([-\d ]+)$'){
  $actual=[int[]]($Matches[1] -split ' +')
  $script:chassisDriveActive=$false
  Set-ChassisControlsEnabled $true
  $maxError=0
  if($script:chassisDriveTargets.Count -eq 4 -and $actual.Count -eq 4){
   for($i=0;$i -lt 4;$i++){
    $maxError=[Math]::Max($maxError,[Math]::Abs($actual[$i]-$script:chassisDriveTargets[$i]))
   }
  }
  $chassisStatus.Text="闭环运动已停车 · 实际计数 $($actual -join ' / ') · 最大误差 $maxError"
  $chassisMotion.Text="运动反馈：到位并停车 · 最大误差 $maxError 计数"
  $script:chassisDriveTargets=@()
 }elseif($line -eq 'STOPPED'){
  if(!$script:chassisDriveActive){
   $chassisStatus.Text='已发送立即停车 · 四轮速度清零'
   $chassisMotion.Text='运动反馈：已停车'
  }
 }elseif($line -match '^ERROR (.+)$'){
  if($script:chassisDriveActive){
   $script:chassisDriveActive=$false
   $script:chassisDriveTargets=@()
   Set-ChassisControlsEnabled $true
  }
  $chassisStatus.ForeColor='#B91C1C'
  $chassisStatus.Text="底盘错误：$($Matches[1])"
 }
}

function Update-Chassis {
 while($script:chassisLine -and $script:chassisLine.IsCompleted){
  try{$line=$script:chassisLine.Result}catch{$line=$null}
  if($null -eq $line){$script:chassisLine=$null;break}
  $p=$script:chassisProc
  if($null -ne $p){$script:chassisLine=$p.StandardOutput.ReadLineAsync()}
  Invoke-ChassisLine $line
 }
 if($script:chassisConnected -and $script:chassisVelocity){
  [void](Send-ChassisCommand $script:chassisVelocity)
 }
 $p=$script:chassisProc
 if($null -eq $p -or !$p.HasExited -or $script:chassisLine){return}
 $script:chassisTimer.Stop()
 $detail=''
 try{if($script:chassisErrTask -and $script:chassisErrTask.IsCompleted){$detail=$script:chassisErrTask.Result.Trim()}}catch{}
 try{$exitCode=$p.ExitCode}catch{$exitCode=-1}
 $script:chassisProc=$null
 $script:chassisConnected=$false
 $script:chassisVelocity=''
 $script:chassisDriveActive=$false
 $chassisConnect.Text='连接底盘'
 $chassisStatus.ForeColor='#B91C1C'
 $chassisStatus.Text=if($detail){"底盘连接已断开：$detail"}else{"底盘连接已断开 · 退出码 $exitCode"}
 $chassisMotion.Text='运动反馈：连接已断开'
 Set-ChassisControlsEnabled $false
 try{$p.Dispose()}catch{}
}

function Connect-ChassisProcess {
 if($null -ne $script:chassisProc){
  $p=$script:chassisProc
  try{if(!$p.HasExited){Send-ChassisCommand 'stop';$p.StandardInput.Close()}}catch{}
  if(!$p.WaitForExit(800)){try{$p.Kill()}catch{}}
  return
 }
 $client="docker exec -i jetauto bash -lc 'source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && exec python3 -u -m jetauto_chassis_i2c.chassis_client teleop'"
 $p=New-Object Diagnostics.Process
 $p.StartInfo.FileName='ssh.exe'
 $p.StartInfo.Arguments="-T -o ServerAliveInterval=5 -o ServerAliveCountMax=3 -o BatchMode=yes -o ProxyCommand=none -o ProxyJump=none -o ConnectTimeout=5 -o HostName=192.168.1.122 -o HostKeyAlias=192.168.1.120 -o StrictHostKeyChecking=yes jetson `"$client`""
 $p.StartInfo.UseShellExecute=$false
 $p.StartInfo.CreateNoWindow=$true
 $p.StartInfo.RedirectStandardInput=$p.StartInfo.RedirectStandardOutput=$p.StartInfo.RedirectStandardError=$true
 try{
  $null=$p.Start()
 }catch{
  $chassisStatus.Text="无法启动底盘连接：$($_.Exception.Message)"
  $chassisStatus.ForeColor='#B91C1C'
  return
 }
 $script:chassisProc=$p
 $script:chassisLine=$p.StandardOutput.ReadLineAsync()
 $script:chassisErrTask=$p.StandardError.ReadToEndAsync()
 $chassisConnect.Text='正在连接…'
 $chassisStatus.ForeColor='#475569'
 $chassisStatus.Text='正在通过 LAN P2P 建立底盘 ROS 2 控制通道…'
 $chassisMotion.Text='运动反馈：正在连接'
 $chassisStop.Enabled=$true
 $script:chassisTimer.Start()
}

$chassisConnect.Add_Click({
 if($null -ne $script:chassisProc){
  Connect-ChassisProcess
  $script:chassisConnected=$false
  $script:chassisVelocity=''
  $chassisConnect.Text='连接底盘'
  $chassisStatus.ForeColor='#475569'
  $chassisStatus.Text='正在断开底盘控制通道…'
  Set-ChassisControlsEnabled $false
 }else{Connect-ChassisProcess}
})
$chassisStop.Add_Click({Stop-ChassisAll;$chassisStatus.Text='已发送立即停车命令';$chassisMotion.Text='运动反馈：已请求四轮清零'})
$chassisMiddleStop.Add_Click({Stop-ChassisAll})

$chassisForward.Add_MouseDown({param($s,$e) Start-ChassisVelocity 'forward'})
$chassisForward.Add_MouseUp({param($s,$e) Stop-ChassisVelocity})
$chassisForward.Add_MouseLeave({param($s,$e) Stop-ChassisVelocity})
$chassisBackward.Add_MouseDown({param($s,$e) Start-ChassisVelocity 'backward'})
$chassisBackward.Add_MouseUp({param($s,$e) Stop-ChassisVelocity})
$chassisBackward.Add_MouseLeave({param($s,$e) Stop-ChassisVelocity})
$chassisLeft.Add_MouseDown({param($s,$e) Start-ChassisVelocity 'left'})
$chassisLeft.Add_MouseUp({param($s,$e) Stop-ChassisVelocity})
$chassisLeft.Add_MouseLeave({param($s,$e) Stop-ChassisVelocity})
$chassisRight.Add_MouseDown({param($s,$e) Start-ChassisVelocity 'right'})
$chassisRight.Add_MouseUp({param($s,$e) Stop-ChassisVelocity})
$chassisRight.Add_MouseLeave({param($s,$e) Stop-ChassisVelocity})
$chassisRotateLeft.Add_MouseDown({param($s,$e) Start-ChassisVelocity 'rotateLeft'})
$chassisRotateLeft.Add_MouseUp({param($s,$e) Stop-ChassisVelocity})
$chassisRotateLeft.Add_MouseLeave({param($s,$e) Stop-ChassisVelocity})
$chassisRotateRight.Add_MouseDown({param($s,$e) Start-ChassisVelocity 'rotateRight'})
$chassisRotateRight.Add_MouseUp({param($s,$e) Stop-ChassisVelocity})
$chassisRotateRight.Add_MouseLeave({param($s,$e) Stop-ChassisVelocity})

function Start-ChassisCountDrive([int]$sign){
 if(!$script:chassisConnected -or $script:chassisDriveActive){return}
 $count=0
 if($chassisCount.Text.Trim() -notmatch '^\d+$' -or ![int]::TryParse($chassisCount.Text.Trim(),[ref]$count) -or $count -lt 1 -or $count -gt 5000){
  $chassisCount.BackColor='MistyRose'
  $chassisStatus.ForeColor='#B91C1C'
  $chassisStatus.Text='闭环计数需填写 1 ~ 5000 的整数'
  return
 }
 $chassisCount.BackColor='White'
 Stop-ChassisVelocity
 $target=$sign*$count
 $script:chassisDriveActive=$true
 $script:chassisDriveTargets=@($target,$target,$target,$target)
 Set-ChassisControlsEnabled $true
 $action=if($target -lt 0){'后退'}else{'前进'}
 $chassisStatus.ForeColor='#0F766E'
 $chassisStatus.Text="正在下发闭环$action · 目标 $count 计数"
 $chassisMotion.Text="运动反馈：闭环$action $count 计数"
 [void](Send-ChassisCommand "drive $target")
}

$chassisDriveForward.Add_Click({Start-ChassisCountDrive 1})
$chassisDriveBackward.Add_Click({Start-ChassisCountDrive -1})
$chassisCount.Add_TextChanged({$chassisCount.BackColor='White'})
$chassisSpeed.Add_SelectedIndexChanged({if($script:chassisVelocity){$script:chassisVelocity='';Stop-ChassisVelocity}})
$script:chassisTimer.Add_Tick({Update-Chassis})
$form.Add_Deactivate({Stop-ChassisVelocity})
$form.Add_FormClosing({
 param($sender,$e)
 $p=$script:chassisProc
 if($null -eq $p){return}
 try{if(!$p.HasExited){Send-ChassisCommand 'stop';$p.StandardInput.Close()}}catch{}
 if(!$p.WaitForExit(600)){try{$p.Kill()}catch{}}
 $script:chassisTimer.Stop()
 try{$p.Dispose()}catch{}
 $script:chassisProc=$null
})

Set-ChassisControlsEnabled $false
$chassisStop.Enabled=$false
