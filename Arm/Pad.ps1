Add-Type -TypeDefinition @"
using System.Runtime.InteropServices;
public static class PadKeys {
 [DllImport("user32.dll")] static extern short GetAsyncKeyState(int key);
 public static bool Down(int key){return (GetAsyncKeyState(key)&0x8000)!=0;}
}
"@
$pad=New-Widget Button '启用 A / D 键控' 16 582 230 41
$reverse=New-Widget CheckBox '反转本关节方向' 260 585 225 36
$padMode=New-Widget ComboBox '' 16 532 147 32
$padMode.DropDownStyle='DropDownList'
$null=$padMode.Items.AddRange([object[]]@('按一次走一步','长按连续'))
$padMode.SelectedIndex=0
$padLabel=New-Widget Label '键控步长 / 脉冲' 178 535 142 28
$padSize=New-Widget TextBox '3' 324 532 92 30
$padSize.TextAlign='Center'
$padSize.MaxLength=8
function Show-PadIncrement {
 $n=Get-PadSize
 $padLabel.Text=if($padMode.SelectedIndex -eq 1){'每次增量 / 脉冲'}else{'点按步长 / 脉冲'}
 $padSize.BackColor=if($n){'White'}else{'MistyRose'}
 if(!$script:padActive){
  $pad.Text=if(!$n){'请输入 1 ~ 1000'}elseif($padMode.SelectedIndex -eq 1){"启用长按 · 每次 ±$n"}else{"启用点按 · 每次 ±$n"}
 }
}
$padMode.Add_SelectedIndexChanged({Show-PadIncrement})
$padSize.Add_TextChanged({Show-PadIncrement})
$pad.Visible=$false
function Get-PadSize {
 $v=0
 if($padSize.Text -match '^[0-9]+$' -and [int]::TryParse($padSize.Text,[ref]$v) -and $v -ge 1 -and $v -le 1000){return $v}
 return 0
}
function Queue-Tap([int]$keyCode){
 if(!$script:padActive -or !$script:once -or !$script:neutral -or $script:ending -or $PadTest){return}
 if($keyCode -notin 65,68,87){return}
 $script:tap=if($keyCode -eq 68){-1}else{1}
 $script:tapTime=[datetime]::UtcNow
 $script:neutral=$false
}
$flips=@($false,$false,$false,$false,$false,$false)
$pad.Visible=$reverse.Visible=$false
$script:padActive=$false
function Sync-Pad {
 $show=$choice.SelectedIndex -eq 5
 $pad.Visible=$reverse.Visible=$show
 $progressLabel.Visible=$hint.Visible=$false
 $padMode.Visible=$padLabel.Visible=$padSize.Visible=$show
 $reverse.Checked=$flips[$joint.SelectedIndex]
 Show-PadIncrement
}
function Close-Pad {
 if(!$script:padActive -or $script:ending){return}
 $script:ending=$true
 try{$proc.StandardInput.Close()}catch{}
 $status.Text='已停止续发，等候位置回读…'
}
function Update-Pad {
 while($script:reply -and $script:reply.IsCompleted){
  $line=$script:reply.Result
  if($null -eq $line){$script:reply=$null;break}
  $script:reply=$proc.StandardOutput.ReadLineAsync()
  if($line -match '^INITIAL (.+)$'){
   $script:rawPad=[double[]]($Matches[1] -split ' ')
   $log.Text="UART  /  $($joint.Text)    ·    A / D 方向相反，松键停止续发`n"
  }elseif($line -match '^PAD (\d+) (\d+) (\d+) (\d+)$'){
   $seq=$Matches[1];$x=[int]$Matches[2];$lo=$Matches[3];$hi=$Matches[4]
   if($script:ending){continue}
   $d=0
   if($PadTest){
    if([int]$seq -ge 6){Close-Pad;continue}
   }else{
    if(!$form.ContainsFocus -or [PadKeys]::Down(27)){Close-Pad;continue}
    $w=([PadKeys]::Down(65) -or [PadKeys]::Down(87));$dk=[PadKeys]::Down(68)
    if($script:once){
     if($script:tap -and ([datetime]::UtcNow-$script:tapTime).TotalMilliseconds -lt 200 -and !($w -and $dk) -and [int][Windows.Forms.Control]::ModifierKeys -eq 0){
      $d=$script:tap*$script:sign
     }
     $script:tap=0
     $script:neutral=(!$w -and !$dk -and !$d)
    }else{
    if(!$w -and !$dk){$script:neutral=$true}
    if(($w -and $dk) -or [int][Windows.Forms.Control]::ModifierKeys -ne 0){$script:neutral=$false}
    if($script:neutral){$d=([int]$w-[int]$dk)*$script:sign}
    }
   }
   $blocked=$d -and (($x+$d*$script:stride) -lt [int]$lo -or ($x+$d*$script:stride) -gt [int]$hi)
   if($blocked){$d=0}
   try{$proc.StandardInput.WriteLine("$seq $d");$proc.StandardInput.Flush()}catch{Close-Pad;return}
   $script:rawPad[$joint.SelectedIndex]=$x
   $view.ShowActual([ArmView]::ModelPose($script:rawPad))
   $xyz.Text=$view.CoordinatesText().Replace('Grip','ID1')
   $sourceLabel.Text='键控反馈 · 仅所选关节更新，其余为启动时快照'
   $readout.Text="$($joint.Text)   ·   回读 $x   ·   限位 $lo ~ $hi   ·   A $($script:sign*$script:stride) / D $(-$script:sign*$script:stride) 脉冲"
   $status.Text=if($blocked){'该步会越过限位，未发送。请退出调整步长或反向。'}elseif($script:once -and $d){"单次目标 $($x+$d*$script:stride) · 请等回读后再按"}elseif(!$script:neutral){'请松开 A、W 和 D 后再按键'}elseif($script:once){'点按 A / D 走一步，长按不重复，Esc 退出'}elseif($d -eq 0){'键控就绪 · 长按 A / D，松开停发，Esc 退出'}else{'正在点动 · 松开按键停止续发，Esc 退出'}
  }else{$script:report+=$line+"`n"}
 }
 if(!$proc.HasExited -or $script:reply){return}
 $finished=$script:report+$errTask.Result
 if($script:usingRos -and $proc.ExitCode -eq 86 -and $finished -match 'ROS_UNAVAILABLE'){
  $script:rosUnavailable=$true
  $proc.Dispose()
  Start-PanelRequest pad -Direct
  return
 }
 $timer.Stop();$timer.Interval=150
 $script:padActive=$false
 Show-PadIncrement
 $reverse.Enabled=$padMode.Enabled=$padSize.Enabled=$true
 $log.Text=$script:report+$errTask.Result
 foreach($c in $inputs){$c.Enabled=$true}
 $play.Enabled=$seek.Enabled=$true
 Reset-Panel
 $stop.Text='取消后续帧（非急停）'
 $status.Text='键控已退出，未确认最终位置，请重新回读。'
 if($proc.ExitCode -eq 0 -and $script:report -match '(?m)^READBACK ([0-9 ]+)'){
  $script:snapshot=[double[]]($Matches[1] -split ' ')
  $script:sampleTime=Get-Date -Format HH:mm:ss
  $view.ShowActual([ArmView]::ModelPose($script:snapshot))
  $xyz.Text=$view.CoordinatesText().Replace('Grip','ID1')
  $readout.Text="实测 $script:sampleTime   ID 1 / 2 / 3 / 4 / 5 / 7    "+($script:snapshot -join '  ')
  $status.Text='键控已退出，已更新六路位置。'
  $sourceLabel.Text='UART 实测快照'
 }
 if($log.Text -match 'Tracking error id=(\d+) target=(\d+) actual=(\d+)'){
  $id=[int]$Matches[1];$target=[int]$Matches[2];$actual=[int]$Matches[3]
  $last=$actual
  if($log.Text -match "STOP_POS $id ([0-9]+)"){$last=[int]$Matches[1]}
  $script:rawPad[$joint.SelectedIndex]=$last
  $view.ShowActual([ArmView]::ModelPose($script:rawPad))
  $xyz.Text=$view.CoordinatesText().Replace('Grip','ID1')
  $sourceLabel.Text='偏差停发 · 仅更新当前关节，其他关节为旧快照'
  $status.Text="ID $id 目标 $target，首次回读 $actual，差 $([math]::Abs($target-$actual)) 脉冲。已停发，未卸力。"
  $readout.Text="ID $id 最后回读 $last · 请检查夹持、机械干涉"
  $play.Enabled=$seek.Enabled=$false
 }
 $proc.Dispose()
}
$choice.Add_SelectedIndexChanged({Sync-Pad})
$joint.Add_SelectedIndexChanged({Sync-Pad})
$reverse.Add_CheckedChanged({$flips[$joint.SelectedIndex]=$reverse.Checked})
$pad.Add_Click({
 if($script:padActive){Close-Pad;return}
 if($timer.Enabled -or $choice.SelectedIndex -ne 5){return}
 $script:stride=Get-PadSize
 if(!$script:stride){$status.Text='键控步长需填写 1 ~ 1000 的整数，实际目标受关节限位约束。';return}
 $script:once=$padMode.SelectedIndex -eq 0
 $dir=if($reverse.Checked){'A 减少，D 增加'}else{'A 增加，D 减少'}
 if([Windows.Forms.MessageBox]::Show($form,"实机 $($joint.Text) · $dir，模式 $($padMode.Text)，每步 $script:stride 脉冲，$(Get-JogSpeed) 脉冲/s。`n请确认已清场、可随时断电。按 Esc 退出，松键不撤回已发指令。",'启用键控','OKCancel','Warning','Button2') -eq 'OK'){Start-PanelRequest pad}
})
$form.Add_Deactivate({Close-Pad})
Sync-Pad
$form.KeyPreview=$true
$form.Add_KeyDown({
 param($sender,$evt)
 if($script:padActive -and $evt.KeyValue -in 65,68,87){
  $evt.SuppressKeyPress=$true
  if(!$evt.Modifiers){Queue-Tap $evt.KeyValue}
 }
 if($script:padActive -and $evt.KeyCode -eq [Windows.Forms.Keys]::Escape){
  $evt.SuppressKeyPress=$true
  Close-Pad
 }
})








