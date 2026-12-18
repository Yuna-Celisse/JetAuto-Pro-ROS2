Add-Type -AssemblyName WindowsFormsIntegration,PresentationCore,PresentationFramework,WindowsBase
$refs=@([Windows.Controls.Grid],[Windows.Media.Media3D.Point3D],[Windows.Point],[System.ComponentModel.TypeConverter],[object],[System.Linq.Enumerable]) | ForEach-Object {$_.Assembly.Location}
Add-Type -Path "$PSScriptRoot\View.cs" -ReferencedAssemblies ($refs+@("System.Xaml.dll"))
$form.ClientSize='1220,640'
$form.StartPosition='CenterScreen'
$form.AutoScroll=$true
foreach($c in $form.Controls){$c.Left+=510}
$title.Width=315;$title.Text='JET AUTO   /   机器人控制台'
$view=New-Object ArmView "$PSScriptRoot\meshes"
$element=New-Object System.Windows.Forms.Integration.ElementHost
$element.Child=$view
$element.SetBounds(16,62,500,350)
$form.Controls.Add($element)
$heading=New-Widget Label '3D   /   模型预览' 16 21 203 32
$heading.Font=New-Object Drawing.Font('Microsoft YaHei UI',13,[Drawing.FontStyle]::Bold)
$homeView=New-Widget Button '复位' 270 17 76 33
$sideView=New-Widget Button '侧视' 354 17 76 33
$topView=New-Widget Button '俯视' 438 17 78 33
$homeView.Add_Click({$view.Camera(0)})
$sideView.Add_Click({$view.Camera(1)})
$topView.Add_Click({$view.Camera(2)})
$xyz=New-Widget Label '' 16 412 500 33
$xyz.BackColor='#10253B';$xyz.ForeColor='#78E5CF';$xyz.TextAlign='MiddleCenter'
$xyz.Font=New-Object Drawing.Font('Consolas',11)
$play=New-Widget Button '模拟播放' 16 459 100 38
$play.BackColor='#B3F0E4'
$seek=New-Widget TrackBar '' 122 460 298 40
$seek.TickStyle='None'
$clockLabel=New-Widget Label '' 420 467 100 30
$sourceLabel=New-Widget Label '' 16 506 500 28
$hint=New-Widget Label '拖动旋转  ·  滚轮缩放  ·  网格 50 mm  ·  夹爪开度为示意' 16 536 505 30
$sourceLabel.Visible=$false
$hint.Visible=$false
$cache=Get-Content "$PSScriptRoot\actions.txt"
$anim=New-Object Windows.Forms.Timer
$anim.Interval=30
$script:syncPlayback=$false
function Stop-Replay {
 $anim.Stop()
 if($view.IsPlaying){$view.Pause()}
 $play.Text='模拟播放'
}
function Update-PlaybackReadout {
 $xyz.Text=if($choice.SelectedIndex -eq 5){$view.CoordinatesText().Replace('Grip','ID1')}else{$view.CoordinatesText()}
 if($choice.SelectedIndex -eq 5){
  $sourceLabel.Text="单步模拟 · $($joint.Text) · 方向和零位待校准"
 }elseif($sourceLabel.Text -like "UART*"){
  $sourceLabel.Text="模拟轨迹 · 从实测姿态开始，动作库仅仿真"
 }
 $clockLabel.Text=('{0:F1}/{1:F1}s' -f ($seek.Value/1000),($seek.Maximum/1000))
}
function Sync-PlaybackPosition {
 $next=[int][Math]::Max(0,[Math]::Min([double]$seek.Maximum,[Math]::Round($view.PositionMs)))
 if($next -ne $seek.Value){
  $script:syncPlayback=$true
  try{$seek.Value=$next}finally{$script:syncPlayback=$false}
 }
 Update-PlaybackReadout
}
function Show-Frame {
 $view.Seek([double]$seek.Value)
 Update-PlaybackReadout
}
function Set-Sequence([string]$data=''){
 Stop-Replay
 $play.Enabled=$seek.Enabled=($choice.SelectedIndex -ne 5 -or (Get-JogDelta) -ne 0)
 if(!$play.Enabled){
  $sourceLabel.Text='幅度无效，模拟和执行已暂停'
  $log.Text='单步幅度为相对位移，正数增加脉冲，负数减少脉冲。'
  return
 }
 $script:initial=[double[]]@(875,700,15,215,500,500)
 $label='原厂参考 · 仅模拟，未套用示教点'
 $previousPose=$script:initial
 if($data -match '(?m)^NOW\s+([\d ]+)'){
  $script:initial=[double[]]($Matches[1].Trim() -split '\s+')
  $label='实机回读起点 · 后续为模拟轨迹'
 }elseif($data -match '(?m)^JetAuto'){
  $label=if($choice.SelectedIndex -eq 1){'原厂 pick 动作库 · 从当前位置模拟'}else{'实机动作库 · 从准备位模拟'}
 }
 $script:frames=New-Object Collections.ArrayList
 if($choice.SelectedIndex -eq 5){
  if(!$data){$script:initial=[double[]]@(652,391,212,437,491,535)}
  $r=[double[]](@((Get-JogMs))+$script:initial)
  $r[1+$joint.SelectedIndex]+=(Get-JogDelta)
  [void]$script:frames.Add($r)
 }else{
  if($data -match '(?m)^JetAuto'){$lines=$data -split '\n'}
  elseif($choice.SelectedIndex -eq 6){
   $ready=(Get-Content $pathPoints -Raw|ConvertFrom-Json).ready
   $script:initial=[ArmView]::ModelPose([double[]]$ready)
   $label='示教准备位 · 保存的目标'
   $lines=@('2000 '+($script:initial -join ' '))
  }
  else{$lines=($cache -join "`n" -split 'JetAuto')[$choice.SelectedIndex+1] -split '\n'}
  foreach($line in $lines){
   if($line -match '^\s*\d+(\s+\d+){6}\s*$'){

  $r=[double[]]($line.Trim() -split '\s+')
    if(!$data){
     $gap=0
     for($j=0;$j -lt 6;$j++){$gap=[Math]::Max([double]$gap,[Math]::Abs($r[$j+1]-$previousPose[$j]))}
     $r[0]=if($gap){[Math]::Max(200.0,[Math]::Ceiling(1000.0*$gap/(Get-JogSpeed)))}else{$r[0]/2}
     $previousPose=$r[1..6]
    }
    [void]$script:frames.Add($r)
   }
  }
 }
 if(!$script:frames.Count){Set-Sequence;return}
 $seek.Value=0;$length=0
 foreach($r in $script:frames){$length+=$r[0]}
 $seek.Maximum=[int]$length;$seek.LargeChange=250
 # The view owns the timeline in model order. PowerShell never interpolates
 # or writes WPF transforms while the playback clock is running.
 $startModel=if($choice.SelectedIndex -eq 5){[ArmView]::ModelPose($script:initial)}else{[double[]]$script:initial}
 $planRows=@(
  foreach($r in $script:frames){
   $p=[double[]]$r[1..6]
   if($choice.SelectedIndex -eq 5){$p=[ArmView]::ModelPose($p)}
   $row=[double[]]::new(7);$row[0]=$r[0]
   [Array]::Copy($p,0,$row,1,6)
   ,$row
  }
 )
 $view.LoadPlan([double[]]$startModel,[double[][]]$planRows)
 $sourceLabel.Text="$label   /   $($script:frames.Count) 帧"
 if(!$data){
  $log.Text="OFFLINE    /    $($choice.Text)    ·    模拟目标`n`n   ms    ID1  ID2  ID3  ID4  ID5 ID10`n"
  if($choice.SelectedIndex -eq 0){$log.Text="原厂终点 · 实机 ID 1 / 2 / 3 / 4 / 5 / 7`nFINAL     500 215 15 700 875 500";$sourceLabel.Text="原厂终点示意 · 连接后可预览完整轨迹"}
  if($choice.SelectedIndex -eq 6){$log.Text="示教准备位 · ID 1/2/3/4/5/7`n"+($ready -join ' ')}
  if($choice.SelectedIndex -eq 5){$log.Text=$log.Text.Replace("ID10","ID 7");$sourceLabel.Text="离线单步示意"}
  if($choice.SelectedIndex -notin 0,6){foreach($r in $script:frames){$log.AppendText(('{0,5}  {1,5}{2,5}{3,5}{4,5}{5,5}{6,5}' -f [object[]]$r)+"`n")}}
 }
 Show-Frame
}
$play.Add_Click({
 if($view.IsPlaying){Stop-Replay;Sync-PlaybackPosition;return}
 if($seek.Value -eq $seek.Maximum){Show-Frame;$seek.Value=0}
 $view.Play();$anim.Start();$play.Text='暂停'
})
$seek.Add_Scroll({if(!$script:syncPlayback){Stop-Replay;Show-Frame}})
$anim.Add_Tick({
 Sync-PlaybackPosition
 if(!$view.IsPlaying -or $seek.Value -ge $seek.Maximum){Stop-Replay;Sync-PlaybackPosition}
})
foreach($c in @($choice,$speed,$joint)){$c.Add_SelectedIndexChanged({Set-Sequence})}
$step.Add_TextChanged({Set-Sequence})
Set-Sequence
$choice.SelectedIndex=0













