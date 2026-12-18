$pointKeys=@('ready','open','hold','pickHigh','pickLow','leftHigh','leftLow','centerHigh','centerLow','rightHigh','rightLow')
$pointNames=@('准备位','张开 · 仅 ID 1','夹持 · 仅 ID 1','取物上方','取物低位','左仓上方','左仓低位','中仓上方','中仓低位','右仓上方','右仓低位')
$pathPoints="$PSScriptRoot\points.json"
function Encode-Plan($obj){
 [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes(($obj|ConvertTo-Json -Depth 10 -Compress)))
}
function Decode-Plan($value){
 [Text.Encoding]::UTF8.GetString([Convert]::FromBase64String($value))|ConvertFrom-Json
}
function Update-Points {
 $saved=Get-Content $pathPoints -Raw|ConvertFrom-Json
 $old=$teach.SelectedIndex
 $teach.Items.Clear()
 for($n=0;$n -lt $pointKeys.Count;$n++){
  $prefix=if($saved.($pointKeys[$n])){'已存'}else{'待采'}
  [void]$teach.Items.Add("$prefix  $($pointNames[$n])")
 }
 $next=0
 while($next -lt $pointKeys.Count -and $saved.($pointKeys[$next])){$next++}
 $count=0
 foreach($key in $pointKeys){if($saved.$key){$count++}}
 $progressLabel.Text="已采集 $count / 11 · 选择点位后点击采集"
 $teach.SelectedIndex=if($next -lt $pointKeys.Count){$next}else{[math]::Max(0,$old)}
}
function Save-Point($pulse){
 $k=$teach.SelectedIndex
 $key=$pointKeys[$k]
 $obj=Get-Content $pathPoints -Raw|ConvertFrom-Json
 $desc=if($k -in 1,2){"仅使用夹爪 ID 1 = $($pulse[0])"}else{"ID 1/2/3/4/5/7 = $($pulse -join ' ')"}
 if([Windows.Forms.MessageBox]::Show($form,"保存为「$($pointNames[$k])」？`n$desc`n如已有同名点位，将替换旧值。",'确认实测点位','YesNo','Question') -ne 'Yes'){return}
 if($k -in 1,2){
  $other=if($k -eq 1){'hold'}else{'open'}
  if($obj.$other -and [math]::Abs([int]$obj.$other[0]-[int]$pulse[0]) -lt 4){
   $status.Text='张开和夹持值过于接近，未保存。请核对夹爪开度。';return
  }
 }
 if($k -ge 3){
  $other=$pointKeys[$(if($k%2){$k+1}else{$k-1})]
  if($obj.$other){
   $different=$false
   foreach($axis in 1,2,3){if([math]::Abs([int]$obj.$other[$axis]-[int]$pulse[$axis]) -gt 3){$different=$true}}
   if(!$different){$status.Text='高低位俯仰关节几乎相同，未保存。请核对取放高度。';return}
  }
 }
 $obj|Add-Member -Force NoteProperty $key ([int[]]$pulse)
 $obj|ConvertTo-Json -Depth 5|Set-Content -Encoding ascii "$pathPoints.new"
 [IO.File]::Replace("$pathPoints.new",$pathPoints,"$pathPoints.bak")
 Update-Points
 $status.Text="已保存 $($pointNames[$k])，请重新预览。"
}
function Get-FactoryGap($raw){
 $end=(Get-Content "$PSScriptRoot\factory-map.json" -Raw|ConvertFrom-Json).factory_ready[0]
 $gap=0
 for($k=0;$k -lt 6;$k++){$gap=[math]::Max($gap,[int][math]::Abs($end[$k+1]-$raw[$k]))}
 return $gap
}
function Apply-Preset($s,$model){
 $script:planToken=''
 if($s -match '(?m)^PLAN ([A-Za-z0-9+/=]+)\r?$'){
  $encoded=$Matches[1]
  $cfg=Decode-Plan $encoded
  $planTolerance=if($cfg.PSObject.Properties['tolerance']){[int]$cfg.tolerance}elseif($cfg.name -eq 'pick'){30}else{3}
  $data="NOW $($model -join ' ')`nJetAuto`n"
  foreach($r in $cfg.frames){
   $data+= "$($r[0]) "+([ArmView]::ModelPose([double[]]$r[1..6]) -join ' ')+"`n"
  }
  Set-Sequence $data
  $script:planToken=$encoded
  $script:token='preset'
  $script:stamp=[datetime]::UtcNow
  $enable.Enabled=$true
  $run.Text="实机执行 · $($choice.Text) · $($cfg.frames.Count) 帧"
  $sourceLabel.Text='示教轨迹 · 从实测位置开始'
  $status.Text='已校验示教点和舵机限位。请核对整段路径，预览有效 60 秒。'
  if($cfg.name -eq 'factory_ready'){
   $gap=Get-FactoryGap $cfg.start
   $run.Text='直达原厂准备位'
   $sourceLabel.Text='原厂准备位 · 完整预览 · 方向与零位未标定'
   $status.Text="原厂终点最大差 $gap 脉冲 · 一次下发 $($cfg.frames[0][0]/1000) 秒 · 途中无法撤回。"
   $log.AppendText("`nFINAL     "+($cfg.factory[0][1..6] -join ' '))
  }elseif($cfg.name -eq 'pick'){
   if($cfg.frames.Count -eq 1){
    $run.Text='保持夹紧并继续抬起 · 1 帧'
    $sourceLabel.Text='原厂 pick 续接 · 低位已夹持 · 保持 ID1 当前值'
    $status.Text='检测到低位夹持姿态，本次不张爪也不增加夹紧力，仅将其余五轴抬到高位。请核对路径。'
   }else{
    $run.Text="执行原厂夹取 · $($cfg.frames.Count) 帧 · ±$planTolerance"
    $sourceLabel.Text='原厂 pick 动作库 · 舵机 ID 已映射 · 从当前位置开始'
    $status.Text="原厂移动帧允许 ±$planTolerance 脉冲误差，ID1 被物体挡住时继续抬起。首帧从当前位置前往取物高位，请核对路径。"
   }
  }
 }else{
  $play.Enabled=$seek.Enabled=$false
  $status.Text='动作校验未通过，目标不会下发。'
  if($s -match 'LOCK Missing: ([A-Za-z,]+)'){
   $keys=$Matches[1].Split(',')
   $labels=foreach($key in $keys){$pointNames[[array]::IndexOf($pointKeys,$key)]}
   $status.Text='待采集 · '+($labels -join '、')
  }
  if($s -match 'LOCK Start at pickHigh'){$status.Text='投放前请先完成夹取，停在夹持并抬起的位置。'}
  if($s -match 'LOCK Outside servo limits'){$status.Text='实测位置或示教目标越过舵机限位，需重新核对。'}
  $run.Text=if($choice.SelectedIndex -eq 1){'请检查夹取预览错误并重新连接'}else{'请先完成示教并核对路径'}
  if($choice.SelectedIndex -eq 0){$run.Text='原厂动作未启用'}
  if($s -match 'Already at factory reference'){$status.Text='已在原厂脉冲目标 ±3 内，无需移动。'}
 }
}





