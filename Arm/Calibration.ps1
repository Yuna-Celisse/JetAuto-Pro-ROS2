$calPath=Join-Path $PSScriptRoot 'calibration.json'
$axisIds=1,2,3,4,5,7
function Read-Calibration {
 $list=@(Get-Content $calPath -Raw -Encoding UTF8|ConvertFrom-Json | ForEach-Object {$_})
 if($list.Count -ne 6){throw '标定文件缺少关节'}
 for($i=0;$i -lt 6;$i++){
  $r=$list[$i]
  if($r.id -ne $axisIds[$i] -or $null -eq $r.min -or $r.min -lt 0 -or $r.max -gt 1000 -or $r.min -ge $r.max){throw '标定数据错误'}
 }
 return $list
}
$script:cal=Read-Calibration
$script:snapshot=$null
function Convert-Measure($r,$v){
 if($null -eq $r.a -or $null -eq $r.b -or $r.a -eq $r.b){return $null}
 return $r.va+($v-$r.a)*($r.vb-$r.va)/($r.b-$r.a)
}
function Apply-Calibration {
 $order=4,3,2,1,5,0
 for($i=0;$i -lt 6;$i++){
  $r=$script:cal[$order[$i]]
  $zero=Convert-Measure $r 0
  if($null -ne $zero){$view.SetScale($i,$zero,((Convert-Measure $r 1)-$zero))}
 }
}
function Show-Calibration {
 Stop-Replay
 Reset-Panel
 $dlg=New-Object Windows.Forms.Form
 $dlg.Text='六轴标定   /   滑块仅控制模型'
 $dlg.Font=$form.Font;$dlg.ClientSize='990,481';$dlg.StartPosition='Manual'
 $area=[Windows.Forms.Screen]::FromControl($form).WorkingArea
 $dlg.Left=[Math]::Max($area.Left,[Math]::Min($form.Left+520,$area.Right-1010))
 $dlg.Top=[Math]::Max($area.Top,$form.Top+60)
 $dlg.FormBorderStyle='FixedDialog';$dlg.MaximizeBox=$false
 function Field($kind,$label,$x,$y,$width){
  $c=New-Object "Windows.Forms.$kind"
  $c.SetBounds($x,$y,$width,30);$c.Text=$label
  $dlg.Controls.Add($c);return $c
 }
 $values=if($null -ne $script:snapshot){$script:snapshot}else{652,391,212,437,491,535}
 $origin=if($null -ne $script:snapshot){"实测快照 $script:sampleTime"}else{'离线示例 · 请先回主窗口读取姿态'}
 $null=Field Label "$origin    /    角度相对模型零位，夹爪填写两指内距（毫米）。A、B 为两组实测数据。" 16 14 965
 $headers='舵机','模拟脉冲','数值','换算值','下限','上限','A 脉冲','A 实测','B 脉冲','B 实测'
 $xs=16,142,366,434,538,611,684,757,830,903
 for($n=0;$n -lt 10;$n++){$null=Field Label $headers[$n] $xs[$n] 52 72}
 $rows=@()
 for($i=0;$i -lt 6;$i++){
  $r=$script:cal[$i];$y=82+$i*47
  $null=Field Label $joint.Items[$i] 16 $y 124
  $bar=Field TrackBar '' 135 ($y-4) 224
  $bar.TickStyle='None';$bar.Minimum=0;$bar.Maximum=1000;$bar.Value=[int]$values[$i]
  $num=Field Label '' 366 $y 62
  $unit=Field Label '' 434 $y 101
  $row=@{bar=$bar;num=$num;unit=$unit}
  $n=4
  foreach($key in 'min','max','a','va','b','vb'){
   $row[$key]=Field TextBox ([string]$r.$key) $xs[$n] $y 65
   $n++
  }
  $rows+=$row
 }
 $info=Field Label '滑块不写入实机。右侧填写实测快照中的脉冲与量角器读数。未标定时显示“未测”。' 16 374 955
 $save=Field Button '保存并应用' 792 420 180
 $restore=Field Button '恢复快照' 16 420 128
 $tip=Field Label '软限位按脉冲填写，与舵机内部限位取交集。' 171 426 570
 $render={
  $raw=[double[]]@(foreach($row in $rows){$row.bar.Value})
  for($k=0;$k -lt 6;$k++){
   $rows[$k].num.Text=[string]$raw[$k]
   $m=Convert-Measure $script:cal[$k] $raw[$k]
   $rows[$k].unit.Text=if($null -eq $m){'未测'}elseif($k -eq 0){'{0:F1} mm' -f $m}else{'{0:F1}°' -f $m}
  }
  $xyz.Text=$view.Pose([ArmView]::ModelPose($raw))
  $sourceLabel.Text='标定模拟 · 不发送运动指令'
 }
 foreach($row in $rows){$row.bar.Add_ValueChanged($render)}
 $restore.Add_Click({for($k=0;$k -lt 6;$k++){$rows[$k].bar.Value=[int]$values[$k]}})
 $save.Add_Click({
  try{
   $next=@()
   for($k=0;$k -lt 6;$k++){
    $row=$rows[$k];$id=$axisIds[$k];$obj=[ordered]@{id=$id}
    foreach($key in 'min','max','a','va','b','vb'){
     $t=$row[$key].Text.Trim()
     if(!$t -and $key -notin 'min','max'){$obj[$key]=$null;continue}
     if($key -in 'va','vb'){
      if($t -notmatch '^[+-]?[0-9]+(\.[0-9]+)?$' -or [math]::Abs([double]$t) -gt 360 -or ($k -eq 0 -and [double]$t -lt 0)){throw '请检查角度或开度'}
      $obj[$key]=[double]$t
     }else{
      if($t -notmatch '^[0-9]{1,4}$' -or [int]$t -gt 1000){throw '脉冲应为 0 到 1000 的整数'}
      $obj[$key]=[int]$t
     }
    }
    if($obj.min -ge $obj.max){throw '下限应小于上限'}
    if(($null -eq $obj.a) -ne ($null -eq $obj.va) -or ($null -eq $obj.b) -ne ($null -eq $obj.vb)){throw '每个标定点需同时填写脉冲与实测值'}
    if($null -ne $obj.a -and $null -ne $obj.b -and ($obj.a -eq $obj.b -or $obj.va -eq $obj.vb)){throw 'A、B 不能相同'}
    $next+=[pscustomobject]$obj
   }
   $next|ConvertTo-Json|Set-Content -Encoding ascii "$calPath.tmp"
   [IO.File]::Replace("$calPath.tmp",$calPath,"$calPath.bak")
   $script:cal=Read-Calibration
   $view.ResetScale();Apply-Calibration
   $dlg.Close()
  }catch{$info.Text="ID $id · $($_.Exception.Message)";$info.ForeColor='DarkRed'}
 })
 & $render
 [void]$dlg.ShowDialog($form)
 $dlg.Dispose()
 Set-Sequence
 if($null -ne $script:snapshot){$xyz.Text=$view.Pose([ArmView]::ModelPose($script:snapshot));$sourceLabel.Text="实测快照 $script:sampleTime · 再次执行需重新预览"}
}

