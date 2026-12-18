Add-Type -AssemblyName System.Drawing

$cameraCSharp=@'
using System;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.IO;
using System.Net.Sockets;
using System.Threading;
using System.Windows.Forms;

public sealed class CameraStreamStats
{
    public bool Connected;
    public double Fps;
    public double Kbps;
    public long TotalFrames;
    public long TotalBytes;
    public string Error;

    public CameraStreamStats(
        bool connected, double fps, double kbps,
        long totalFrames, long totalBytes, string error)
    {
        Connected = connected;
        Fps = fps;
        Kbps = kbps;
        TotalFrames = totalFrames;
        TotalBytes = totalBytes;
        Error = error ?? "";
    }
}

public sealed class CameraStreamClient : IDisposable
{
    private readonly string name;
    private readonly string host;
    private readonly int port;
    private readonly object sync = new object();
    private Thread worker;
    private TcpClient client;
    private volatile bool stopping;
    private Bitmap latestFrame;
    private bool connected;
    private double fps;
    private double kbps;
    private long totalFrames;
    private long totalBytes;
    private long windowFrames;
    private long windowBytes;
    private long windowStartedTicks;
    private string lastError = "";

    public CameraStreamClient(string name, string host, int port)
    {
        this.name = name;
        this.host = host;
        this.port = port;
    }

    public void Start()
    {
        lock (sync)
        {
            if (worker != null)
                return;
            stopping = false;
            windowStartedTicks = Stopwatch.GetTimestamp();
            worker = new Thread(Run);
            worker.IsBackground = true;
            worker.Name = "CameraStream-" + name;
            worker.Start();
        }
    }

    private void Run()
    {
        while (!stopping)
        {
            TcpClient tcp = null;
            try
            {
                tcp = new TcpClient();
                lock (sync)
                {
                    client = tcp;
                }
                IAsyncResult pending = tcp.BeginConnect(host, port, null, null);
                if (!pending.AsyncWaitHandle.WaitOne(700))
                    throw new TimeoutException("SSH 隧道连接超时");
                tcp.EndConnect(pending);
                tcp.NoDelay = true;
                tcp.ReceiveTimeout = 1500;

                using (NetworkStream stream = tcp.GetStream())
                {
                    lock (sync)
                    {
                        connected = true;
                        lastError = "";
                        windowFrames = 0;
                        windowBytes = 0;
                        windowStartedTicks = Stopwatch.GetTimestamp();
                    }

                    byte[] header = new byte[4];
                    byte[] payload = new byte[131072];
                    while (!stopping)
                    {
                        if (!ReadExact(stream, header, 4))
                            break;
                        int length = (header[0] << 24)
                            | (header[1] << 16)
                            | (header[2] << 8)
                            | header[3];
                        if (length <= 0 || length > 2097152)
                            throw new InvalidDataException("JPEG 帧长度无效");
                        if (payload.Length < length)
                            payload = new byte[length];
                        if (!ReadExact(stream, payload, length))
                            break;

                        Bitmap bitmap = DecodeJpeg(payload, length);
                        Bitmap previous = null;
                        lock (sync)
                        {
                            previous = latestFrame;
                            latestFrame = bitmap;
                            totalFrames++;
                            totalBytes += length + 4;
                            windowFrames++;
                            windowBytes += length + 4;
                            long now = Stopwatch.GetTimestamp();
                            double elapsed = (now - windowStartedTicks)
                                / (double)Stopwatch.Frequency;
                            if (elapsed >= 0.5)
                            {
                                fps = windowFrames / elapsed;
                                kbps = windowBytes / elapsed / 1024.0;
                                windowFrames = 0;
                                windowBytes = 0;
                                windowStartedTicks = now;
                            }
                        }
                        if (previous != null)
                            previous.Dispose();
                    }
                }
            }
            catch (Exception exception)
            {
                if (!stopping)
                {
                    lock (sync)
                    {
                        connected = false;
                        fps = 0.0;
                        kbps = 0.0;
                        lastError = exception.Message;
                    }
                }
            }
            finally
            {
                lock (sync)
                {
                    connected = false;
                    fps = 0.0;
                    kbps = 0.0;
                    if (client == tcp)
                        client = null;
                }
                try
                {
                    if (tcp != null)
                        tcp.Close();
                }
                catch
                {
                }
            }
            if (!stopping)
                Thread.Sleep(350);
        }
    }

    private bool ReadExact(NetworkStream stream, byte[] buffer, int count)
    {
        int offset = 0;
        while (offset < count)
        {
            if (stopping)
                return false;
            int read = stream.Read(buffer, offset, count - offset);
            if (read <= 0)
                return false;
            offset += read;
        }
        return true;
    }

    private static Bitmap DecodeJpeg(byte[] data, int length)
    {
        using (MemoryStream stream = new MemoryStream(data, 0, length, false))
        using (Image image = Image.FromStream(stream, true, true))
        {
            return new Bitmap(image);
        }
    }

    public bool TryTakeLatestFrame(out Bitmap frame)
    {
        lock (sync)
        {
            frame = latestFrame;
            latestFrame = null;
        }
        return frame != null;
    }

    public CameraStreamStats GetStats()
    {
        lock (sync)
        {
            return new CameraStreamStats(
                connected, fps, kbps, totalFrames, totalBytes, lastError);
        }
    }

    public void Stop()
    {
        Thread thread;
        lock (sync)
        {
            if (stopping && worker == null)
                return;
            stopping = true;
            if (client != null)
            {
                try
                {
                    client.Close();
                }
                catch
                {
                }
            }
            thread = worker;
        }
        if (thread != null && thread != Thread.CurrentThread)
            thread.Join(1500);
        lock (sync)
        {
            if (worker == thread)
                worker = null;
            if (latestFrame != null)
            {
                latestFrame.Dispose();
                latestFrame = null;
            }
            connected = false;
            fps = 0.0;
            kbps = 0.0;
        }
    }

    public void Dispose()
    {
        Stop();
    }
}

public sealed class CameraView : Control
{
    private readonly object sync = new object();
    private Bitmap frame;
    private string message = "";
    private string overlay = "";

    public CameraView()
    {
        SetStyle(
            ControlStyles.UserPaint
            | ControlStyles.AllPaintingInWmPaint
            | ControlStyles.OptimizedDoubleBuffer
            | ControlStyles.ResizeRedraw,
            true);
        BackColor = Color.FromArgb(8, 19, 33);
        Font = new Font("Microsoft YaHei UI", 10.0f);
    }

    public void SetFrame(Bitmap bitmap)
    {
        Bitmap previous;
        lock (sync)
        {
            previous = frame;
            frame = bitmap;
        }
        if (previous != null)
            previous.Dispose();
        Invalidate();
    }

    public void SetMessage(string text)
    {
        string next = text ?? "";
        lock (sync)
        {
            if (message == next)
                return;
            message = next;
        }
        Invalidate();
    }

    public void SetOverlay(string text)
    {
        string next = text ?? "";
        lock (sync)
        {
            if (overlay == next)
                return;
            overlay = next;
        }
        Invalidate();
    }

    protected override void OnPaint(PaintEventArgs args)
    {
        base.OnPaint(args);
        Graphics graphics = args.Graphics;
        graphics.Clear(BackColor);

        Bitmap current;
        string currentMessage;
        string currentOverlay;
        lock (sync)
        {
            current = frame;
            currentMessage = message;
            currentOverlay = overlay;
        }

        if (current != null)
        {
            float scale = Math.Min(
                ClientSize.Width / (float)current.Width,
                ClientSize.Height / (float)current.Height);
            float width = current.Width * scale;
            float height = current.Height * scale;
            float x = (ClientSize.Width - width) * 0.5f;
            float y = (ClientSize.Height - height) * 0.5f;
            graphics.InterpolationMode = InterpolationMode.NearestNeighbor;
            graphics.PixelOffsetMode = PixelOffsetMode.Half;
            graphics.DrawImage(
                current, new RectangleF(x, y, width, height));

            if (!String.IsNullOrEmpty(currentOverlay))
            {
                Size textSize = TextRenderer.MeasureText(
                    currentOverlay, Font);
                Rectangle pill = new Rectangle(
                    10,
                    ClientSize.Height - textSize.Height - 18,
                    textSize.Width + 16,
                    textSize.Height + 8);
                using (SolidBrush background = new SolidBrush(
                    Color.FromArgb(190, 8, 19, 33)))
                {
                    graphics.FillRectangle(background, pill);
                }
                TextRenderer.DrawText(
                    graphics, currentOverlay, Font, pill,
                    Color.FromArgb(226, 232, 240),
                    TextFormatFlags.VerticalCenter
                    | TextFormatFlags.HorizontalCenter);
            }
        }
        else if (!String.IsNullOrEmpty(currentMessage))
        {
            TextRenderer.DrawText(
                graphics, currentMessage, Font, ClientRectangle,
                Color.FromArgb(148, 163, 184),
                TextFormatFlags.HorizontalCenter
                | TextFormatFlags.VerticalCenter
                | TextFormatFlags.WordBreak);
        }
    }

    protected override void Dispose(bool disposing)
    {
        if (disposing)
        {
            Bitmap previous;
            lock (sync)
            {
                previous = frame;
                frame = null;
            }
            if (previous != null)
                previous.Dispose();
        }
        base.Dispose(disposing);
    }
}
'@

if(-not ('CameraStreamClient' -as [type])){
 $cameraRefs=@(
  [Windows.Forms.Control],
  [Drawing.Bitmap],
  [System.ComponentModel.Component],
  [System.Diagnostics.Stopwatch]
 ) | ForEach-Object {$_.Assembly.Location} | Select-Object -Unique
 Add-Type -TypeDefinition $cameraCSharp -ReferencedAssemblies $cameraRefs
}

$form.ClientSize='1702,858'
$cameraBox=New-Object Windows.Forms.GroupBox
$cameraBox.Text='双摄像头实时画面 · SSH / JPEG 低带宽'
$cameraBox.SetBounds(1230,16,456,810)
$cameraBox.BackColor='#F8FAFC'
$form.Controls.Add($cameraBox)

$cameraToggle=New-Object Windows.Forms.Button
$cameraToggle.Text='暂停双路预览'
$cameraToggle.SetBounds(14,24,108,32)
$cameraToggle.BackColor='#FDE68A'
$cameraToggle.FlatStyle='Flat'
$cameraBox.Controls.Add($cameraToggle)

$cameraHeaderStatus=New-Object Windows.Forms.Label
$cameraHeaderStatus.Text='等待启动'
$cameraHeaderStatus.SetBounds(132,22,310,36)
$cameraHeaderStatus.TextAlign='MiddleLeft'
$cameraHeaderStatus.ForeColor='#475569'
$cameraBox.Controls.Add($cameraHeaderStatus)

$cameraDepthTitle=New-Object Windows.Forms.Label
$cameraDepthTitle.Text='深度相机彩色视角  /  video0'
$cameraDepthTitle.SetBounds(14,58,426,22)
$cameraDepthTitle.Font=New-Object Drawing.Font('Microsoft YaHei UI',9,[Drawing.FontStyle]::Bold)
$cameraDepthTitle.ForeColor='#334155'
$cameraBox.Controls.Add($cameraDepthTitle)

$cameraDepthView=New-Object CameraView
$cameraDepthView.SetBounds(15,82,424,318)
$cameraDepthView.SetMessage('正在连接深度相机…')
$cameraBox.Controls.Add($cameraDepthView)

$cameraGripperTitle=New-Object Windows.Forms.Label
$cameraGripperTitle.Text='夹爪相机视角  /  video1'
$cameraGripperTitle.SetBounds(14,410,426,22)
$cameraGripperTitle.Font=New-Object Drawing.Font('Microsoft YaHei UI',9,[Drawing.FontStyle]::Bold)
$cameraGripperTitle.ForeColor='#334155'
$cameraBox.Controls.Add($cameraGripperTitle)

$cameraGripperView=New-Object CameraView
$cameraGripperView.SetBounds(15,434,424,318)
$cameraGripperView.SetMessage('正在连接夹爪相机…')
$cameraBox.Controls.Add($cameraGripperView)

$cameraFooter=New-Object Windows.Forms.Label
$cameraFooter.Text="深度 -- fps / -- KB/s    夹爪 -- fps / -- KB/s`n合计 -- KB/s · SSH 隧道内 MJPEG"
$cameraFooter.SetBounds(14,760,428,44)
$cameraFooter.Font=New-Object Drawing.Font('Microsoft YaHei UI',8.5)
$cameraFooter.ForeColor='#64748B'
$cameraFooter.TextAlign='MiddleLeft'
$cameraBox.Controls.Add($cameraFooter)

$script:cameraRunning=$false
$script:cameraTunnel=$null
$script:cameraTunnelOutput=$null
$script:cameraTunnelError=$null
$script:cameraLocalDepth=0
$script:cameraLocalGripper=0
$script:cameraDepthClient=$null
$script:cameraGripperClient=$null
$script:cameraStatsTick=0
$script:cameraTimer=New-Object Windows.Forms.Timer
$script:cameraTimer.Interval=50

function Get-FreeLoopbackPort {
 $probe=New-Object Net.Sockets.TcpListener([Net.IPAddress]::Loopback,0)
 $probe.Start()
 try{return [int]$probe.LocalEndpoint.Port}
 finally{$probe.Stop()}
}

function Stop-CameraTunnel {
 $p=$script:cameraTunnel
 $script:cameraTunnel=$null
 if($null -eq $p){return}
 try{if(!$p.HasExited){$p.Kill();[void]$p.WaitForExit(800)}}catch{}
 try{$p.Dispose()}catch{}
}

function Start-CameraTunnel {
 Stop-CameraTunnel
 $depthForward='127.0.0.1:{0}:127.0.0.1:8775' -f $script:cameraLocalDepth
 $gripperForward='127.0.0.1:{0}:127.0.0.1:8776' -f $script:cameraLocalGripper
 $arguments=@(
  '-N','-T',
  '-o','ExitOnForwardFailure=yes',
  '-o','ServerAliveInterval=5',
  '-o','ServerAliveCountMax=3',
  '-o','BatchMode=yes',
  '-o','ProxyCommand=none',
  '-o','ProxyJump=none',
  '-o','ConnectTimeout=5',
  '-o','HostName=192.168.1.122',
  '-o','HostKeyAlias=192.168.1.120',
  '-o','StrictHostKeyChecking=yes',
  '-L',$depthForward,
  '-L',$gripperForward,
  'jetson'
 )
 $p=New-Object Diagnostics.Process
 $p.StartInfo.FileName='ssh.exe'
 $p.StartInfo.Arguments=($arguments -join ' ')
 $p.StartInfo.UseShellExecute=$false
 $p.StartInfo.CreateNoWindow=$true
 $p.StartInfo.RedirectStandardOutput=$true
 $p.StartInfo.RedirectStandardError=$true
 $null=$p.Start()
 $script:cameraTunnel=$p
 $script:cameraTunnelOutput=$p.StandardOutput.ReadToEndAsync()
 $script:cameraTunnelError=$p.StandardError.ReadToEndAsync()
}

function Update-CameraClient(
 [CameraStreamClient]$client,
 [CameraView]$view,
 [int]$tick){
 $frame=$null
 if($client.TryTakeLatestFrame([ref]$frame)){
  $view.SetFrame($frame)
 }
 $stats=$client.GetStats()
 if($stats.Connected){
  $view.SetOverlay('')
 }elseif($tick -ge 5){
  $detail=if($stats.Error){" · $($stats.Error)"}else{''}
  $view.SetOverlay("画面中断，正在重连$detail")
 }
 return $stats
}

function Update-CameraPreview {
 if(!$script:cameraRunning){return}
 if($null -eq $script:cameraTunnel -or $script:cameraTunnel.HasExited){
  $detail=''
  try{
   if($script:cameraTunnelError -and $script:cameraTunnelError.IsCompleted){
    $detail=$script:cameraTunnelError.Result.Trim()
   }
  }catch{}
  Stop-CameraTunnel
  try{Start-CameraTunnel}catch{
   $detail=$_.Exception.Message
   $script:cameraTunnel=$null
  }
  $cameraHeaderStatus.Text=if($detail){"SSH 隧道重连中：$detail"}else{'SSH 隧道重连中…'}
  $cameraHeaderStatus.ForeColor='#B45309'
 }

 $depthStats=Update-CameraClient $script:cameraDepthClient $cameraDepthView $script:cameraStatsTick
 $gripperStats=Update-CameraClient $script:cameraGripperClient $cameraGripperView $script:cameraStatsTick
 $script:cameraStatsTick++
 if($script:cameraStatsTick -lt 5){return}
 $script:cameraStatsTick=0

 $connected=[int]$depthStats.Connected+[int]$gripperStats.Connected
 if($connected -eq 2){
  $cameraHeaderStatus.Text='双路在线 · 320×240 @ 15 fps'
  $cameraHeaderStatus.ForeColor='#0F766E'
 }elseif($connected -eq 1){
  $missing=if($depthStats.Connected){'夹爪相机'}else{'深度相机'}
  $cameraHeaderStatus.Text="$missing 连接中…"
  $cameraHeaderStatus.ForeColor='#B45309'
 }else{
  $cameraHeaderStatus.Text='正在建立 SSH 隧道并等待画面…'
  $cameraHeaderStatus.ForeColor='#B45309'
 }

 $totalKib=$depthStats.Kbps+$gripperStats.Kbps
 $totalMbps=$totalKib*1024.0*8.0/1000000.0
 $cameraFooter.Text=(
  "深度 {0:F1} fps / {1:F0} KB/s    夹爪 {2:F1} fps / {3:F0} KB/s`n实测合计 {4:F0} KB/s ≈ {5:F2} Mbps · SSH 隧道内 JPEG" -f `
   $depthStats.Fps,$depthStats.Kbps,$gripperStats.Fps,$gripperStats.Kbps,$totalKib,$totalMbps
 )
}

function Start-CameraPreview {
 if($script:cameraRunning){return}
 $script:cameraRunning=$true
 $script:cameraStatsTick=0
 $script:cameraLocalDepth=Get-FreeLoopbackPort
 $script:cameraLocalGripper=Get-FreeLoopbackPort
 $cameraDepthView.SetOverlay('')
 $cameraGripperView.SetOverlay('')
 $cameraHeaderStatus.Text='正在建立 SSH 隧道…'
 $cameraHeaderStatus.ForeColor='#B45309'
 try{
  Start-CameraTunnel
  $script:cameraDepthClient=New-Object CameraStreamClient('深度相机','127.0.0.1',$script:cameraLocalDepth)
  $script:cameraGripperClient=New-Object CameraStreamClient('夹爪相机','127.0.0.1',$script:cameraLocalGripper)
  $script:cameraDepthClient.Start()
  $script:cameraGripperClient.Start()
 }catch{
  $cameraHeaderStatus.Text="无法启动预览：$($_.Exception.Message)"
  $cameraHeaderStatus.ForeColor='#B91C1C'
  $script:cameraRunning=$false
  return
 }
 $cameraToggle.Text='暂停双路预览'
 $cameraToggle.BackColor='#FDE68A'
 $script:cameraTimer.Start()
}

function Stop-CameraPreview([bool]$UpdateView=$true){
 $script:cameraRunning=$false
 $script:cameraTimer.Stop()
 if($null -ne $script:cameraDepthClient){
  $script:cameraDepthClient.Stop()
  $script:cameraDepthClient.Dispose()
  $script:cameraDepthClient=$null
 }
 if($null -ne $script:cameraGripperClient){
  $script:cameraGripperClient.Stop()
  $script:cameraGripperClient.Dispose()
  $script:cameraGripperClient=$null
 }
 Stop-CameraTunnel
 if($UpdateView){
  $cameraToggle.Text='开启双路预览'
  $cameraToggle.BackColor='#BBF7D0'
  $cameraHeaderStatus.Text='预览已暂停 · 相机恢复按需工作'
  $cameraHeaderStatus.ForeColor='#64748B'
  $cameraDepthView.SetOverlay('预览已暂停')
  $cameraGripperView.SetOverlay('预览已暂停')
  $cameraFooter.Text="预览已暂停`n再次点击可恢复双路 320×240 @ 15 fps 画面"
 }
}

$cameraToggle.Add_Click({
 if($script:cameraRunning){Stop-CameraPreview}else{Start-CameraPreview}
})
$script:cameraTimer.Add_Tick({Update-CameraPreview})
$form.Add_FormClosing({
 param($sender,$e)
 if(!$e.Cancel -and $script:cameraRunning){
  Stop-CameraPreview $false
 }
})

$script:cameraAutoStart=-not (
 $PadTest -or $UartTest -or $PreviewTest -or $Test -or $RenderTest -or
 $MotionTest -or $ChassisTest -or $ExecuteTest -or $CameraTest
)
$form.Add_Shown({
 if($script:cameraAutoStart -and !$script:cameraRunning){
  Start-CameraPreview
 }
})
