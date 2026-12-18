using System;
using System.Diagnostics;
using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using System.Windows.Media.Imaging;

// Native WPF motion view. Playback, pose interpolation and camera easing run on
// CompositionTarget.Rendering so the PowerShell controller only updates text.
public class ArmView : Grid
{
    readonly Model3DGroup scene = new Model3DGroup();
    readonly PerspectiveCamera cam = new PerspectiveCamera();
    readonly AxisAngleRotation3D[] axes = new AxisAngleRotation3D[5];
    readonly Model3DGroup[] chain = new Model3DGroup[8];
    readonly TranslateTransform3D[] jaws = new TranslateTransform3D[2];
    readonly Stopwatch clock = Stopwatch.StartNew();
    readonly double[] offset = new double[6];
    readonly double[] gain = new double[6];
    readonly double[] display = new double[6];
    readonly double[] target = new double[6];
    readonly double[] poseBuffer = new double[6];

    double az = .55, el = .38, distance = 1.05;
    double targetAz = .55, targetEl = .38, targetDistance = 1.05;
    Point lastPoint;
    bool dragging, hooked, hasPose;
    TimeSpan lastFrame;
    int renderedFrames;
    int totalRenderedFrames;
    TimeSpan fpsStart;

    // Timeline data is kept in model order: base, shoulder, elbow, wrist, roll, grip.
    double[][] plan;
    double[] cumulative;
    double[] planStart = new double[6];
    double durationMs, positionMs, playStartMs;
    TimeSpan playStartTime;
    bool playing;

    public double RenderFps { get; private set; }
    public int RenderedFrames { get { return renderedFrames; } }
    public int TotalRenderedFrames { get { return totalRenderedFrames; } }
    public double DurationMs { get { return durationMs; } }
    public bool IsPlaying { get { return playing; } }

    public double PositionMs
    {
        get
        {
            if (!playing) return positionMs;
            double current = playStartMs + (clock.Elapsed - playStartTime).TotalMilliseconds;
            return Math.Max(0, Math.Min(durationMs, current));
        }
    }

    static Color C(string hex)
    {
        return (Color)ColorConverter.ConvertFromString("#" + hex);
    }

    static void Part(Model3DGroup group, MeshGeometry3D mesh, string color)
    {
        mesh.Freeze();
        var material = new MaterialGroup();
        material.Children.Add(new DiffuseMaterial(new SolidColorBrush(C(color))));
        material.Children.Add(new SpecularMaterial(new SolidColorBrush(C("5D6E82")), 38));
        material.Freeze();
        group.Children.Add(new GeometryModel3D(mesh, material) { BackMaterial = material });
    }

    void Box(double x, double y, double z, double w, double h, double t,
             string color, Model3DGroup dest = null)
    {
        var mesh = new MeshGeometry3D();
        for (int i = 0; i < 8; i++)
        {
            mesh.Positions.Add(new Point3D(
                x + ((i & 1) - .5) * w,
                y + (((i >> 1) & 1) - .5) * h,
                z + (((i >> 2) & 1) - .5) * t));
        }
        mesh.TriangleIndices = new Int32Collection(new int[] {
            0,2,1,1,2,3,4,5,6,5,7,6,0,1,4,1,5,4,2,6,3,3,6,7,0,4,2,2,4,6,1,3,5,3,7,5
        });
        Part(dest ?? scene, mesh, color);
    }

    // Hardware order: 1,2,3,4,5,7. Model order: base, shoulder, elbow, wrist, roll, jaws.
    public static double[] ModelPose(double[] raw)
    {
        return new double[] { raw[4], raw[3], raw[2], raw[1], raw[5], raw[0] };
    }

    public ArmView(string dir)
    {
        var backdrop = new LinearGradientBrush(
            (Color)ColorConverter.ConvertFromString("#0B1727"),
            (Color)ColorConverter.ConvertFromString("#162A40"),
            90);
        backdrop.Freeze();
        Background = backdrop;
        ClipToBounds = true;

        var view = new Viewport3D();
        Children.Add(view);
        cam.FieldOfView = 40;
        cam.NearPlaneDistance = .005;
        cam.FarPlaneDistance = 6;
        view.Camera = cam;
        view.Children.Add(new ModelVisual3D { Content = scene });

        scene.Children.Add(new AmbientLight(C("9AA8B8")));
        scene.Children.Add(new DirectionalLight(C("F6FAFF"), new Vector3D(-1, 2, -3)));
        scene.Children.Add(new DirectionalLight(C("78B5DF"), new Vector3D(1, -2, -.3)));
        scene.Children.Add(new DirectionalLight(C("FFD39B"), new Vector3D(-2, -1, -.8)));

        for (int i = -12; i <= 12; i++)
        {
            string color = i == 0 ? "3DBEA4" : (Math.Abs(i) % 4 == 0 ? "33516C" : "253E56");
            Box(i * .05, 0, 0, .0012, 1.2, .0004, color);
            Box(0, i * .05, 0, 1.2, .0012, .0004, i == 0 ? "E77A64" : color);
        }

        // Plinth and a subtle ground shadow give the arm a stronger sense of depth.
        Box(0, 0, .071, .150, .150, .010, "18283B");
        Box(0, 0, .078, .112, .112, .156, "263C52");
        Box(0, 0, .149, .124, .124, .006, "16AEAE");
        Box(0, 0, .155, .128, .128, .006, "627994");

        string[] files = { "link1", "servo_link1", "link2", "link3", "link4", "servo_link2", "link5", "gripper_link" };
        double[] dz = { .156176, 0, .033865, .129416, .129445, .054483, 0, .005439 };
        int[] joints = { 0, -1, 1, 2, 3, -1, 4, -1 };
        string[] colors = { "19C4BA", "475666", "E4EEF4", "28BDB8", "E1EDF5", "43576D", "FFB247", "F4B24E" };
        Model3DGroup parent = scene;

        for (int i = 0; i < 8; i++)
        {
            var group = chain[i] = new Model3DGroup();
            parent.Children.Add(group);
            parent = group;
            var transform = new Transform3DGroup();
            group.Transform = transform;
            int joint = joints[i];
            if (joint >= 0)
            {
                axes[joint] = new AxisAngleRotation3D(
                    joint == 0 || joint == 4 ? new Vector3D(0, 0, -1) : new Vector3D(0, 1, 0), 0);
                transform.Children.Add(new RotateTransform3D(axes[joint]));
            }
            // The schematic jaws were drawn across local X. On the physical
            // wrist the finger opening axis is rotated by a quarter turn around
            // the wrist axis, so mount the schematic after the same fixed turn.
            // ID 7 still rotates relative to this corrected zero orientation.
            if (i == 7)
            {
                transform.Children.Add(new RotateTransform3D(
                    new AxisAngleRotation3D(new Vector3D(0, 0, 1), 90.0)));
            }
            transform.Children.Add(new TranslateTransform3D(0, 0, dz[i]));

            var mesh = new MeshGeometry3D();
            using (var reader = new BinaryReader(File.OpenRead(Path.Combine(dir, files[i] + ".STL"))))
            {
                reader.BaseStream.Position = 80;
                int count = reader.ReadInt32();
                for (int face = 0; face < count; face++)
                {
                    reader.BaseStream.Position += 12;
                    for (int k = 0; k < 3; k++)
                    {
                        mesh.Positions.Add(new Point3D(reader.ReadSingle(), reader.ReadSingle(), reader.ReadSingle()));
                    }
                    reader.ReadUInt16();
                }
            }

            if (i != 7) Part(group, mesh, colors[i]);
            else
            {
                // The factory STL fuses both jaws, so use a readable schematic gripper.
                Box(0, 0, .018, .039, .035, .036, "455D72", group);
                Box(0, 0, .037, .080, .032, .011, "EDA442", group);
                for (int n = 0; n < 2; n++)
                {
                    var finger = new Model3DGroup();
                    group.Children.Add(finger);
                    finger.Transform = jaws[n] = new TranslateTransform3D();
                    int sign = n == 0 ? -1 : 1;
                    Box(0, 0, .045, .014, .029, .010, "CBD7E1", finger);
                    Box(0, 0, .062, .009, .023, .035, "FAB84F", finger);
                    Box(-sign * .005, 0, .069, .003, .022, .021, "22313E", finger);
                }
            }
        }

        var badge = new Border
        {
            Background = new SolidColorBrush(Color.FromArgb(150, 9, 22, 36)),
            CornerRadius = new CornerRadius(5),
            Padding = new Thickness(9, 4, 9, 4),
            Margin = new Thickness(12),
            HorizontalAlignment = HorizontalAlignment.Left,
            VerticalAlignment = VerticalAlignment.Top,
            IsHitTestVisible = false,
            Child = new TextBlock
            {
                Text = "LIVE 3D  ·  拖动旋转  ·  滚轮缩放",
                Foreground = new SolidColorBrush(C("A9C7D9")),
                FontFamily = new FontFamily("Microsoft YaHei UI"),
                FontSize = 11
            }
        };
        Children.Add(badge);

        MouseLeftButtonDown += (s, e) =>
        {
            lastPoint = e.GetPosition(this);
            dragging = true;
            CaptureMouse();
        };
        MouseLeftButtonUp += (s, e) =>
        {
            dragging = false;
            ReleaseMouseCapture();
        };
        MouseMove += (s, e) =>
        {
            if (!IsMouseCaptured) return;
            Point point = e.GetPosition(this);
            targetAz -= (point.X - lastPoint.X) * .01;
            targetEl = Math.Max(-.15, Math.Min(1.56, targetEl + (point.Y - lastPoint.Y) * .01));
            lastPoint = point;
            RequestRender();
        };
        MouseWheel += (s, e) =>
        {
            targetDistance = Math.Max(.34, Math.Min(1.85, targetDistance * Math.Pow(.88, e.Delta / 120.0)));
            RequestRender();
        };

        SetInstant(new double[6]);
        UpdateCamera();
    }

    void RequestRender()
    {
        if (hooked) return;
        hooked = true;
        lastFrame = clock.Elapsed;
        renderedFrames = 0;
        fpsStart = lastFrame;
        CompositionTarget.Rendering += OnRenderFrame;
    }

    void UnhookRender()
    {
        if (!hooked) return;
        hooked = false;
        CompositionTarget.Rendering -= OnRenderFrame;
    }

    void OnRenderFrame(object sender, EventArgs e)
    {
        TimeSpan now = clock.Elapsed;
        double dt = (now - lastFrame).TotalSeconds;
        lastFrame = now;
        if (dt <= 0 || dt > .1) dt = .016;

        bool active = playing;
        if (playing)
        {
            positionMs = playStartMs + (now - playStartTime).TotalMilliseconds;
            if (positionMs >= durationMs)
            {
                positionMs = durationMs;
                playing = false;
            }
            if (plan != null)
            {
                PoseAt(positionMs, poseBuffer);
                SetDisplay(poseBuffer);
            }
            active = true;
        }
        else
        {
            active = SmoothPose(dt) || active;
        }

        active = SmoothCamera(dt) || active;
        renderedFrames++;
        totalRenderedFrames++;
        double sample = (now - fpsStart).TotalSeconds;
        if (sample >= .5)
        {
            RenderFps = renderedFrames / sample;
            renderedFrames = 0;
            fpsStart = now;
        }
        if (!active || (!playing && !PoseNeedsUpdate() && !CameraNeedsUpdate()))
            UnhookRender();
    }

    bool PoseNeedsUpdate()
    {
        for (int i = 0; i < 6; i++)
            if (Math.Abs(target[i] - display[i]) > .02) return true;
        return false;
    }

    bool SmoothPose(double dt)
    {
        if (!hasPose || !PoseNeedsUpdate()) return false;
        double alpha = 1 - Math.Exp(-dt * 24.0);
        for (int i = 0; i < 6; i++)
        {
            double delta = target[i] - display[i];
            display[i] += delta * alpha;
            if (Math.Abs(delta) < .025) display[i] = target[i];
        }
        ApplyPose();
        return PoseNeedsUpdate();
    }

    bool CameraNeedsUpdate()
    {
        return Math.Abs(targetAz - az) > .0003 ||
               Math.Abs(targetEl - el) > .0003 ||
               Math.Abs(targetDistance - distance) > .0003;
    }

    bool SmoothCamera(double dt)
    {
        if (!CameraNeedsUpdate()) return false;
        double alpha = 1 - Math.Exp(-dt * (dragging ? 30.0 : 16.0));
        az += (targetAz - az) * alpha;
        el += (targetEl - el) * alpha;
        distance += (targetDistance - distance) * alpha;
        if (!CameraNeedsUpdate())
        {
            az = targetAz;
            el = targetEl;
            distance = targetDistance;
        }
        UpdateCamera();
        return CameraNeedsUpdate();
    }

    void UpdateCamera()
    {
        Vector3D vector = new Vector3D(
            Math.Cos(az) * Math.Cos(el),
            Math.Sin(az) * Math.Cos(el),
            Math.Sin(el)) * distance;
        cam.Position = new Point3D(.04, .06, .235) + vector;
        cam.LookDirection = -vector;
        cam.UpDirection = new Vector3D(0, 0, 1);
    }

    public void Camera(int n)
    {
        targetAz = n == 1 ? 0 : .55;
        targetEl = n == 2 ? 1.56 : (n == 1 ? .03 : .38);
        targetDistance = 1.05;
        while (targetAz - az > Math.PI) targetAz -= Math.PI * 2;
        while (targetAz - az < -Math.PI) targetAz += Math.PI * 2;
        RequestRender();
    }

    public void CameraImmediate(int n)
    {
        targetAz = n == 1 ? 0 : .55;
        targetEl = n == 2 ? 1.56 : (n == 1 ? .03 : .38);
        targetDistance = 1.05;
        az = targetAz;
        el = targetEl;
        distance = targetDistance;
        UpdateCamera();
    }

    public void ResetScale() { Array.Clear(gain, 0, 6); }
    public void SetScale(int i, double b, double m) { offset[i] = b; gain[i] = m; }

    void SetInstant(double[] modelPose)
    {
        Array.Copy(modelPose, display, 6);
        Array.Copy(modelPose, target, 6);
        hasPose = true;
        ApplyPose();
    }

    void SetDisplay(double[] modelPose)
    {
        Array.Copy(modelPose, display, 6);
        Array.Copy(modelPose, target, 6);
        hasPose = true;
        ApplyPose();
    }

    void ApplyPose()
    {
        for (int j = 0; j < 5; j++)
        {
            axes[j].Angle = gain[j] == 0
                ? (500 - display[j]) * .24
                : offset[j] + gain[j] * display[j];
        }
        double half = .0065 + .028 * (1 - Math.Min(700, Math.Max(0, display[5])) / 700);
        if (gain[5] != 0)
        {
            half = .0065 + Math.Max(0, Math.Min(56, offset[5] + gain[5] * display[5])) / 2000;
        }
        jaws[0].OffsetX = -half;
        jaws[1].OffsetX = half;
    }

    // Immediate legacy API, used by calibration and synchronous tests.
    public void Pose(double[] modelPulse)
    {
        SetInstant(modelPulse);
    }

    // Smooth live feedback for key control and execution telemetry.
    public void MoveTo(double[] modelPose, bool smooth)
    {
        if (smooth && hasPose)
        {
            Array.Copy(modelPose, target, 6);
            RequestRender();
        }
        else
        {
            SetInstant(modelPose);
        }
    }

    // Show the measured servo pose directly. Any preview playback is stopped so
    // the live 3D view never displays a planned or predicted position.
    public void ShowActual(double[] modelPulse)
    {
        playing = false;
        SetInstant(modelPulse);
        RequestRender();
    }

    public string CoordinatesText()
    {
        return CoordinatesFor(display);
    }

    public string TargetCoordinatesText()
    {
        return CoordinatesFor(target);
    }

    string CoordinatesFor(double[] modelPose)
    {
        // The forward chain is linear in the joint transforms. Compute from the
        // requested pose without changing the smoothed on-screen pose.
        double[] saved = new double[6];
        Array.Copy(display, saved, 6);
        Array.Copy(modelPose, display, 6);
        ApplyPose();
        Point3D p = new Point3D(0, 0, .08);
        for (int i = 6; i >= 0; i--) p = chain[i].Transform.Transform(p);
        string text = String.Format(
            "X  {0,4:F0}     Y  {1,4:F0}     Z  {2,4:F0}   mm     Grip  {3:F0}",
            1000 * p.X + 25.133, 1000 * p.Y, 1000 * p.Z, display[5]);
        Array.Copy(saved, display, 6);
        ApplyPose();
        return text;
    }

    // Load a model-order trajectory. rows[k][0] is duration, [1..6] absolute pose.
    public void LoadPlan(double[] startPose, double[][] rows)
    {
        playing = false;
        plan = new double[rows.Length][];
        cumulative = new double[rows.Length];
        Array.Copy(startPose, planStart, 6);
        double total = 0;
        for (int i = 0; i < rows.Length; i++)
        {
            if (rows[i] == null || rows[i].Length != 7)
                throw new ArgumentException("Plan rows must contain duration and six joints");
            plan[i] = new double[6];
            Array.Copy(rows[i], 1, plan[i], 0, 6);
            total += Math.Max(0, rows[i][0]);
            cumulative[i] = total;
        }
        durationMs = total;
        positionMs = 0;
        PoseAt(0, poseBuffer);
        SetInstant(poseBuffer);
    }

    void PoseAt(double ms, double[] result)
    {
        if (plan == null || plan.Length == 0)
        {
            Array.Copy(display, result, 6);
            return;
        }
        if (ms <= 0)
        {
            Array.Copy(planStart, result, 6);
            return;
        }
        if (ms >= durationMs)
        {
            Array.Copy(plan[plan.Length - 1], result, 6);
            return;
        }
        int index = 0;
        while (index < cumulative.Length - 1 && ms > cumulative[index]) index++;
        double begin = index == 0 ? 0 : cumulative[index - 1];
        double span = cumulative[index] - begin;
        double ratio = span <= 0 ? 1 : (ms - begin) / span;
        double[] from = index == 0 ? planStart : plan[index - 1];
        double[] to = plan[index];
        for (int j = 0; j < 6; j++) result[j] = from[j] + (to[j] - from[j]) * ratio;
    }

    public void Play()
    {
        if (durationMs <= 0) return;
        if (positionMs >= durationMs - .05) positionMs = 0;
        playing = true;
        playStartMs = positionMs;
        playStartTime = clock.Elapsed;
        lastFrame = playStartTime;
        renderedFrames = 0;
        fpsStart = lastFrame;
        RequestRender();
    }

    public void Pause()
    {
        if (!playing) return;
        positionMs = PositionMs;
        playing = false;
        PoseAt(positionMs, poseBuffer);
        SetDisplay(poseBuffer);
        RequestRender();
    }

    public void Seek(double ms)
    {
        positionMs = Math.Max(0, Math.Min(durationMs, ms));
        playing = false;
        PoseAt(positionMs, poseBuffer);
        SetInstant(poseBuffer);
        RequestRender();
    }

    public void Snap(string file)
    {
        int width = (int)Math.Max(1, ActualWidth);
        int height = (int)Math.Max(1, ActualHeight);
        var bitmap = new RenderTargetBitmap(width, height, 96, 96, PixelFormats.Pbgra32);
        bitmap.Render(this);
        var encoder = new PngBitmapEncoder();
        encoder.Frames.Add(BitmapFrame.Create(bitmap));
        using (var stream = File.Create(file)) encoder.Save(stream);
    }
}
