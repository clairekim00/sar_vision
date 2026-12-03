// 궤도형 수색 로봇 생성: 건메탈 차체 + 흰 장갑 + 오렌지 포인트, 궤도, 팬·틸트 센서 헤드(카메라 + 탐조등), 라이다.
// 화면용 Main Camera(FollowCamera)도 함께 만든다.
// 재질: Poly Haven 실사 텍스처(SARAssets/Textures/Robot*)가 있으면 긁힘·얼룩이 있는 도장 금속·체크무늬 철판·고무 궤도,
//       없으면 단색. 메뉴 SAR > Robot: Apply Realistic Materials 로 도시를 다시 만들지 않고 지금 로봇에 적용 (2026-11-30).
// 센서 헤드 앞면(카메라 렌즈·열화상·깊이 센서·LED 링)은 RobotEyes가 Play 시작 때 조립한다.

using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering.Universal;
using static SarBuildUtil;

public static class SarRobotBuilder
{
    [MenuItem("SAR/Robot: Apply Realistic Materials")]
    static void ApplyMaterialsMenu()
    {
        if (EditorApplication.isPlaying) { Debug.LogError("[SAR] Play를 멈춘 뒤 실행하세요."); return; }
        EnsureFolder(GenDir + "/Materials");
        EnsureFolder(GenDir + "/Textures");
        Materials(out _, out _, out _, out _, out _, out _);
        AssetDatabase.SaveAssets();
        Debug.Log($"[SAR] 로봇 재질 적용: {(HasPbr("RobotPaint") ? "실사 텍스처" : "단색 (SARAssets/Textures/Robot* 없음 — tools/fetch_unity_assets.py 실행)")}");
    }

    /// <summary>로봇 재질. 재질 파일(SARGenerated/Materials/Robot*.mat)을 고치므로 씬의 로봇에도 바로 반영된다.</summary>
    static void Materials(out Material gun, out Material white, out Material grey, out Material dark, out Material orange, out Material track)
    {
        // 도장 금속: 색은 여기서, 긁힘·얼룩·거칠기는 텍스처에서 (tile = 텍스처 한 장이 덮는 크기 m)
        Material Painted(string name, Color c, float tile, float smooth, float fallbackMetal) =>
            HasPbr("RobotPaint") ? Pbr(name, "RobotPaint", c, tile, smooth, 0.6f) : Mat(name, c, smooth * 0.6f, fallbackMetal);

        gun = Painted("RobotGunmetal", new Color(0.16f, 0.17f, 0.19f), 0.8f, 1.0f, 0.75f);
        white = Painted("RobotCeramic", new Color(0.86f, 0.87f, 0.86f), 0.8f, 1.2f, 0.1f);
        grey = Painted("RobotGrey", new Color(0.45f, 0.46f, 0.48f), 0.5f, 1.2f, 0.7f);
        orange = Painted("RobotOrange", new Color(0.92f, 0.36f, 0.05f), 0.8f, 1.1f, 0.2f);
        // 상판·센서 하우징: 체크무늬 철판 (미끄럼 방지판)
        dark = HasPbr("RobotMetal") ? Pbr("RobotDark", "RobotMetal", new Color(0.24f, 0.24f, 0.26f), 0.35f, 1.0f, 0.8f)
                                    : Mat("RobotDark", new Color(0.05f, 0.05f, 0.06f), 0.75f, 0.3f);
        // 궤도: 트레드 무늬 + 고무 요철
        track = PatternMat("RobotTrack", TrackTexture(), 0.25f, 0.15f);
        if (HasPbr("RobotRubber")) AddNormal(track, "RobotRubber", 0.8f);
    }

    public static GameObject Build(Vector3 start, Vector3[] waypoints)
    {
        // 디자인: 건메탈 차체 + 흰 장갑 + 구조대 오렌지 포인트 + 시안 LED
        Materials(out var gun, out var white, out var grey, out var dark, out var orange, out var track);
        var red = Mat("RobotRed", new Color(0.80f, 0.05f, 0.05f), 0.4f);
        var led = Emissive("RobotLED", new Color(0.2f, 0.7f, 1f), new Color(0.3f, 1.4f, 2.6f));
        var lens = Emissive("RobotLens", new Color(0.8f, 0.9f, 1f), new Color(3f, 3.2f, 3.5f));
        var headlight = Emissive("RobotHeadlight", new Color(0.9f, 0.95f, 1f), new Color(2.5f, 2.6f, 2.8f));

        var robot = new GameObject("Robot");
        robot.transform.position = start;
        var chassis = Joint("Chassis", robot.transform, Vector3.zero);

        // 하부 차체 (건메탈) + 앞뒤 경사 장갑
        Box(chassis, new Vector3(0, 0.42f, 0), new Vector3(0.86f, 0.26f, 1.22f), gun, "LowerHull");
        Box(chassis, new Vector3(0, 0.42f, 0.66f), new Vector3(0.84f, 0.06f, 0.28f), gun, "FrontGlacis", rot: Quaternion.Euler(-35f, 0, 0));
        Box(chassis, new Vector3(0, 0.42f, -0.66f), new Vector3(0.84f, 0.06f, 0.26f), gun, "RearGlacis", rot: Quaternion.Euler(35f, 0, 0));

        // 상부 장갑 (흰 세라믹) + 앞쪽으로 깎인 쐐기
        Box(chassis, new Vector3(0, 0.62f, -0.08f), new Vector3(0.78f, 0.16f, 0.98f), white, "UpperShell");
        Box(chassis, new Vector3(0, 0.6f, 0.5f), new Vector3(0.78f, 0.05f, 0.3f), white, "ShellWedge", rot: Quaternion.Euler(-24f, 0, 0));
        Box(chassis, new Vector3(0, 0.705f, -0.12f), new Vector3(0.6f, 0.012f, 0.7f), dark, "TopPanel");

        // 오렌지 포인트 라인 + 앞쪽 셰브런
        for (int s = -1; s <= 1; s += 2)
        {
            Box(chassis, new Vector3(s * 0.392f, 0.64f, -0.1f), new Vector3(0.01f, 0.035f, 0.9f), orange, "AccentLine");
            Box(chassis, new Vector3(s * 0.2f, 0.58f, 0.62f), new Vector3(0.2f, 0.03f, 0.02f), orange, "Chevron",
                rot: Quaternion.Euler(-24f, 0, s * 25f));
        }
        // 전조등 + 시안 LED 띠
        for (int s = -1; s <= 1; s += 2)
            Box(chassis, new Vector3(s * 0.3f, 0.45f, 0.616f), new Vector3(0.14f, 0.05f, 0.01f), headlight, "Headlight");
        Box(chassis, new Vector3(0, 0.36f, 0.62f), new Vector3(0.5f, 0.018f, 0.01f), led, "FrontLED");
        // 견인 고리 (오렌지)
        for (int s = -1; s <= 1; s += 2)
            Box(chassis, new Vector3(s * 0.22f, 0.3f, 0.66f), new Vector3(0.05f, 0.05f, 0.08f), orange, "TowHook");

        // 라이다 (회전)
        Part(PrimitiveType.Cylinder, chassis, new Vector3(0, 0.74f, -0.48f), new Vector3(0.16f, 0.03f, 0.16f), gun, "LidarBase");
        var lidar = Joint("Lidar", chassis, new Vector3(0, 0.8f, -0.48f));
        Part(PrimitiveType.Cylinder, lidar, Vector3.zero, new Vector3(0.14f, 0.04f, 0.14f), dark, "LidarHead");
        Part(PrimitiveType.Cylinder, lidar, new Vector3(0, 0.0f, 0), new Vector3(0.145f, 0.006f, 0.145f), led, "LidarRing");
        Box(lidar, new Vector3(0, 0, 0.068f), new Vector3(0.05f, 0.03f, 0.01f), Emissive("LidarWindow", new Color(0.1f, 0.1f, 0.1f), new Color(0.6f, 0.05f, 0.05f)), "LidarWindow");
        lidar.gameObject.AddComponent<Spinner>().degPerSec = 600f;
        // 후방 경광등
        Part(PrimitiveType.Cylinder, chassis, new Vector3(0.28f, 0.73f, -0.5f), new Vector3(0.06f, 0.035f, 0.06f),
             Emissive("RobotBeacon", new Color(1f, 0.5f, 0.05f), new Color(2f, 0.8f, 0.05f)), "Beacon");

        for (int s = -1; s <= 1; s += 2)
        {
            // 궤도 + 바퀴
            Box(chassis, new Vector3(s * 0.57f, 0.27f, 0), new Vector3(0.24f, 0.36f, 1.5f), track, "Track");
            for (int k = 0; k < 5; k++)
            {
                float z = -0.6f + k * 0.3f;
                var w = Part(PrimitiveType.Cylinder, chassis, new Vector3(s * 0.57f, 0.22f, z), new Vector3(0.26f, 0.13f, 0.26f), grey, $"Wheel{k}");
                w.transform.localRotation = Quaternion.Euler(0, 0, 90);
            }
            for (int e = -1; e <= 1; e += 2)
            {
                var sp = Part(PrimitiveType.Cylinder, chassis, new Vector3(s * 0.57f, 0.3f, e * 0.72f), new Vector3(0.34f, 0.131f, 0.34f), gun, "Sprocket");
                sp.transform.localRotation = Quaternion.Euler(0, 0, 90);
            }

            // 궤도 위 측면 장갑 + LED + 구조 표식(흰 바탕 적십자)
            Box(chassis, new Vector3(s * 0.7f, 0.43f, 0), new Vector3(0.05f, 0.16f, 1.3f), gun, "SideSkirt");
            Box(chassis, new Vector3(s * 0.7f, 0.5f, 0.02f), new Vector3(0.055f, 0.012f, 1.1f), led, "SkirtLED");
            Box(chassis, new Vector3(s * 0.726f, 0.42f, -0.35f), new Vector3(0.004f, 0.11f, 0.11f), white, "EmblemBase");
            Box(chassis, new Vector3(s * 0.729f, 0.42f, -0.35f), new Vector3(0.004f, 0.08f, 0.024f), red, "CrossV");
            Box(chassis, new Vector3(s * 0.729f, 0.42f, -0.35f), new Vector3(0.004f, 0.024f, 0.08f), red, "CrossH");
            Box(chassis, new Vector3(s * 0.726f, 0.42f, 0.5f), new Vector3(0.004f, 0.05f, 0.12f), orange, "Reflector");

            // 안테나 (카본 + 오렌지 끝)
            Part(PrimitiveType.Cylinder, chassis, new Vector3(s * 0.3f, 1.0f, -0.55f), new Vector3(0.018f, 0.3f, 0.018f), dark, "Antenna");
            Part(PrimitiveType.Sphere, chassis, new Vector3(s * 0.3f, 1.31f, -0.55f), new Vector3(0.035f, 0.035f, 0.035f), orange, "AntennaTip");
        }

        // 마스트 + 팬·틸트 헤드
        var pan = Joint("Pan", chassis, new Vector3(0, 0.71f, -0.2f));
        Part(PrimitiveType.Cylinder, pan, new Vector3(0, 0.05f, 0), new Vector3(0.2f, 0.05f, 0.2f), gun, "PanBase");
        Part(PrimitiveType.Cylinder, pan, new Vector3(0, 0.36f, 0), new Vector3(0.08f, 0.3f, 0.08f), grey, "Mast");
        Part(PrimitiveType.Cylinder, pan, new Vector3(0, 0.36f, 0), new Vector3(0.09f, 0.04f, 0.09f), orange, "MastRing");
        var tilt = Joint("Tilt", pan, new Vector3(0, 0.74f, 0));

        // 머리: 건메탈 바이저 헤드 + 흰 상판 + 유광 검정 얼굴판
        Box(tilt, new Vector3(0, 0, 0.02f), new Vector3(0.5f, 0.27f, 0.32f), gun, "Head");
        Box(tilt, new Vector3(0, 0.145f, 0.0f), new Vector3(0.46f, 0.03f, 0.3f), white, "HeadCap");
        Box(tilt, new Vector3(0, -0.14f, 0.03f), new Vector3(0.42f, 0.02f, 0.26f), white, "HeadChin");
        Box(tilt, new Vector3(0, 0.01f, 0.185f), new Vector3(0.46f, 0.22f, 0.012f), dark, "FacePlate");
        Box(tilt, new Vector3(0, 0.163f, 0.02f), new Vector3(0.3f, 0.01f, 0.2f), led, "HeadLED");
        // 옆 센서 (오렌지 링)
        for (int s = -1; s <= 1; s += 2)
        {
            var ear = Part(PrimitiveType.Cylinder, tilt, new Vector3(s * 0.26f, 0.01f, 0.02f), new Vector3(0.15f, 0.02f, 0.15f), orange, "EarRing");
            ear.transform.localRotation = Quaternion.Euler(0, 0, 90);
            var earIn = Part(PrimitiveType.Cylinder, tilt, new Vector3(s * 0.272f, 0.01f, 0.02f), new Vector3(0.1f, 0.012f, 0.1f), dark, "EarSensor");
            earIn.transform.localRotation = Quaternion.Euler(0, 0, 90);
        }

        // 눈 두 개: 테두리 + 빛나는 홍채 + 움직이는 눈동자
        var irisMat = Emissive("RobotIris", new Color(0.1f, 0.75f, 1f), new Color(0.1f, 1.1f, 1.6f));
        var pupilMat = Mat("RobotPupil", new Color(0.02f, 0.03f, 0.05f), 0.9f);
        var eyes = new Transform[2];
        var pupils = new Transform[2];
        var irises = new Renderer[2];
        for (int i = 0; i < 2; i++)
        {
            float x = i == 0 ? 0.115f : -0.115f;
            var eye = Joint(i == 0 ? "EyeR" : "EyeL", tilt, new Vector3(x, 0.03f, 0.2f));
            var rim = Part(PrimitiveType.Cylinder, eye, Vector3.zero, new Vector3(0.15f, 0.012f, 0.15f), grey, "Rim");
            rim.transform.localRotation = Quaternion.Euler(90, 0, 0);
            var iris = Part(PrimitiveType.Cylinder, eye, new Vector3(0, 0, 0.008f), new Vector3(0.12f, 0.006f, 0.12f), irisMat, "Iris");
            iris.transform.localRotation = Quaternion.Euler(90, 0, 0);
            var pupil = Joint("PupilPivot", eye, new Vector3(0, 0, 0.016f));
            Part(PrimitiveType.Cylinder, pupil, Vector3.zero, new Vector3(0.05f, 0.004f, 0.05f), pupilMat, "Pupil")
                .transform.localRotation = Quaternion.Euler(90, 0, 0);
            Part(PrimitiveType.Sphere, pupil, new Vector3(0.012f, 0.012f, 0.004f), new Vector3(0.014f, 0.014f, 0.004f), lens, "Glint");
            eyes[i] = eye;
            pupils[i] = pupil;
            irises[i] = iris.GetComponent<Renderer>();
        }

        // 입 자리의 탐조등 바
        Box(tilt, new Vector3(0, -0.085f, 0.203f), new Vector3(0.2f, 0.035f, 0.01f), lens, "LampBar");

        // 탐조등
        var lampGo = new GameObject("Spotlight");
        lampGo.transform.SetParent(tilt, false);
        lampGo.transform.localPosition = new Vector3(0, -0.085f, 0.22f);
        var spot = lampGo.AddComponent<Light>();
        spot.type = LightType.Spot;
        spot.range = 45f;
        spot.spotAngle = 50f;
        spot.innerSpotAngle = 24f;
        spot.intensity = 60f;
        spot.color = new Color(1f, 0.98f, 0.94f);      // 주광색 LED (색 왜곡 없이 사람 식별)
        spot.shadows = LightShadows.Soft;
        lampGo.AddComponent<SearchBeam>();
        lampGo.AddComponent<BeamDust>();

        // 보조 투광등 2개: 넓게 비춰 주변 어두운 곳까지 밝힘 (탐지용)
        for (int s = -1; s <= 1; s += 2)
        {
            var fl = new GameObject(s > 0 ? "FloodR" : "FloodL");
            fl.transform.SetParent(tilt, false);
            fl.transform.localPosition = new Vector3(s * 0.26f, 0.01f, 0.1f);
            fl.transform.localRotation = Quaternion.Euler(4f, s * 18f, 0);
            var f = fl.AddComponent<Light>();
            f.type = LightType.Spot;
            f.range = 20f;
            f.spotAngle = 100f;
            f.innerSpotAngle = 60f;
            f.intensity = 10f;
            f.color = new Color(1f, 0.97f, 0.92f);
            f.shadows = LightShadows.None;
        }

        // 센서 카메라 (Python으로 전송)
        var camGo = new GameObject("RobotCamera");
        camGo.transform.SetParent(tilt, false);
        camGo.transform.localPosition = new Vector3(0, 0.03f, 0.23f);   // 두 눈 사이
        var cam = camGo.AddComponent<Camera>();
        cam.fieldOfView = 70f;
        cam.nearClipPlane = 0.05f;
        cam.farClipPlane = 400f;
        cam.enabled = false;
        camGo.AddComponent<FrameStreamer>();

        var ctrl = robot.AddComponent<RobotController>();
        ctrl.chassis = chassis;
        ctrl.pan = pan;
        ctrl.tilt = tilt;
        ctrl.spotlight = spot;
        ctrl.waypoints = waypoints;

        robot.AddComponent<TrackMarks>();

        var eyeCtrl = robot.AddComponent<RobotEyes>();
        eyeCtrl.eyes = eyes;
        eyeCtrl.pupils = pupils;
        eyeCtrl.irises = irises;
        eyeCtrl.robot = ctrl;

        // 화면용 카메라 (로봇 뒤에서 추적)
        var mainGo = new GameObject("Main Camera") { tag = "MainCamera" };
        var mainCam = mainGo.AddComponent<Camera>();
        mainCam.farClipPlane = 600f;
        mainCam.fieldOfView = 55f;
        var camData = mainCam.GetUniversalAdditionalCameraData();
        camData.renderPostProcessing = true;
        camData.antialiasing = AntialiasingMode.SubpixelMorphologicalAntiAliasing;
        mainGo.AddComponent<AudioListener>();
        var follow = mainGo.AddComponent<FollowCamera>();
        follow.target = robot.transform;
        follow.povCamera = cam;
        mainGo.transform.position = start + new Vector3(0, 2.2f, -5f);
        mainGo.transform.LookAt(start + Vector3.up);

        return robot;
    }
}
