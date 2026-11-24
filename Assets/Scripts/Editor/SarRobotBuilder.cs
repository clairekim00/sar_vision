// 궤도형 수색 로봇 생성: 흰 차체 + 적십자, 양쪽 궤도, 팬·틸트 센서 헤드(카메라 + 탐조등), 안테나.
// 화면용 Main Camera(FollowCamera)도 함께 만든다.

using UnityEngine;
using static SarBuildUtil;

public static class SarRobotBuilder
{
    public static GameObject Build(Vector3 start, Vector3[] waypoints)
    {
        var white = Mat("RobotWhite", new Color(0.86f, 0.87f, 0.87f), 0.45f);
        var grey = Mat("RobotGrey", new Color(0.35f, 0.36f, 0.37f), 0.4f, 0.3f);
        var dark = Mat("RobotDark", new Color(0.10f, 0.10f, 0.11f), 0.35f);
        var track = Mat("RobotTrack", new Color(0.06f, 0.06f, 0.06f), 0.15f);
        var red = Mat("RobotRed", new Color(0.80f, 0.05f, 0.05f), 0.4f);
        var led = Emissive("RobotLED", new Color(0.2f, 0.5f, 1f), new Color(0.3f, 0.8f, 2.5f));
        var lens = Emissive("RobotLens", new Color(0.8f, 0.9f, 1f), new Color(3f, 3.2f, 3.5f));

        var robot = new GameObject("Robot");
        robot.transform.position = start;
        var chassis = Joint("Chassis", robot.transform, Vector3.zero);

        // 차체
        Box(chassis, new Vector3(0, 0.47f, 0), new Vector3(0.9f, 0.34f, 1.3f), white, "Hull");
        Box(chassis, new Vector3(0, 0.69f, -0.05f), new Vector3(0.74f, 0.1f, 1.0f), grey, "Deck");
        Box(chassis, new Vector3(0, 0.40f, 0.68f), new Vector3(0.92f, 0.14f, 0.08f), dark, "Bumper");
        Box(chassis, new Vector3(0, 0.55f, 0.655f), new Vector3(0.62f, 0.035f, 0.02f), led, "FrontLED");
        for (int s = -1; s <= 1; s += 2)
        {
            // 적십자
            Box(chassis, new Vector3(s * 0.452f, 0.48f, 0.15f), new Vector3(0.01f, 0.2f, 0.06f), red, "CrossV");
            Box(chassis, new Vector3(s * 0.452f, 0.48f, 0.15f), new Vector3(0.01f, 0.06f, 0.2f), red, "CrossH");
            Box(chassis, new Vector3(s * 0.452f, 0.6f, -0.3f), new Vector3(0.01f, 0.03f, 0.4f), led, "SideLED");

            // 궤도
            Box(chassis, new Vector3(s * 0.57f, 0.27f, 0), new Vector3(0.24f, 0.36f, 1.5f), track, "Track");
            for (int k = 0; k < 5; k++)
            {
                float z = -0.6f + k * 0.3f;
                var w = Part(PrimitiveType.Cylinder, chassis, new Vector3(s * 0.57f, 0.22f, z), new Vector3(0.26f, 0.13f, 0.26f), grey, $"Wheel{k}");
                w.transform.localRotation = Quaternion.Euler(0, 0, 90);
            }
            for (int e = -1; e <= 1; e += 2)
            {
                var sp = Part(PrimitiveType.Cylinder, chassis, new Vector3(s * 0.57f, 0.3f, e * 0.72f), new Vector3(0.34f, 0.131f, 0.34f), dark, "Sprocket");
                sp.transform.localRotation = Quaternion.Euler(0, 0, 90);
            }

            // 안테나
            Part(PrimitiveType.Cylinder, chassis, new Vector3(s * 0.28f, 1.05f, -0.55f), new Vector3(0.025f, 0.32f, 0.025f), dark, "Antenna");
        }

        // 마스트 + 팬·틸트 헤드
        var pan = Joint("Pan", chassis, new Vector3(0, 0.74f, -0.25f));
        Part(PrimitiveType.Cylinder, pan, new Vector3(0, 0.3f, 0), new Vector3(0.09f, 0.3f, 0.09f), grey, "Mast");
        var tilt = Joint("Tilt", pan, new Vector3(0, 0.7f, 0));

        // 머리: 둥근 모서리 느낌의 흰 헤드 + 검은 얼굴판
        Box(tilt, new Vector3(0, 0, 0.02f), new Vector3(0.52f, 0.3f, 0.34f), white, "Head");
        Part(PrimitiveType.Capsule, tilt, new Vector3(0, 0, 0.02f), new Vector3(0.3f, 0.27f, 0.32f), white, "HeadRound")
            .transform.localRotation = Quaternion.Euler(0, 0, 90);
        Box(tilt, new Vector3(0, 0.02f, 0.195f), new Vector3(0.46f, 0.22f, 0.01f), dark, "FacePlate");
        Box(tilt, new Vector3(0, 0.155f, 0.02f), new Vector3(0.34f, 0.012f, 0.24f), led, "HeadLED");
        // 귀처럼 보이는 옆 센서
        for (int s = -1; s <= 1; s += 2)
        {
            var ear = Part(PrimitiveType.Cylinder, tilt, new Vector3(s * 0.275f, 0.02f, 0.02f), new Vector3(0.14f, 0.02f, 0.14f), grey, "EarSensor");
            ear.transform.localRotation = Quaternion.Euler(0, 0, 90);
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
        spot.range = 30f;
        spot.spotAngle = 45f;
        spot.innerSpotAngle = 20f;
        spot.intensity = 12f;
        spot.color = new Color(0.9f, 0.95f, 1f);
        spot.shadows = LightShadows.Soft;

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
        mainGo.AddComponent<AudioListener>();
        var follow = mainGo.AddComponent<FollowCamera>();
        follow.target = robot.transform;
        follow.povCamera = cam;
        mainGo.transform.position = start + new Vector3(0, 2.2f, -5f);
        mainGo.transform.LookAt(start + Vector3.up);

        return robot;
    }
}
