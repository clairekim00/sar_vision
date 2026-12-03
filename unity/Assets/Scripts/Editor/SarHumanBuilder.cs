// 기본 도형으로 만든 사람(조난자). 관절 구조가 있어 자세를 바꿀 수 있다.
// 루트 원점 = 발바닥, 정면 = +z, 오른쪽 = +x.
// 누운 자세는 일부를 Mixamo 사람 모델(SarMixamoHumans)로 바꿀 수 있다 (MixamoShare).

using UnityEditor;
using UnityEngine;
using static SarBuildUtil;

public enum SarPose { Standing, Waving, Sitting, LyingBack, LyingFront, Curled }

public static class SarHumanBuilder
{
    static readonly Color[] SkinTones =
    {
        new Color(0.96f, 0.80f, 0.69f), new Color(0.87f, 0.67f, 0.52f), new Color(0.76f, 0.57f, 0.42f),
        new Color(0.55f, 0.38f, 0.26f), new Color(0.36f, 0.24f, 0.16f),
    };
    static readonly Color[] TopColors =
    {
        new Color(0.62f, 0.12f, 0.10f), new Color(0.85f, 0.42f, 0.08f), new Color(0.80f, 0.72f, 0.15f),
        new Color(0.12f, 0.24f, 0.52f), new Color(0.08f, 0.10f, 0.20f), new Color(0.25f, 0.32f, 0.20f),
        new Color(0.42f, 0.42f, 0.44f), new Color(0.08f, 0.08f, 0.08f), new Color(0.78f, 0.78f, 0.76f),
        new Color(0.40f, 0.16f, 0.45f), new Color(0.38f, 0.28f, 0.18f),
    };
    static readonly Color[] PantsColors =
    {
        new Color(0.15f, 0.22f, 0.38f), new Color(0.07f, 0.07f, 0.08f), new Color(0.50f, 0.44f, 0.32f),
        new Color(0.30f, 0.30f, 0.32f), new Color(0.20f, 0.22f, 0.15f),
    };
    static readonly Color[] HairColors =
    {
        new Color(0.05f, 0.04f, 0.03f), new Color(0.18f, 0.11f, 0.06f), new Color(0.35f, 0.22f, 0.10f),
        new Color(0.72f, 0.60f, 0.38f), new Color(0.58f, 0.58f, 0.58f),
    };

    // 먼지를 뒤집어쓴 느낌으로 색을 회색 쪽으로 섞는다
    static Color Dusty(Color c, float amount) => Color.Lerp(c, new Color(0.55f, 0.52f, 0.48f), amount);

    static void Limb(Transform joint, float len, float radius, Material m, string name) =>
        Part(PrimitiveType.Capsule, joint, new Vector3(0, -len / 2, 0), new Vector3(radius * 2, len / 2, radius * 2), m, name);

    // 누운 자세(LyingBack·LyingFront·Curled) 조난자 중 Mixamo 모델로 바꿀 비율.
    // 학습 데이터 생성 중에는 SarDatasetGenerator가 정하고, 평소 도시는 메뉴 SAR > Options > Mixamo People in City
    // (기본 꺼짐: 기본 도시 2024는 평가 기준이라 그대로 둠)
    public static float? MixamoShareOverride;
    const string MixamoPref = "SAR.MixamoInCity";
    const float DefaultMixamoShare = 0.5f;
    static float MixamoShare => MixamoShareOverride ?? (EditorPrefs.GetBool(MixamoPref, false) ? DefaultMixamoShare : 0f);

    [MenuItem("SAR/Options/Mixamo People in City")]
    static void ToggleMixamo() => EditorPrefs.SetBool(MixamoPref, !EditorPrefs.GetBool(MixamoPref, false));

    [MenuItem("SAR/Options/Mixamo People in City", true)]
    static bool ToggleMixamoCheck()
    {
        Menu.SetChecked("SAR/Options/Mixamo People in City", EditorPrefs.GetBool(MixamoPref, false));
        return true;
    }

    public static GameObject Build(int index, SarPose pose)
    {
        // 기본 도형 사람은 항상 만든다 (Rng를 같은 만큼 써서 도시의 나머지 배치가 Mixamo 사용 여부와 관계없이 같게)
        var person = BuildPrimitive(index, pose);
        bool lying = pose == SarPose.LyingBack || pose == SarPose.LyingFront || pose == SarPose.Curled;
        if (!lying || MixamoShare <= 0f || ExtraRng.NextDouble() >= MixamoShare || !SarMixamoHumans.Available(pose))
            return person;
        Object.DestroyImmediate(person);
        return BuildMixamo(index, pose, SarMixamoHumans.Pick(pose, ExtraRng));
    }

    static GameObject BuildMixamo(int index, SarPose pose, SarMixamoHumans.Sample sample)
    {
        var r = ExtraRng;
        int ti = r.Next(TopColors.Length), pi = r.Next(PantsColors.Length), dust = r.Next(3);
        // 서브메시 0 = 몸 표면 (옷 색), 나머지 = 관절 등 (바지 색)
        var mats = new Material[sample.mesh.subMeshCount];
        for (int k = 0; k < mats.Length; k++)
            mats[k] = k == 0 ? Mat($"Top{ti}_d{dust}", Dusty(TopColors[ti], dust * 0.2f), 0.15f)
                             : Mat($"Pants{pi}_d{dust}", Dusty(PantsColors[pi], dust * 0.2f), 0.1f);

        var root = new GameObject($"Person_{index:00}_{pose}_Mixamo");
        var body = new GameObject("Body");
        body.transform.SetParent(root.transform, false);
        body.AddComponent<MeshFilter>().sharedMesh = sample.mesh;
        body.AddComponent<MeshRenderer>().sharedMaterials = mats;
        body.AddComponent<MeshCollider>().sharedMesh = sample.mesh;   // 깊이 센서 광선이 실제 몸 모양에 맞게
        body.layer = SurvivorTracker.VictimLayer;
        body.transform.localScale = Vector3.one * (0.92f + (float)r.NextDouble() * 0.16f);
        return root;
    }

    static GameObject BuildPrimitive(int index, SarPose pose)
    {
        int si = Rng.Next(SkinTones.Length), ti = Rng.Next(TopColors.Length);
        int pi = Rng.Next(PantsColors.Length), hi = Rng.Next(HairColors.Length);
        int dust = Rng.Next(3);
        var skin = Mat($"Skin{si}", SkinTones[si], 0.3f);
        var top = Mat($"Top{ti}_d{dust}", Dusty(TopColors[ti], dust * 0.2f), 0.15f);
        var pants = Mat($"Pants{pi}_d{dust}", Dusty(PantsColors[pi], dust * 0.2f), 0.1f);
        var hair = Mat($"Hair{hi}", HairColors[hi], 0.25f);
        var shoe = Mat("Shoes", new Color(0.12f, 0.10f, 0.09f), 0.2f);
        bool shortSleeve = Chance(0.25f);

        var root = new GameObject($"Person_{index:00}_{pose}");
        var body = Joint("Body", root.transform, Vector3.zero);

        var hips = Joint("Hips", body, new Vector3(0, 0.92f, 0));
        Part(PrimitiveType.Sphere, hips, Vector3.zero, new Vector3(0.34f, 0.22f, 0.22f), pants, "Pelvis");
        var spine = Joint("Spine", hips, new Vector3(0, 0.05f, 0));
        Part(PrimitiveType.Capsule, spine, new Vector3(0, 0.26f, 0), new Vector3(0.38f, 0.27f, 0.23f), top, "Torso");
        Part(PrimitiveType.Capsule, spine, new Vector3(0, 0.56f, 0), new Vector3(0.09f, 0.06f, 0.09f), skin, "Neck");
        var head = Joint("Head", spine, new Vector3(0, 0.6f, 0));
        Part(PrimitiveType.Sphere, head, new Vector3(0, 0.11f, 0), new Vector3(0.2f, 0.24f, 0.22f), skin, "Face");
        Part(PrimitiveType.Sphere, head, new Vector3(0, 0.15f, -0.015f), new Vector3(0.215f, 0.2f, 0.225f), hair, "Hair");

        var arms = new Transform[2];
        var elbows = new Transform[2];
        for (int s = 0; s < 2; s++)
        {
            float side = s == 0 ? 1f : -1f;
            var sh = Joint(s == 0 ? "ShoulderR" : "ShoulderL", spine, new Vector3(0.2f * side, 0.48f, 0));
            Limb(sh, 0.3f, 0.06f, top, "UpperArm");
            var el = Joint("Elbow", sh, new Vector3(0, -0.3f, 0));
            Limb(el, 0.27f, 0.048f, shortSleeve ? skin : top, "ForeArm");
            Part(PrimitiveType.Sphere, el, new Vector3(0, -0.31f, 0), new Vector3(0.08f, 0.1f, 0.06f), skin, "Hand");
            sh.localRotation = Quaternion.Euler(Rand(-6, 6), 0, (8f + Rand(-3, 4)) * side);
            arms[s] = sh;
            elbows[s] = el;
        }

        var thighs = new Transform[2];
        var knees = new Transform[2];
        for (int s = 0; s < 2; s++)
        {
            float side = s == 0 ? 1f : -1f;
            var hip = Joint(s == 0 ? "HipR" : "HipL", hips, new Vector3(0.1f * side, -0.02f, 0));
            Limb(hip, 0.45f, 0.085f, pants, "Thigh");
            var knee = Joint("Knee", hip, new Vector3(0, -0.45f, 0));
            Limb(knee, 0.43f, 0.062f, pants, "Shin");
            Part(PrimitiveType.Cube, knee, new Vector3(0, -0.43f, 0.05f), new Vector3(0.1f, 0.07f, 0.25f), shoe, "Foot");
            thighs[s] = hip;
            knees[s] = knee;
        }

        switch (pose)
        {
            case SarPose.Standing:
                thighs[0].localRotation = Quaternion.Euler(Rand(-8, 8), 0, 2);
                thighs[1].localRotation = Quaternion.Euler(Rand(-8, 8), 0, -2);
                break;

            case SarPose.Waving:
                arms[0].localRotation = Quaternion.Euler(0, 0, Rand(140, 170));
                elbows[0].localRotation = Quaternion.Euler(0, 0, Rand(10, 30));
                if (Chance(0.5f))
                {
                    arms[1].localRotation = Quaternion.Euler(0, 0, -Rand(140, 170));
                    elbows[1].localRotation = Quaternion.Euler(0, 0, -Rand(10, 30));
                }
                break;

            case SarPose.Sitting: // 바닥에 주저앉아 무릎을 세움
                hips.localPosition = new Vector3(0, 0.13f, 0);
                spine.localRotation = Quaternion.Euler(-Rand(5, 20), 0, 0);
                head.localRotation = Quaternion.Euler(Rand(10, 35), 0, 0);   // 고개 숙임
                for (int s = 0; s < 2; s++)
                {
                    float side = s == 0 ? 1f : -1f;
                    thighs[s].localRotation = Quaternion.Euler(-Rand(100, 125), side * Rand(5, 15), 0);
                    knees[s].localRotation = Quaternion.Euler(Rand(95, 125), 0, 0);
                    arms[s].localRotation = Quaternion.Euler(-Rand(30, 60), 0, side * 12f);
                    elbows[s].localRotation = Quaternion.Euler(-Rand(30, 70), 0, 0);
                }
                break;

            case SarPose.LyingBack:
            case SarPose.LyingFront:
                for (int s = 0; s < 2; s++)
                {
                    float side = s == 0 ? 1f : -1f;
                    arms[s].localRotation = Quaternion.Euler(0, 0, side * Rand(10, 80));
                    thighs[s].localRotation = Quaternion.Euler(0, 0, side * Rand(3, 15));
                }
                body.localRotation = Quaternion.Euler(pose == SarPose.LyingBack ? -90f : 90f, 0, 0);
                body.localPosition = new Vector3(0, 0.13f, 0);
                break;

            case SarPose.Curled:
                for (int s = 0; s < 2; s++)
                {
                    thighs[s].localRotation = Quaternion.Euler(-Rand(50, 80), 0, 0);
                    knees[s].localRotation = Quaternion.Euler(Rand(70, 100), 0, 0);
                    arms[s].localRotation = Quaternion.Euler(-Rand(40, 70), 0, 0);
                    elbows[s].localRotation = Quaternion.Euler(-Rand(40, 80), 0, 0);
                }
                spine.localRotation = Quaternion.Euler(Rand(15, 30), 0, 0);
                body.localRotation = Quaternion.Euler(0, 0, 90f);
                body.localPosition = new Vector3(0.2f, 0.18f, 0);
                break;
        }

        body.localScale = Vector3.one * Rand(0.92f, 1.08f);

        // 깊이 센서 시뮬레이션용 충돌체 (Victim 레이어: 주행·지면 계산에서는 무시)
        foreach (var r in root.GetComponentsInChildren<Renderer>())
        {
            r.gameObject.AddComponent<BoxCollider>();
            r.gameObject.layer = SurvivorTracker.VictimLayer;
        }
        return root;
    }
}
