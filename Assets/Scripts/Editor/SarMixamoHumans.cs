// Mixamo에서 받은 사람 모델(FBX, With Skin)을 조난자로 쓴다.
//
// 애니메이션의 여러 시점 자세를 정지 메시로 구워(Assets/SARGenerated/Mixamo) 기본 도형 사람과 같은 방식으로 배치한다.
// → 마스크 라벨·충돌체(깊이 센서)·열화상·깔림 판 배치 코드를 바꾸지 않고 쓸 수 있음.
//
// FBX 넣는 곳: Assets/People/Mixamo/*.fbx  (Mixamo Download: Format "FBX for Unity", Skin "With Skin")
// 자세는 뼈 위치로 분류: 위를 봄 = LyingBack, 아래를 봄 = LyingFront, 옆으로 누움 = Curled.
// 몸통이 서 있는 자세(서 있음·앉음)는 쓰지 않는다: 구조대가 일으켜 세우는 동작(RescueCrew.StandUp)이
// 기본 도형 사람의 관절 이름에 맞춰져 있어서, 걸을 수 있는 자세는 기본 도형 사람만 쓴다.

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;
using Object = UnityEngine.Object;

public static class SarMixamoHumans
{
    public const string SourceDir = "Assets/People/Mixamo";
    const string BakeDir = SarBuildUtil.GenDir + "/Mixamo";
    const int SamplesPerClip = 16;
    const float Stature = 1.75f;   // 기본 도형 사람과 같은 키로 맞춤

    public class Sample
    {
        public Mesh mesh;
        public SarPose pose;
    }

    static List<Sample> _samples;

    public static bool Available(SarPose pose)
    {
        Load();
        return _samples.Any(s => s.pose == pose);
    }

    public static Sample Pick(SarPose pose, System.Random rng)
    {
        Load();
        var list = _samples.Where(s => s.pose == pose).ToList();
        return list.Count == 0 ? null : list[rng.Next(list.Count)];
    }

    [MenuItem("SAR/Mixamo: Rebake Poses")]
    static void RebakeMenu()
    {
        if (AssetDatabase.IsValidFolder(BakeDir)) AssetDatabase.DeleteAsset(BakeDir);
        _samples = null;
        Load();
        string counts = string.Join(", ", _samples.GroupBy(s => s.pose).Select(g => $"{g.Key} {g.Count()}"));
        Debug.Log($"[SAR] Mixamo 자세 {_samples.Count}개: {counts}  (다시 만든 도시부터 적용)");
    }

    // ───────────────────────── 구운 메시 불러오기 / 굽기 ─────────────────────────

    static void Load()
    {
        if (_samples != null) return;
        _samples = new List<Sample>();
        if (!AssetDatabase.IsValidFolder(SourceDir)) return;
        SarBuildUtil.EnsureFolder(BakeDir);

        foreach (string fbx in Directory.GetFiles(SourceDir, "*.fbx").Select(p => p.Replace('\\', '/')))
        {
            string key = Path.GetFileNameWithoutExtension(fbx).Replace("_", "");
            var baked = Directory.GetFiles(BakeDir, key + "__*.asset");
            // FBX가 구운 메시보다 새로우면 다시 굽기
            if (baked.Length > 0 && baked.Min(File.GetLastWriteTimeUtc) < File.GetLastWriteTimeUtc(fbx))
            {
                foreach (var b in baked) AssetDatabase.DeleteAsset(b.Replace('\\', '/'));
                baked = Array.Empty<string>();
            }
            if (baked.Length == 0)
            {
                Bake(fbx, key);
                baked = Directory.GetFiles(BakeDir, key + "__*.asset");
            }
            foreach (string b in baked.Select(p => p.Replace('\\', '/')))
            {
                var mesh = AssetDatabase.LoadAssetAtPath<Mesh>(b);
                string poseName = Path.GetFileNameWithoutExtension(b).Split('_').Last();
                if (mesh != null && Enum.TryParse(poseName, out SarPose pose))
                    _samples.Add(new Sample { mesh = mesh, pose = pose });
            }
        }
        if (_samples.Count > 0)
            Debug.Log($"[SAR] Mixamo 자세 {_samples.Count}개 불러옴 ({string.Join(", ", _samples.GroupBy(s => s.pose).Select(g => $"{g.Key} {g.Count()}"))})");
    }

    static void Bake(string fbx, string key)
    {
        // 뼈대·애니메이션이 Generic으로 들어와야 AnimationClip.SampleAnimation으로 자세를 잡을 수 있다
        if (AssetImporter.GetAtPath(fbx) is ModelImporter imp &&
            (imp.animationType != ModelImporterAnimationType.Generic || !imp.importAnimation))
        {
            imp.animationType = ModelImporterAnimationType.Generic;
            imp.importAnimation = true;
            imp.SaveAndReimport();
        }
        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(fbx);
        var clips = AssetDatabase.LoadAllAssetsAtPath(fbx).OfType<AnimationClip>()
            .Where(c => !c.name.StartsWith("__preview__")).ToList();
        if (prefab == null || clips.Count == 0) { Debug.LogWarning($"[SAR] {fbx}: 모델이나 애니메이션이 없습니다"); return; }

        var go = Object.Instantiate(prefab);
        go.hideFlags = HideFlags.HideAndDontSave;
        try
        {
            var smrs = go.GetComponentsInChildren<SkinnedMeshRenderer>();
            if (smrs.Length == 0) { Debug.LogWarning($"[SAR] {fbx}: 메시가 없습니다 (Mixamo에서 Skin: With Skin으로 받아야 함)"); return; }
            var bones = go.GetComponentsInChildren<Transform>();
            Transform Bone(string n) => bones.FirstOrDefault(t => t.name == n || t.name.EndsWith(":" + n));
            Transform hips = Bone("Hips"), head = Bone("Head"), armL = Bone("LeftArm"), armR = Bone("RightArm"),
                      footL = Bone("LeftFoot"), footR = Bone("RightFoot");
            if (new[] { hips, head, armL, armR, footL, footR }.Any(b => b == null))
            {
                Debug.LogWarning($"[SAR] {fbx}: Mixamo 뼈 이름(Hips, Head, LeftArm…)을 찾지 못했습니다");
                return;
            }

            // 가져온 그대로(T 자세)의 높이로 키를 맞춘다
            float tall = Combine(smrs, Matrix4x4.identity).bounds.size.y;
            float scale = tall > 0.3f ? Stature / tall : 1f;

            int idx = 0, skipped = 0;
            foreach (var clip in clips)
            for (int i = 0; i < SamplesPerClip; i++)
            {
                clip.SampleAnimation(go, clip.length * (i + 0.5f) / SamplesPerClip);
                var pose = Classify(hips.position, head.position, armL.position, armR.position);
                if (pose == null) { skipped++; continue; }

                // 발 → 머리 방향이 -z가 되게 (기본 도형 누운 사람과 같은 방향: 깔림 판이 하반신 위에 놓임)
                var feet = (footL.position + footR.position) / 2;
                var along = Vector3.ProjectOnPlane(head.position - feet, Vector3.up);
                var rot = along.sqrMagnitude > 1e-4f ? Quaternion.FromToRotation(along.normalized, Vector3.back) : Quaternion.identity;
                var m = Combine(smrs, Matrix4x4.Rotate(rot) * Matrix4x4.Translate(-new Vector3(feet.x, 0, feet.z)));

                // 바닥 = 가장 낮은 점, 키 맞춤
                float minY = m.bounds.min.y;
                var v = m.vertices;
                for (int k = 0; k < v.Length; k++) v[k] = new Vector3(v[k].x, v[k].y - minY, v[k].z) * scale;
                m.vertices = v;
                m.RecalculateBounds();
                m.name = $"{key}__{idx:00}_{pose}";
                AssetDatabase.CreateAsset(m, $"{BakeDir}/{m.name}.asset");
                idx++;
            }
            Debug.Log($"[SAR] {Path.GetFileName(fbx)}: 자세 {idx}개 구움 (서 있거나 앉은 자세 {skipped}개 제외)");
        }
        finally
        {
            Object.DestroyImmediate(go);
        }
    }

    /// <summary>몸통이 누워 있으면 얼굴 방향으로 자세 이름, 서 있으면 null.</summary>
    static SarPose? Classify(Vector3 hips, Vector3 head, Vector3 armL, Vector3 armR)
    {
        var up = (head - hips).normalized;
        if (up.y > 0.6f) return null;                       // 몸통이 세워져 있음 (서 있음·앉음)
        var right = (armR - armL).normalized;
        var front = Vector3.Cross(right, up).normalized;    // 몸의 정면 (T 자세에서 +z)
        if (front.y > 0.5f) return SarPose.LyingBack;
        if (front.y < -0.5f) return SarPose.LyingFront;
        return SarPose.Curled;                              // 옆으로 누움
    }

    /// <summary>현재 자세의 스킨 메시들을 한 메시로 (렌더러마다 서브메시 하나).</summary>
    static Mesh Combine(SkinnedMeshRenderer[] smrs, Matrix4x4 world)
    {
        var parts = new List<CombineInstance>();
        var temps = new List<Mesh>();
        foreach (var smr in smrs)
        {
            var baked = new Mesh();
            smr.BakeMesh(baked, true);   // 뼈 자세 + 렌더러 Transform의 크기 반영
            temps.Add(baked);
            var toWorld = Matrix4x4.TRS(smr.transform.position, smr.transform.rotation, Vector3.one);
            for (int s = 0; s < baked.subMeshCount; s++)
                parts.Add(new CombineInstance { mesh = baked, subMeshIndex = s, transform = world * toWorld });
        }
        var m = new Mesh { indexFormat = IndexFormat.UInt32 };
        m.CombineMeshes(parts.ToArray(), mergeSubMeshes: false, useMatrices: true);
        foreach (var t in temps) Object.DestroyImmediate(t);
        return m;
    }
}
