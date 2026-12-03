// 로봇용 장애물 지도(1 m 격자)와 길찾기.
//   - 시작 시 각 칸에 로봇 크기 상자를 놓아 충돌을 검사 (높이 yLow~yHigh: 낮은 잔해는 넘어갈 수 있음)
//   - 조난자 주변은 밟지 않도록 막음
//   - BFS로 현재 위치에서 모든 칸까지 거리 계산 → 가장 가까운 미방문 탐색 지점 선택·경로 생성

using System.Collections.Generic;
using UnityEngine;

public class NavGrid
{
    public readonly Vector2 min;
    public readonly float cell;
    public readonly int w, h;
    public readonly bool[] free;

    int[] _dist, _parent;

    NavGrid(Vector2 min, float cell, int w, int h)
    {
        this.min = min; this.cell = cell; this.w = w; this.h = h;
        free = new bool[w * h];
    }

    public static NavGrid Build(Vector2 min, Vector2 max, float cell, float robotRadius, float yLow, float yHigh,
                                Transform people, float peopleMargin)
    {
        int w = Mathf.CeilToInt((max.x - min.x) / cell), h = Mathf.CeilToInt((max.y - min.y) / cell);
        var g = new NavGrid(min, cell, w, h);
        var half = new Vector3(robotRadius, (yHigh - yLow) * 0.5f, robotRadius);
        float yc = (yLow + yHigh) * 0.5f;
        for (int z = 0; z < h; z++)
        for (int x = 0; x < w; x++)
        {
            var c = g.Center(x, z);
            g.free[x + z * w] = !Physics.CheckBox(new Vector3(c.x, yc, c.z), half, Quaternion.identity, ~0, QueryTriggerInteraction.Ignore);
        }

        // 조난자는 콜라이더가 없으므로 위치로 막는다 (실제 로봇이라면 근접 센서 역할)
        if (people != null)
            foreach (Transform p in people)
            {
                var b = new Bounds(p.position, Vector3.zero);
                foreach (var r in p.GetComponentsInChildren<Renderer>()) b.Encapsulate(r.bounds);
                b.Expand(new Vector3(peopleMargin * 2, 0, peopleMargin * 2));
                var a = g.CellOf(b.min); var e = g.CellOf(b.max);
                for (int z = Mathf.Max(0, a.y); z <= Mathf.Min(h - 1, e.y); z++)
                for (int x = Mathf.Max(0, a.x); x <= Mathf.Min(w - 1, e.x); x++)
                    g.free[x + z * w] = false;
            }
        return g;
    }

    public Vector3 Center(int x, int z) => new Vector3(min.x + (x + 0.5f) * cell, 0, min.y + (z + 0.5f) * cell);
    public Vector2Int CellOf(Vector3 p) => new Vector2Int(Mathf.FloorToInt((p.x - min.x) / cell), Mathf.FloorToInt((p.z - min.y) / cell));
    public bool In(int x, int z) => x >= 0 && z >= 0 && x < w && z < h;
    public bool Free(int x, int z) => In(x, z) && free[x + z * w];
    public bool Free(Vector2Int c) => Free(c.x, c.y);

    /// <summary>가장 가까운 빈 칸 (반경 r칸 안에서).</summary>
    public bool NearestFree(Vector2Int c, int r, out Vector2Int found)
    {
        for (int k = 0; k <= r; k++)
        for (int dz = -k; dz <= k; dz++)
        for (int dx = -k; dx <= k; dx++)
        {
            if (Mathf.Max(Mathf.Abs(dx), Mathf.Abs(dz)) != k) continue;
            if (Free(c.x + dx, c.y + dz)) { found = new Vector2Int(c.x + dx, c.y + dz); return true; }
        }
        found = c;
        return false;
    }

    static readonly int[] DX = { 1, -1, 0, 0, 1, 1, -1, -1 };
    static readonly int[] DZ = { 0, 0, 1, -1, 1, -1, 1, -1 };

    /// <summary>start에서 모든 칸까지의 거리(칸 수, 도달 불가 = -1). 대각 이동은 양옆이 비어 있을 때만.</summary>
    public int[] Flood(Vector2Int start)
    {
        int n = w * h;
        if (_dist == null) { _dist = new int[n]; _parent = new int[n]; }
        for (int i = 0; i < n; i++) { _dist[i] = -1; _parent[i] = -1; }
        if (!Free(start)) return _dist;

        var q = new Queue<int>();
        int s = start.x + start.y * w;
        _dist[s] = 0;
        q.Enqueue(s);
        while (q.Count > 0)
        {
            int cur = q.Dequeue();
            int cx = cur % w, cz = cur / w;
            for (int k = 0; k < 8; k++)
            {
                int nx = cx + DX[k], nz = cz + DZ[k];
                if (!Free(nx, nz)) continue;
                if (k >= 4 && (!Free(cx + DX[k], cz) || !Free(cx, cz + DZ[k]))) continue;
                int ni = nx + nz * w;
                if (_dist[ni] >= 0) continue;
                _dist[ni] = _dist[cur] + 1;
                _parent[ni] = cur;
                q.Enqueue(ni);
            }
        }
        return _dist;
    }

    /// <summary>
    /// from → to 근처(반경 r칸 안에서 to에 가장 가까운 도달 가능 칸)까지 경로 (월드 좌표, 구조대원용).
    /// 로봇의 Flood 결과를 덮어쓰지 않도록 배열을 따로 쓴다.
    /// </summary>
    public List<Vector3> FindPath(Vector3 from, Vector3 to, int r)
    {
        var path = new List<Vector3>();
        var s = CellOf(from);
        if (!NearestFree(s, 6, out s)) return path;

        int n = w * h;
        var dist = new int[n];
        var parent = new int[n];
        for (int i = 0; i < n; i++) { dist[i] = -1; parent[i] = -1; }
        var q = new Queue<int>();
        int si = s.x + s.y * w;
        dist[si] = 0;
        q.Enqueue(si);
        while (q.Count > 0)
        {
            int cur = q.Dequeue();
            int cx = cur % w, cz = cur / w;
            for (int k = 0; k < 8; k++)
            {
                int nx = cx + DX[k], nz = cz + DZ[k];
                if (!Free(nx, nz)) continue;
                if (k >= 4 && (!Free(cx + DX[k], cz) || !Free(cx, cz + DZ[k]))) continue;
                int ni = nx + nz * w;
                if (dist[ni] >= 0) continue;
                dist[ni] = dist[cur] + 1;
                parent[ni] = cur;
                q.Enqueue(ni);
            }
        }

        var tc = CellOf(to);
        var flatTo = new Vector3(to.x, 0, to.z);
        int best = -1;
        float bestD = float.MaxValue;
        for (int dz = -r; dz <= r; dz++)
        for (int dx = -r; dx <= r; dx++)
        {
            int x = tc.x + dx, z = tc.y + dz;
            if (!In(x, z) || dist[x + z * w] < 0) continue;
            float d = (Center(x, z) - flatTo).magnitude;
            if (d < bestD) { bestD = d; best = x + z * w; }
        }
        for (int i = best; i >= 0; i = parent[i]) path.Add(Center(i % w, i / w));
        path.Reverse();
        return path;
    }

    /// <summary>직전 Flood의 시작점에서 goal까지 경로 (월드 좌표).</summary>
    public List<Vector3> PathTo(Vector2Int goal)
    {
        var path = new List<Vector3>();
        int i = goal.x + goal.y * w;
        if (_dist == null || _dist[i] < 0) return path;
        while (i >= 0)
        {
            path.Add(Center(i % w, i / w));
            i = _parent[i];
        }
        path.Reverse();
        return path;
    }

    public Texture2D ToTexture(Color blocked)
    {
        var tex = new Texture2D(w, h, TextureFormat.RGBA32, false) { filterMode = FilterMode.Point };
        var px = new Color32[w * h];
        Color32 b = blocked, f = new Color32(0, 0, 0, 0);
        for (int i = 0; i < px.Length; i++) px[i] = free[i] ? f : b;
        tex.SetPixels32(px);
        tex.Apply();
        return tex;
    }
}
