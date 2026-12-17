using System;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEditor;
using UnityEngine;

/// <summary>
/// 지상국 표시가 지구 텍스처의 어느 좌표에 찍히는지 계산하는 진단 도구.
/// 메뉴: Tools/Orbit/지상국 텍스처 위치 진단 (Play 없이 실행).
///  지구 중심에서 지상국 방향으로 반직선을 쏘아 메시 삼각형과 만나는 점을 찾고(Möller–Trumbore),
///  그 점의 UV 를 무게중심 좌표로 보간해 텍스처 위도·경도로 바꾼다.
///  텍스처: u 0 → 1 = 경도 −180° → +180°, v 0 → 1 = 위도 −90° → +90° (Earth_4k.png).
/// 세 설정을 비교한다.
///  A. Unity 기본 구, 회전 0 (처음 화면)
///  B. Unity 기본 구, UV 원형 평균 자동 회전 (두 번째 화면)
///  C. EarthMesh, 회전 0 (지금)
/// 결과는 Console 과 임시 폴더의 CSV(기본 구 꼭짓점·UV)로 남긴다.
/// </summary>
public static class EarthTextureDiagnostics
{
    const double DegToRad = Math.PI / 180.0;
    const double RadToDeg = 180.0 / Math.PI;

    [MenuItem("Tools/Orbit/지상국 텍스처 위치 진단")]
    public static void Run()
    {
        double latDeg = 36.0, lonDeg = 127.0;
        OrbitCalculateView view = UnityEngine.Object.FindFirstObjectByType<OrbitCalculateView>();
        if (view != null)
        {
            latDeg = view.stationLatitudeDeg;
            lonDeg = view.stationLongitudeDeg;
        }

        // 지상국 방향 (ECEF → Unity 사상 (x, z, y)), OrbitCalculateView 와 같은 계산
        Vector3D ecef = GeodeticConverter.Wgs84ToEcef(new Geodetic(latDeg * DegToRad, lonDeg * DegToRad, 0.0));
        Vector3 direction = new Vector3((float)ecef.x, (float)ecef.z, (float)ecef.y).normalized;

        GameObject primitive = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        Mesh unitySphere = primitive.GetComponent<MeshFilter>().sharedMesh;
        UnityEngine.Object.DestroyImmediate(primitive);
        Mesh earthMesh = EarthMesh.Create(144, 72);

        float alpha = AutoAlignAngle(unitySphere);

        StringBuilder log = new StringBuilder();
        log.AppendLine("지상국 텍스처 위치 진단: 입력 위도 " + latDeg + "°, 경도 " + lonDeg + "° (WGS84 측지)");
        log.AppendLine("Unity 기본 구: 꼭짓점 " + unitySphere.vertexCount + "개, 삼각형 " + (unitySphere.triangles.Length / 3) + "개");
        log.AppendLine("B 의 자동 회전 α = " + alpha.ToString("F4", CultureInfo.InvariantCulture) + "°");
        log.AppendLine(Describe("A. 기본 구, 회전 0", unitySphere, 0.0f, direction, latDeg, lonDeg));
        log.AppendLine(Describe("B. 기본 구, 자동 회전", unitySphere, alpha, direction, latDeg, lonDeg));
        log.AppendLine(Describe("C. EarthMesh, 회전 0", earthMesh, 0.0f, direction, latDeg, lonDeg));
        log.AppendLine(LatitudeMappingSummary(unitySphere));

        string folder = Path.Combine(Path.GetTempPath(), "orbit_texture_diagnostics");
        Directory.CreateDirectory(folder);
        string csvPath = Path.Combine(folder, "unity_sphere_uv.csv");
        WriteMeshCsv(unitySphere, csvPath);
        string logPath = Path.Combine(folder, "diagnostics.txt");
        File.WriteAllText(logPath, log.ToString(), new UTF8Encoding(false));
        log.AppendLine("기록: " + logPath + ", " + csvPath);
        Debug.Log(log.ToString());
    }

    /// <summary>모델을 y 축으로 alpha 만큼 돌린 상태에서 방향 direction 이 텍스처의 어디에 닿는지</summary>
    static string Describe(string label, Mesh mesh, float alpha, Vector3 direction, double latDeg, double lonDeg)
    {
        // 모델 회전의 역을 방향에 적용해 메시 좌표로 옮긴다
        Vector3 local = Quaternion.Inverse(Quaternion.Euler(0.0f, alpha, 0.0f)) * direction;
        Vector2 uv;
        if (!Intersect(mesh, local, out uv)) return label + ": 교차점을 찾지 못했다";

        double texLat = uv.y * 180.0 - 90.0;
        double texLon = uv.x * 360.0 - 180.0;
        double dLat = texLat - latDeg;
        double dLon = WrapDeg(texLon - lonDeg);
        // 구면 거리 (반지름 6371 km, 하버사인)
        double p1 = latDeg * DegToRad, p2 = texLat * DegToRad;
        double h = Math.Pow(Math.Sin((p2 - p1) / 2.0), 2) + Math.Cos(p1) * Math.Cos(p2) * Math.Pow(Math.Sin(dLon * DegToRad / 2.0), 2);
        double km = 2.0 * 6371.0 * Math.Asin(Math.Sqrt(h));
        return label + ": 텍스처 위도 " + texLat.ToString("F3", CultureInfo.InvariantCulture)
               + "°, 경도 " + texLon.ToString("F3", CultureInfo.InvariantCulture)
               + "° (차이 위도 " + dLat.ToString("+0.000;-0.000", CultureInfo.InvariantCulture)
               + "°, 경도 " + dLon.ToString("+0.000;-0.000", CultureInfo.InvariantCulture)
               + "°, 거리 " + km.ToString("F1", CultureInfo.InvariantCulture) + " km)";
    }

    static double WrapDeg(double d)
    {
        while (d > 180.0) d -= 360.0;
        while (d < -180.0) d += 360.0;
        return d;
    }

    /// <summary>원점에서 dir 방향 반직선과 메시의 첫 교차점 UV (Möller–Trumbore, 양면)</summary>
    static bool Intersect(Mesh mesh, Vector3 dir, out Vector2 uv)
    {
        Vector3[] v = mesh.vertices;
        Vector2[] t = mesh.uv;
        int[] tri = mesh.triangles;
        double best = double.MaxValue;
        uv = Vector2.zero;
        bool found = false;
        for (int i = 0; i < tri.Length; i += 3)
        {
            Vector3 a = v[tri[i]], b = v[tri[i + 1]], c = v[tri[i + 2]];
            Vector3 e1 = b - a, e2 = c - a;
            Vector3 p = Vector3.Cross(dir, e2);
            float det = Vector3.Dot(e1, p);
            if (Mathf.Abs(det) < 1e-12f) continue;
            float inv = 1.0f / det;
            Vector3 s = -a;   // 반직선 시작점 = 원점
            float bu = Vector3.Dot(s, p) * inv;
            if (bu < -1e-6f || bu > 1.0f + 1e-6f) continue;
            Vector3 q = Vector3.Cross(s, e1);
            float bv = Vector3.Dot(dir, q) * inv;
            if (bv < -1e-6f || bu + bv > 1.0f + 1e-6f) continue;
            float dist = Vector3.Dot(e2, q) * inv;
            if (dist <= 0.0f || dist >= best) continue;
            best = dist;
            uv = t[tri[i]] * (1.0f - bu - bv) + t[tri[i + 1]] * bu + t[tri[i + 2]] * bv;
            found = true;
        }
        return found;
    }

    /// <summary>OrbitCalculateView 의 예전 자동 정렬(12-17)과 같은 계산: α = 원형평균(φ − L(u))</summary>
    static float AutoAlignAngle(Mesh mesh)
    {
        Vector3[] vertices = mesh.vertices;
        Vector2[] uvs = mesh.uv;
        double sumSin = 0.0, sumCos = 0.0;
        for (int i = 0; i < vertices.Length; i++)
        {
            Vector3 v = vertices[i].normalized;
            if (Math.Abs(v.y) > 0.8) continue;
            if (uvs[i].x < 0.01f || uvs[i].x > 0.99f) continue;
            double phi = Math.Atan2(v.z, v.x);
            double textureLon = (uvs[i].x * 360.0 - 180.0) * DegToRad;
            sumSin += Math.Sin(phi - textureLon);
            sumCos += Math.Cos(phi - textureLon);
        }
        return (float)(Math.Atan2(sumSin, sumCos) * RadToDeg);
    }

    /// <summary>기본 구 꼭짓점의 실제 위도 asin(y/|v|) 와 UV 가 뜻하는 위도 (v·180 − 90) 의 차이 요약</summary>
    static string LatitudeMappingSummary(Mesh mesh)
    {
        Vector3[] vertices = mesh.vertices;
        Vector2[] uvs = mesh.uv;
        double maxAbs = 0.0, atLat = 0.0;
        for (int i = 0; i < vertices.Length; i++)
        {
            Vector3 n = vertices[i].normalized;
            double meshLat = Math.Asin(Mathf.Clamp(n.y, -1.0f, 1.0f)) * RadToDeg;
            double uvLat = uvs[i].y * 180.0 - 90.0;
            double d = uvLat - meshLat;
            if (Math.Abs(d) > maxAbs)
            {
                maxAbs = Math.Abs(d);
                atLat = meshLat;
            }
        }
        return "기본 구 위도 사상: |UV 위도 − 꼭짓점 위도| 최대 " + maxAbs.ToString("F3", CultureInfo.InvariantCulture)
               + "° (꼭짓점 위도 " + atLat.ToString("F2", CultureInfo.InvariantCulture) + "°)";
    }

    static void WriteMeshCsv(Mesh mesh, string path)
    {
        Vector3[] v = mesh.vertices;
        Vector2[] t = mesh.uv;
        StringBuilder sb = new StringBuilder();
        sb.AppendLine("index,x,y,z,u,v");
        for (int i = 0; i < v.Length; i++)
        {
            sb.AppendLine(i + "," + v[i].x.ToString("R", CultureInfo.InvariantCulture) + "," + v[i].y.ToString("R", CultureInfo.InvariantCulture)
                          + "," + v[i].z.ToString("R", CultureInfo.InvariantCulture) + "," + t[i].x.ToString("R", CultureInfo.InvariantCulture)
                          + "," + t[i].y.ToString("R", CultureInfo.InvariantCulture));
        }
        sb.AppendLine("triangles");
        int[] tri = mesh.triangles;
        for (int i = 0; i < tri.Length; i += 3) sb.AppendLine(tri[i] + "," + tri[i + 1] + "," + tri[i + 2]);
        File.WriteAllText(path, sb.ToString(), new UTF8Encoding(false));
    }
}
