using UnityEngine;

/// <summary>
/// 정거원통(위도·경도 등간격) 지도 텍스처에 맞춘 지구 메시 (지름 1, 중심 원점).
///  꼭짓점: 위도 φ, 경도 λ 에서 (cos φ cos λ, sin φ, cos φ sin λ) × 0.5
///   → OrbitCalculateView.ToUnity 의 사상 (ECEF x, y, z) → (x, z, y) 과 같은 뜻이라, 메시 경도 = ECEF 경도.
///  UV: u = (λ + 180°) / 360°, v = (φ + 90°) / 180°
///   → Earth_4k.png (왼쪽 끝 = 경도 −180°, 가운데 = 그리니치, 위 = 북극) 과 그대로 맞는다.
/// Unity 기본 구는 UV 배치를 알 수 없어(경도 시작점과 위도 간격) 쓰지 않는다.
/// </summary>
public static class EarthMesh
{
    /// <param name="lonSegments">경도 방향 칸 수</param>
    /// <param name="latSegments">위도 방향 칸 수</param>
    public static Mesh Create(int lonSegments, int latSegments)
    {
        int columns = lonSegments + 1;   // 경도 −180° 와 +180° 에 꼭짓점을 따로 두어 UV 이음매를 만든다
        int rows = latSegments + 1;
        Vector3[] vertices = new Vector3[columns * rows];
        Vector3[] normals = new Vector3[vertices.Length];
        Vector2[] uvs = new Vector2[vertices.Length];

        for (int row = 0; row < rows; row++)
        {
            double v = (double)row / latSegments;
            double lat = (v - 0.5) * System.Math.PI;            // −π/2 ~ π/2
            for (int col = 0; col < columns; col++)
            {
                double u = (double)col / lonSegments;
                double lon = (u - 0.5) * 2.0 * System.Math.PI;  // −π ~ π
                Vector3 direction = new Vector3(
                    (float)(System.Math.Cos(lat) * System.Math.Cos(lon)),
                    (float)System.Math.Sin(lat),
                    (float)(System.Math.Cos(lat) * System.Math.Sin(lon)));
                int index = row * columns + col;
                vertices[index] = direction * 0.5f;
                normals[index] = direction;
                uvs[index] = new Vector2((float)u, (float)v);
            }
        }

        // 칸마다 삼각형 두 개. 면이 바깥을 보도록 감는 방향을 꼭짓점 위치로 확인해 정한다
        // (Unity 는 시계 방향이 앞면이고, 그때 Cross(b − a, c − a) 가 앞쪽을 가리킨다)
        int[] triangles = new int[lonSegments * latSegments * 6];
        int t = 0;
        for (int row = 0; row < latSegments; row++)
        {
            for (int col = 0; col < lonSegments; col++)
            {
                int a = row * columns + col;
                int b = a + 1;
                int c = a + columns;
                int d = c + 1;
                t = AddTriangle(triangles, t, vertices, a, c, b);
                t = AddTriangle(triangles, t, vertices, b, c, d);
            }
        }

        Mesh mesh = new Mesh();
        mesh.name = "Earth (equirectangular UV)";
        mesh.vertices = vertices;
        mesh.normals = normals;
        mesh.uv = uvs;
        mesh.triangles = triangles;
        mesh.RecalculateBounds();
        mesh.RecalculateTangents();
        return mesh;
    }

    /// <summary>삼각형 (i0, i1, i2) 를 바깥이 앞면이 되는 순서로 넣는다</summary>
    static int AddTriangle(int[] triangles, int t, Vector3[] vertices, int i0, int i1, int i2)
    {
        Vector3 p0 = vertices[i0];
        Vector3 p1 = vertices[i1];
        Vector3 p2 = vertices[i2];
        Vector3 facing = Vector3.Cross(p1 - p0, p2 - p0);
        Vector3 center = (p0 + p1 + p2) / 3.0f;
        triangles[t] = i0;
        if (Vector3.Dot(facing, center) >= 0.0f)
        {
            triangles[t + 1] = i1;
            triangles[t + 2] = i2;
        }
        else
        {
            triangles[t + 1] = i2;
            triangles[t + 2] = i1;
        }
        return t + 3;
    }
}
