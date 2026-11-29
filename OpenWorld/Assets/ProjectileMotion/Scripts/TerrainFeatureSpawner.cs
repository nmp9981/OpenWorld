using UnityEngine;

/// <summary>
/// +x 방향으로 10 m 마다 지형지물을 배치한다.
/// 원점에서의 거리를 30 으로 나눈 나머지가 0 이면 바위(크기 2 m), 아니면 나무(높이 4 m).
/// prefab 은 Resources/TerrainFeatures 에서 불러온다.
/// </summary>
public class TerrainFeatureSpawner : MonoBehaviour
{
    private const string RockPath = "TerrainFeatures/Rock";
    private const string TreePath = "TerrainFeatures/Tree";

    [SerializeField] private float originX = 0f;      // 거리 0 m 기준 x (공 발사 위치)
    [SerializeField] private float groundY = 0f;      // 바닥 높이
    [SerializeField] private int interval = 10;       // 배치 간격 (m)
    [SerializeField] private int maxDistance = 1000;  // 마지막 배치 거리 (m)
    [SerializeField] private int rockModulo = 30;     // 이 값으로 나눈 나머지가 0 이면 바위
    [SerializeField] private float zOffset = 3f;      // 공 궤적(z=0) 뒤쪽으로 비켜 둔다

    private void Start()
    {
        var rockPrefab = Resources.Load<GameObject>(RockPath);
        var treePrefab = Resources.Load<GameObject>(TreePath);
        if (rockPrefab == null || treePrefab == null)
        {
            Debug.LogError("[ProjectileMotion] 지형지물 prefab 이 없습니다. Tools/ProjectileMotion/Build Scene 을 실행하세요.");
            return;
        }

        // 0 m 는 발사 위치라 비워 두고 10 m 부터 둔다.
        for (int d = interval; d <= maxDistance; d += interval)
        {
            bool isRock = d % rockModulo == 0;
            var prefab = isRock ? rockPrefab : treePrefab;
            var pos = new Vector3(originX + d, groundY, zOffset);
            var go = Instantiate(prefab, pos, Quaternion.identity, transform);
            go.name = (isRock ? "Rock_" : "Tree_") + d + "m";
        }
    }
}
