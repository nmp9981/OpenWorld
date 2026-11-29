using UnityEngine;

/// <summary>
/// +x 방향으로 10 m 마다 지형지물을 배치한다.
/// 원점에서의 거리를 30 으로 나눈 나머지가 0 이면 바위(지름 3 m), 아니면 나무(높이 15~20 m 난수).
/// prefab 은 Resources/TerrainFeatures 에서 불러온다. 나무 prefab 은 높이 4 m 기준으로 만들어져 있어
/// 원하는 높이 / 4 배로 균등 확대한다.
/// </summary>
public class TerrainFeatureSpawner : MonoBehaviour
{
    private const string RockPath = "TerrainFeatures/Rock";
    private const string TreePath = "TerrainFeatures/Tree";
    private const double TreePrefabHeight = 4.0;   // Tree.prefab 의 높이 (m)

    [SerializeField] private float originX = 0f;      // 거리 0 m 기준 x (공 발사 위치)
    [SerializeField] private float groundY = 0f;      // 바닥 높이
    [SerializeField] private int interval = 10;       // 배치 간격 (m)
    [SerializeField] private int maxDistance = 1000;  // 마지막 배치 거리 (m)
    [SerializeField] private int rockModulo = 30;     // 이 값으로 나눈 나머지가 0 이면 바위
    [SerializeField] private float zOffset = 6f;      // 공 궤적(z=0) 뒤쪽으로 비켜 둔다(20 m 나무 잎 반지름 3.75 m 보다 멀리)

    [Header("Tree")]
    [SerializeField] private float treeMinHeight = 15f;
    [SerializeField] private float treeMaxHeight = 20f;
    [SerializeField] private ulong seed = 0;          // 0 이면 실행할 때마다 다른 높이, 그 밖은 같은 높이 재현

    private void Start()
    {
        var rockPrefab = Resources.Load<GameObject>(RockPath);
        var treePrefab = Resources.Load<GameObject>(TreePath);
        if (rockPrefab == null || treePrefab == null)
        {
            Debug.LogError("[ProjectileMotion] 지형지물 prefab 이 없습니다. Tools/ProjectileMotion/Build Scene 을 실행하세요.");
            return;
        }

        RandomD rng = seed == 0 ? RandomD.CreateFromTime() : new RandomD(seed);

        // 0 m 는 발사 위치라 비워 두고 10 m 부터 둔다.
        for (int d = interval; d <= maxDistance; d += interval)
        {
            var pos = new Vector3(originX + d, groundY, zOffset);

            if (d % rockModulo == 0)
            {
                var rock = Instantiate(rockPrefab, pos, Quaternion.identity, transform);
                rock.name = "Rock_" + d + "m";
                continue;
            }

            double height = rng.Range((double)treeMinHeight, (double)treeMaxHeight);
            var tree = Instantiate(treePrefab, pos, Quaternion.identity, transform);
            tree.transform.localScale = Vector3.one * (float)(height / TreePrefabHeight);
            tree.name = "Tree_" + d + "m_" + MathUtility.Round(height, 1).ToString("F1") + "h";
        }
    }
}
