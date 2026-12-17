using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>
/// 지금 열린 장면에 OrbitCalculateView 를 붙인 GameObject 를 만든다.
/// 메뉴: Tools/Orbit/궤도 예측 시각화 추가. 이미 있으면 그것을 선택만 한다.
/// </summary>
public static class OrbitCalculateSceneSetup
{
    const string EarthMaterialPath = "Assets/Planets of the Solar System 3D/Materials/URP_Earth_2k.mat";

    [MenuItem("Tools/Orbit/궤도 예측 시각화 추가")]
    public static void AddToOpenScene()
    {
        OrbitCalculateView existing = Object.FindFirstObjectByType<OrbitCalculateView>();
        if (existing != null)
        {
            Selection.activeGameObject = existing.gameObject;
            Debug.Log("OrbitCalculateView 가 이미 있다: " + existing.gameObject.name);
            return;
        }

        GameObject go = new GameObject("Orbit Calculate");
        OrbitCalculateView view = go.AddComponent<OrbitCalculateView>();
        view.earthMaterial = AssetDatabase.LoadAssetAtPath<Material>(EarthMaterialPath);
        if (view.earthMaterial == null) Debug.LogWarning("지구 재질을 찾지 못했다: " + EarthMaterialPath + " (단색 구로 표시)");

        Undo.RegisterCreatedObjectUndo(go, "궤도 예측 시각화 추가");
        Selection.activeGameObject = go;
        EditorSceneManager.MarkSceneDirty(go.scene);
        Debug.Log("Orbit Calculate 를 만들었다. 장면을 저장한 뒤 Play 로 실행한다.");
    }
}
