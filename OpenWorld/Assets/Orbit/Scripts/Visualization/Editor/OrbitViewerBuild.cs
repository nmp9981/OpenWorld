using System;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEngine;

/// <summary>
/// 궤도 예측 시각화(OrbitCalculate 장면) 하나만 담은 Windows 실행 파일을 만든다.
/// 빌드 설정(EditorBuildSettings)의 장면 목록은 건드리지 않고, 장면 경로를 직접 넘긴다.
/// 제품 이름은 빌드하는 동안만 「OrbitViewer」로 바꾸고 끝나면 되돌린다 (창 제목과 저장 폴더 이름).
///
/// 메뉴: Orbit → Build Orbit Viewer (Windows)
/// 배치 실행:
///   Unity.exe -batchmode -quit -projectPath &lt;프로젝트&gt; -executeMethod OrbitViewerBuild.BuildWindows -buildOutput &lt;폴더&gt;
/// -buildOutput 을 주지 않으면 프로젝트 폴더의 Builds/OrbitViewer 에 만든다.
/// </summary>
public static class OrbitViewerBuild
{
    const string ScenePath = "Assets/Orbit/Scene/OrbitCalculate.unity";
    const string ExeName = "OrbitViewer.exe";
    const string ProductName = "OrbitViewer";

    [MenuItem("Orbit/Build Orbit Viewer (Windows)")]
    public static void BuildWindows()
    {
        string outputDir = ArgumentValue("-buildOutput");
        if (string.IsNullOrEmpty(outputDir))
        {
            outputDir = System.IO.Path.Combine(System.IO.Directory.GetParent(Application.dataPath).FullName, "Builds", "OrbitViewer");
        }

        BuildPlayerOptions options = new BuildPlayerOptions();
        options.scenes = new[] { ScenePath };
        options.locationPathName = System.IO.Path.Combine(outputDir, ExeName);
        options.target = BuildTarget.StandaloneWindows64;
        options.options = BuildOptions.None;

        string oldProductName = PlayerSettings.productName;
        PlayerSettings.productName = ProductName;
        BuildReport report;
        try
        {
            report = BuildPipeline.BuildPlayer(options);
        }
        finally
        {
            PlayerSettings.productName = oldProductName;
        }

        BuildSummary summary = report.summary;
        Debug.Log("OrbitViewer 빌드 결과: " + summary.result + ", 크기 " + (summary.totalSize / (1024 * 1024)) + " MB, 오류 "
                  + summary.totalErrors + "개, 경고 " + summary.totalWarnings + "개, 위치 " + options.locationPathName);
        if (Application.isBatchMode)
        {
            EditorApplication.Exit(summary.result == BuildResult.Succeeded ? 0 : 1);
        }
    }

    /// <summary>명령줄에서 name 다음 인자를 돌려준다. 없으면 null</summary>
    static string ArgumentValue(string name)
    {
        string[] args = Environment.GetCommandLineArgs();
        for (int i = 0; i < args.Length - 1; i++)
        {
            if (args[i] == name) return args[i + 1];
        }
        return null;
    }
}
