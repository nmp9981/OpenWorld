using System.Collections;
using System.Globalization;
using System.IO;
using UnityEngine;

/// <summary>
/// 시연 영상 녹화. 실행 인자 -demoRecord &lt;폴더&gt; 가 있을 때만 붙는다.
/// 정해진 장면 순서대로 OrbitCalculateView 를 조작하고, 프레임마다 화면(IMGUI 포함)을 JPG 로 저장한 뒤 끝나면 종료한다.
/// Time.captureFramerate 로 프레임 간격을 1/30 s 로 고정하므로, 녹화 속도와 상관없이 결과가 늘 같다.
/// 화면 숫자(오차·고각 등)는 자막에 직접 쓰지 않고 그때 계산된 결과에서 읽어 쓴다.
/// 영상 합치기: ffmpeg -framerate 30 -i frame_%05d.jpg -c:v libx264 -pix_fmt yuv420p demo.mp4
/// </summary>
[DefaultExecutionOrder(-100)]
public class OrbitDemoRecorder : MonoBehaviour
{
    const int Fps = 30;
    const float CameraYawRateDegPerSec = 4.0f;
    const float WideDistance = 20.0f;     // 지구 전체가 보이는 거리 (1 = 1000 km)
    const float FollowDistance = 13.0f;   // 통과 장면에서 위성을 따라갈 때
    const float DefaultPitchDeg = 20.0f;

    OrbitCalculateView view;
    string outputFolder;
    int frameIndex;
    float cameraYaw;
    float cameraPitch = DefaultPitchDeg;
    float cameraDistance = WideDistance;
    bool followSatellite;

    // 자막과 강조 상자
    string captionTitle = "";
    string captionBody = "";
    bool showCard;
    string cardTitle = "";
    string cardBody = "";
    Rect highlight;
    bool showHighlight;
    GUIStyle titleStyle;
    GUIStyle bodyStyle;
    GUIStyle cardTitleStyle;
    GUIStyle cardBodyStyle;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void AttachIfRequested()
    {
        string folder = CommandLineValue("-demoRecord");
        if (folder == null) return;

        OrbitCalculateView target = FindAnyObjectByType<OrbitCalculateView>();
        if (target == null)
        {
            Debug.LogError("[OrbitDemoRecorder] OrbitCalculateView 가 없는 장면이다");
            return;
        }
        OrbitDemoRecorder recorder = target.gameObject.AddComponent<OrbitDemoRecorder>();
        recorder.view = target;
        recorder.outputFolder = folder;
    }

    static string CommandLineValue(string name)
    {
        string[] args = System.Environment.GetCommandLineArgs();
        for (int i = 0; i < args.Length - 1; i++)
        {
            if (args[i] == name) return args[i + 1];
        }
        return null;
    }

    void Start()
    {
        Application.runInBackground = true;   // 녹화 중 다른 창을 눌러도 멈추지 않게
        Time.captureFramerate = Fps;
        Directory.CreateDirectory(outputFolder);
        cameraYaw = view.CameraYaw;
        Debug.Log("[OrbitDemoRecorder] 녹화 시작: 화면 " + Screen.width + "×" + Screen.height + ", " + Path.GetFullPath(outputFolder));
        StartCoroutine(Run());
    }

    // ───────────────────────── 장면 순서 ─────────────────────────

    IEnumerator Run()
    {
        yield return new WaitForEndOfFrame();   // 첫 계산(OrbitCalculateView.Start)이 끝난 뒤 시작
        OrbitPredictionModel p = view.Prediction;

        // 0. 제목
        view.Playing = false;
        SetCard("위성 궤도 예측·추적 시뮬레이터",
                "Unity 6 · C# (외부 수학 라이브러리 없음, double)\n궤도 전파 · 지상국 관측 · 배치 궤도결정 · EKF · 대기 항력 · SGP4\n검증 시험 95개, 판정 412줄 PASS");
        yield return Sweep(3.5, 0.0, 0.0);
        ClearCard();

        // 1. 궤도요소 → 24시간 예측
        SetCaption("1. 궤도요소 입력 → 24시간 궤도 예측",
                   "고도 400 km 원궤도, 경사각 51.6° · 2체 + J2 수치 전파(RK45)\n노란 점 = 위성, 하늘색 선 = 한 주기 예측 궤도, 빨간 점 = 지상국(36°N 127°E)");
        SetHighlight(InputPanelRect());
        PredictedPass first = p.Passes[0];
        yield return Sweep(7.0, 0.0, first.AosTime - 70.0);

        // 2. 지상국 통과
        SetCaption("2. 지상국 통과 예측 (AOS · TCA · LOS · 최대 고각)",
                   "통과 " + p.Passes.Count + "회 예측. 첫 통과 최대 고각 " + first.MaxElevationDeg.ToString("F1", CultureInfo.InvariantCulture)
                   + "°\n위성이 보이는 동안 지상국 시선을 초록 선으로 표시");
        SetHighlight(PassPanelRect());
        followSatellite = true;
        yield return Sweep(11.0, first.AosTime - 70.0, first.LosTime + 30.0);
        followSatellite = false;

        // 3. EKF 24시간
        EkfTrackingDemo ekf = view.Ekf;
        SetCaption("3. EKF 추적: 통과 중 합성 관측(거리 · 방위각 · 고각)으로 상태 갱신",
                   EkfSummary(ekf) + "\n주황 = 실제 위치 오차, 하늘색 = 필터의 3σ");
        SetHighlight(EkfPanelRect());
        yield return Sweep(7.0, first.LosTime + 30.0, p.EndTime);
        yield return Sweep(2.0, p.EndTime, p.EndTime);

        // 4. 배치 궤도결정 초기화
        view.useBatchInitialization = true;
        view.RecalculateFromFields();
        p = view.Prediction;
        ekf = view.Ekf;
        SetCaption("4. 첫 통과 배치 궤도결정(M4)으로 EKF 시작",
                   "관측 " + ekf.BatchMeasurementCount + "개, 가우스-뉴턴 " + ekf.BatchIterations + "회 → 위치 오차 "
                   + ekf.BatchPositionErrorM.ToString("F1", CultureInfo.InvariantCulture) + " m (3σ "
                   + ekf.BatchThreeSigmaM.ToString("F1", CultureInfo.InvariantCulture) + " m)\n" + EkfSummary(ekf));
        SetHighlight(EkfPanelRect());
        yield return Sweep(4.0, 0.0, p.EndTime);
        yield return Sweep(2.5, p.EndTime, p.EndTime);

        // 5. 대기 항력
        view.useBatchInitialization = false;
        view.useDrag = true;
        view.dragFilterModel = DragFilterModel.IgnoreDrag;
        view.RecalculateFromFields();
        p = view.Prediction;
        Vector3D shift = p.ComparisonMinusPrimaryRsw(p.ComparisonStates.Count - 1);
        SetCaption("5. 대기 항력 (M6 지수 대기, 탄도계수 B " + p.Input.BallisticCoefficient.ToString("0.###", CultureInfo.InvariantCulture) + " m²/kg)",
                   "24시간 뒤 항력 궤도는 항력 없는 궤도보다 진행 방향으로 " + (-shift.y).ToString("F2", CultureInfo.InvariantCulture)
                   + " km 뒤처진다\n(오른쪽 위 「무항력 − 항력」 줄, RSW 좌표)");
        SetHighlight(StatusPanelRect());
        yield return Sweep(2.0, 0.0, p.EndTime);
        yield return Sweep(2.5, p.EndTime, p.EndTime);

        DragFilterModel[] models = { DragFilterModel.IgnoreDrag, DragFilterModel.ProcessNoise, DragFilterModel.EstimateBallistic };
        string[] modelNames = { "F0 항력 모름", "F1 공정 잡음으로 흡수", "F2 탄도계수 B 함께 추정" };
        for (int m = 0; m < models.Length; m++)
        {
            view.dragFilterModel = models[m];
            view.RecalculateFromFields();
            p = view.Prediction;
            ekf = view.Ekf;
            string body = EkfSummary(ekf);
            if (models[m] == DragFilterModel.EstimateBallistic)
            {
                EkfEpoch last = ekf.Epochs[ekf.Epochs.Count - 1];
                body += "\nB 추정 " + last.BallisticEstimate.ToString("F6", CultureInfo.InvariantCulture) + " ± "
                        + last.BallisticSigma.ToString("F6", CultureInfo.InvariantCulture) + " (참값 "
                        + ekf.TrueBallistic.ToString("F6", CultureInfo.InvariantCulture) + ")";
            }
            else if (models[m] == DragFilterModel.IgnoreDrag)
            {
                body += "\n필터가 항력을 모르면 오차가 3σ 를 크게 넘는다";
            }
            else
            {
                body += "\n오차는 3σ 안에 들지만 3σ 가 넓어진다";
            }
            SetCaption("5. 항력이 있는 참값을 EKF 로 추적: " + modelNames[m], body);
            SetHighlight(EkfPanelRect());
            yield return Sweep(1.5, 0.0, p.EndTime);
            yield return Sweep(2.5, p.EndTime, p.EndTime);
        }

        // 6. 실제 위성 TLE
        view.useDrag = false;
        view.useTle = true;
        view.RecalculateFromFields();
        p = view.Prediction;
        PredictedPass best = p.Passes[0];
        for (int i = 1; i < p.Passes.Count; i++)
        {
            if (p.Passes[i].MaxElevationDeg > best.MaxElevationDeg) best = p.Passes[i];
        }
        SetCaption("6. 실제 위성 TLE (M7): " + p.Tle.Name + ", SGP4 전파",
                   "기점 " + p.UtcLabel(0.0, true) + " UTC · TEME → 지구 고정(GMST82)\n가장 높은 통과: TCA " + p.UtcLabel(best.TcaTime, true)
                   + " UTC, 최대 고각 " + best.MaxElevationDeg.ToString("F1", CultureInfo.InvariantCulture) + "°");
        SetHighlight(PassPanelRect());
        followSatellite = true;
        yield return Sweep(9.0, best.AosTime - 60.0, best.LosTime + 30.0);
        followSatellite = false;

        // 7. 끝
        SetCard("검증",
                "M0~M7 모듈 시험 + 시각화 통합 시험 VZ-01~10\n시험 95개, 판정 412줄 PASS\n화면 숫자는 검증 시험이 확인한 계산 결과와 같다\n보고서: docs/final-verification-report.pdf");
        ClearCaption();
        yield return Sweep(4.5, p.EndTime, p.EndTime);

        Time.captureFramerate = 0;
        Debug.Log("[OrbitDemoRecorder] 녹화 끝: " + frameIndex + "장, " + Path.GetFullPath(outputFolder));
        Application.Quit();
    }

    /// <summary>
    /// seconds 동안 화면 시각을 from 에서 to 로 고르게 옮기며 프레임마다 저장한다.
    /// 상태를 바꾼 뒤 그 프레임의 끝(그리기 완료)까지 기다렸다가 저장하므로, 화면과 시각이 늘 맞는다.
    /// </summary>
    IEnumerator Sweep(double seconds, double from, double to)
    {
        int frames = (int)(seconds * Fps + 0.5);
        double rate = (to - from) / seconds;
        view.timeScale = (float)rate;   // 화면의 배속 표시를 실제 진행 속도에 맞춘다
        for (int i = 0; i < frames; i++)
        {
            double fraction = frames > 1 ? (double)i / (frames - 1) : 1.0;
            view.SimTime = from + (to - from) * fraction;
            MoveCamera();
            yield return new WaitForEndOfFrame();
            SaveFrame();
        }
    }

    /// <summary>
    /// 평소에는 지구 둘레를 천천히 돈다. followSatellite 이면 위성이 화면 가운데 오도록 방향을 부드럽게 맞춘다.
    /// 카메라는 원점을 보며 위치 = 회전 × (0, 0, −거리) 이므로, 위성 방향 s 가 가운데 오려면
    /// pitch = asin(s.y), yaw = atan2(−s.x, −s.z) 이다.
    /// </summary>
    void MoveCamera()
    {
        const float Blend = 0.08f;   // 프레임마다 목표로 다가가는 비율
        float targetDistance = WideDistance;
        float targetPitch = DefaultPitchDeg;
        if (followSatellite)
        {
            Vector3 s = view.SatelliteWorldPosition.normalized;
            targetPitch = Mathf.Asin(s.y) * Mathf.Rad2Deg;
            float targetYaw = Mathf.Atan2(-s.x, -s.z) * Mathf.Rad2Deg;
            cameraYaw += Mathf.DeltaAngle(cameraYaw, targetYaw) * Blend;
            targetDistance = FollowDistance;
        }
        else
        {
            cameraYaw += CameraYawRateDegPerSec / Fps;
        }
        cameraPitch += (targetPitch - cameraPitch) * Blend;
        cameraDistance += (targetDistance - cameraDistance) * Blend;
        view.SetCamera(cameraYaw, cameraPitch, cameraDistance);
    }

    void SaveFrame()
    {
        Texture2D shot = ScreenCapture.CaptureScreenshotAsTexture();
        byte[] jpg = shot.EncodeToJPG(92);
        Destroy(shot);
        string path = Path.Combine(outputFolder, "frame_" + frameIndex.ToString("D5", CultureInfo.InvariantCulture) + ".jpg");
        File.WriteAllBytes(path, jpg);
        frameIndex++;
    }

    static string EkfSummary(EkfTrackingDemo ekf)
    {
        if (ekf.Epochs.Count == 0) return "관측 없음";
        EkfEpoch last = ekf.Epochs[ekf.Epochs.Count - 1];
        int exceed = 0;
        for (int i = 0; i < ekf.Epochs.Count; i++)
        {
            if (ekf.Epochs[i].PositionErrorM > ekf.Epochs[i].ThreeSigmaM) exceed++;
        }
        return "갱신 " + ekf.Epochs.Count + "회, 마지막 위치 오차 " + last.PositionErrorM.ToString("F1", CultureInfo.InvariantCulture)
               + " m (3σ " + last.ThreeSigmaM.ToString("F1", CultureInfo.InvariantCulture) + " m), 3σ 초과 " + exceed + "회";
    }

    // ───────────────────────── 자막 ─────────────────────────

    // 패널 위치는 OrbitCalculateView.OnGUI 와 같게 맞춘다
    Rect InputPanelRect()
    {
        if (view.useTle) return new Rect(10, 10, 560, 540);
        return new Rect(10, 10, 300, view.useDrag ? 730 : 660);
    }

    static Rect StatusPanelRect()
    {
        return new Rect(Screen.width - 390, 10, 380, 280);
    }

    static Rect PassPanelRect()
    {
        return new Rect(Screen.width - 390, 300, 380, 230);
    }

    static Rect EkfPanelRect()
    {
        return new Rect(10, Screen.height - 290, 620, 280);
    }

    void SetCaption(string title, string body)
    {
        captionTitle = title;
        captionBody = body;
    }

    void ClearCaption()
    {
        captionTitle = "";
        captionBody = "";
        showHighlight = false;
    }

    void SetHighlight(Rect area)
    {
        highlight = area;
        showHighlight = true;
    }

    void SetCard(string title, string body)
    {
        cardTitle = title;
        cardBody = body;
        showCard = true;
    }

    void ClearCard()
    {
        showCard = false;
    }

    void MakeStyles()
    {
        if (titleStyle != null) return;
        titleStyle = new GUIStyle(GUI.skin.label);
        titleStyle.fontSize = 26;
        titleStyle.fontStyle = FontStyle.Bold;
        titleStyle.normal.textColor = new Color(1.0f, 0.9f, 0.4f);
        bodyStyle = new GUIStyle(GUI.skin.label);
        bodyStyle.fontSize = 20;
        bodyStyle.normal.textColor = Color.white;
        cardTitleStyle = new GUIStyle(titleStyle);
        cardTitleStyle.fontSize = 44;
        cardTitleStyle.alignment = TextAnchor.MiddleCenter;
        cardBodyStyle = new GUIStyle(bodyStyle);
        cardBodyStyle.fontSize = 26;
        cardBodyStyle.alignment = TextAnchor.UpperCenter;
    }

    void OnGUI()
    {
        GUI.depth = -10;   // OrbitCalculateView 패널 위에 그린다
        MakeStyles();
        Color previous = GUI.color;

        if (showHighlight)
        {
            GUI.color = new Color(1.0f, 0.85f, 0.2f);
            float t = 3.0f;
            GUI.DrawTexture(new Rect(highlight.x - t, highlight.y - t, highlight.width + 2 * t, t), Texture2D.whiteTexture);
            GUI.DrawTexture(new Rect(highlight.x - t, highlight.yMax, highlight.width + 2 * t, t), Texture2D.whiteTexture);
            GUI.DrawTexture(new Rect(highlight.x - t, highlight.y, t, highlight.height), Texture2D.whiteTexture);
            GUI.DrawTexture(new Rect(highlight.xMax, highlight.y, t, highlight.height), Texture2D.whiteTexture);
        }

        if (captionTitle.Length > 0)
        {
            // 오른쪽 아래 빈 곳 (EKF 패널 오른쪽, 통과 표 아래)
            Rect box = new Rect(650, Screen.height - 150, Screen.width - 660, 140);
            GUI.color = new Color(0.0f, 0.0f, 0.0f, 0.75f);
            GUI.DrawTexture(box, Texture2D.whiteTexture);
            GUI.color = previous;
            GUI.Label(new Rect(box.x + 18, box.y + 10, box.width - 36, 40), captionTitle, titleStyle);
            GUI.Label(new Rect(box.x + 18, box.y + 52, box.width - 36, 90), captionBody, bodyStyle);
        }

        if (showCard)
        {
            GUI.color = new Color(0.0f, 0.0f, 0.0f, 0.8f);
            GUI.DrawTexture(new Rect(0, 0, Screen.width, Screen.height), Texture2D.whiteTexture);
            GUI.color = previous;
            float middle = Screen.height * 0.5f;
            GUI.Label(new Rect(0, middle - 140, Screen.width, 70), cardTitle, cardTitleStyle);
            GUI.Label(new Rect(0, middle - 40, Screen.width, 220), cardBody, cardBodyStyle);
        }
        GUI.color = previous;
    }
}
