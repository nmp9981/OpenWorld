using System;
using System.Globalization;
using UnityEngine;

/// <summary>
/// OrbitCalculate 장면의 시각화. 빈 GameObject 에 붙이면 지구·궤도·위성·지상국을 스스로 만든다.
///  - 계산: OrbitPredictionModel (궤도 전파·통과 예측), EkfTrackingDemo (EKF 추적 시연)
///  - 입력 방식: 궤도요소(t = 0 의 요소) 또는 TLE(SGP4, 시각 0 = TLE 기점 UTC). TLE 모드에서는 같은 기점 상태의
///    수치 전파(2체 + J2) 궤도를 분홍 선으로 함께 그리고 SGP4 와의 차이를 RSW 로 보여 준다 (M7 관찰 O-1)
///  - 표시: 3D 지구(자전)·예측 궤도선·위성·지상국과 시선, IMGUI 패널(입력·현재 상태·통과 표·EKF 그래프)
/// 좌표: 관성계 (x, y, z), z = 북극 → Unity (x, z, y), Unity y 가 위. 1 단위 = KmPerUnit km.
/// 조작: 오른쪽 버튼 끌기 = 시점 회전, 휠 = 확대·축소, F12 = 스크린샷, F11 = GIF 용 연속 프레임.
/// </summary>
public class OrbitCalculateView : MonoBehaviour
{
    const double KmPerUnit = 1000.0;
    const double RadToDeg = 180.0 / ConstUtility.PI;

    [Header("궤도 (화면에서도 바꿀 수 있음)")]
    public double perigeeAltitudeKm = 400.0;
    public double apogeeAltitudeKm = 400.0;
    public double inclinationDeg = 51.6;
    public double raanDeg = 0.0;
    public double argPerigeeDeg = 0.0;
    public double trueAnomalyDeg = 0.0;
    public bool useJ2 = true;
    public double predictionHours = 24.0;
    [Tooltip("궤도요소 모드에서 대기 항력(M6 지수 대기)을 넣는다. EKF 시연의 참값에도 들어간다")]
    public bool useDrag = false;
    [Tooltip("탄도계수 B = C_D A / m [m²/kg] (M6 기준 0.011)")]
    public double ballisticCoefficient = 0.011;
    public double outputIntervalSec = 10.0;

    [Header("TLE 입력 (M7). 기본값은 docs/reference/m7/iss_25544.tle")]
    [Tooltip("켜면 궤도요소 대신 TLE 를 SGP4 로 전파한다")]
    public bool useTle = false;
    public string tleName = "ISS (ZARYA)";
    public string tleLine1 = "1 25544U 98067A   26351.38521832  .00004852  00000+0  93226-4 0  9993";
    public string tleLine2 = "2 25544  51.6313 113.3899 0006957 138.0477 222.1046 15.49907287600153";
    [Tooltip("TLE 모드에서 수치 전파(2체 + J2) 비교 궤도선을 그린다")]
    public bool showNumericalOrbit = true;

    [Header("지상국")]
    public double stationLatitudeDeg = 36.0;
    public double stationLongitudeDeg = 127.0;
    public double stationHeightKm = 0.0;
    public double minElevationDeg = 10.0;

    [Header("EKF 시연")]
    public double sigmaRangeM = 10.0;
    public double sigmaAngleDeg = 0.01;
    public double priorPositionSigmaM = 1000.0;
    public double priorVelocitySigmaMps = 1.0;
    public int seed = 20261217;
    [Tooltip("켜면 첫 통과 관측으로 배치 궤도결정(M4)을 먼저 하고 그 해로 EKF 를 시작한다")]
    public bool useBatchInitialization = false;
    [Tooltip("참값에 항력이 있을 때 필터 모델 (F0 항력 모름, F1 공정 잡음, F2 B 추정)")]
    public DragFilterModel dragFilterModel = DragFilterModel.EstimateBallistic;
    [Tooltip("F2 의 B 사전 불확도 [%] (M6 기준 2)")]
    public double ballisticPriorPercent = 2.0;

    [Header("표시")]
    [Tooltip("지구 재질. 비우면 단색 구")]
    public Material earthMaterial;
    [Tooltip("지구 텍스처 정렬 보정 회전 [deg]. 직접 만든 지구 메시는 텍스처와 경도가 맞으므로 보통 0")]
    public float earthTextureYawOffsetDeg = 0.0f;
    [Tooltip("시뮬레이션 배속 (시뮬레이션 초 / 실제 초)")]
    public float timeScale = 60.0f;
    [Tooltip("끄면 현재 시각부터 한 주기만 궤도선을 그린다. 켜면 예측 기간 전체 (J2 로 궤도면이 돌아 띠처럼 보임)")]
    public bool showFullPrediction = false;

    [Header("화면 저장 (README 용)")]
    [Tooltip("F12 스크린샷 배율. Game 창 해상도 × 이 값. 저장 위치: 프로젝트/docs/images/orbit-viz")]
    public int captureSuperSize = 1;
    [Tooltip("F11 녹화 프레임 수")]
    public int recordFrameCount = 60;
    [Tooltip("F11 녹화 프레임 간격 [실제 초]")]
    public float recordIntervalSec = 0.15f;

    OrbitPredictionModel prediction;
    EkfTrackingDemo ekf;

    // 화면 저장 상태
    int recordFramesLeft = 0;
    int recordFrameIndex = 0;
    float recordNextTime = 0.0f;
    string recordFolder = "";
    string errorMessage = "";

    double simTime;
    bool playing = true;

    // 장면 객체
    Transform earthPivot;
    Transform earthModel;
    Transform stationMarker;
    Transform satellite;
    LineRenderer orbitLine;
    LineRenderer numericalLine;
    LineRenderer sightLine;

    // 카메라. 실행 중 Inspector 에서도 바꿀 수 있게 직렬화한다 (화면 저장 때 시점을 숫자로 맞추기 위함)
    Camera viewCamera;
    [Header("시점 (실행 중 마우스로도 바뀜)")]
    [SerializeField] float cameraYaw = 30.0f;
    [SerializeField] float cameraPitch = 20.0f;
    [SerializeField] float cameraDistance = 30.0f;

    // 화면 입력 문자열
    string[] fieldTexts;
    string ballisticText;
    string ballisticPriorText;
    static readonly string[] FilterModelLabels = { "F0 항력 모름", "F1 공정 잡음", "F2 B 추정" };
    static readonly string[] FieldLabels =
    {
        "근지점 고도 [km]", "원지점 고도 [km]", "경사각 [deg]", "승교점 적경 [deg]",
        "근지점 인수 [deg]", "진근점이각 [deg]", "예측 기간 [h]",
        "지상국 위도 [deg]", "지상국 경도 [deg]", "최소 고각 [deg]",
        "사전 위치 σ [m]", "사전 속도 σ [m/s]"
    };

    Texture2D ekfGraph;
    double graphLogMin, graphLogMax;
    Vector2 passScroll;

    void Start()
    {
        viewCamera = Camera.main;
        if (viewCamera != null)
        {
            viewCamera.nearClipPlane = 0.01f;
            viewCamera.farClipPlane = 2000.0f;
        }
        CreateSceneObjects();
        FieldsFromInspector();
        Recalculate();
    }

    // ───────────────────────── 계산 ─────────────────────────

    void Recalculate()
    {
        OrbitPredictionInput input = new OrbitPredictionInput();
        input.PerigeeAltitude = perigeeAltitudeKm;
        input.ApogeeAltitude = apogeeAltitudeKm;
        input.InclinationDeg = inclinationDeg;
        input.RaanDeg = raanDeg;
        input.ArgPerigeeDeg = argPerigeeDeg;
        input.TrueAnomalyDeg = trueAnomalyDeg;
        input.UseJ2 = useJ2;
        input.DurationHours = predictionHours;
        input.OutputInterval = outputIntervalSec;
        input.StationLatitudeDeg = stationLatitudeDeg;
        input.StationLongitudeDeg = stationLongitudeDeg;
        input.StationHeightKm = stationHeightKm;
        input.MinElevationDeg = minElevationDeg;
        input.UseTle = useTle;
        input.TleName = tleName;
        input.TleLine1 = tleLine1;
        input.TleLine2 = tleLine2;
        input.UseDrag = useDrag;
        input.BallisticCoefficient = ballisticCoefficient;

        EkfDemoSettings ekfSettings = new EkfDemoSettings();
        ekfSettings.SigmaRangeM = sigmaRangeM;
        ekfSettings.SigmaAngleDeg = sigmaAngleDeg;
        ekfSettings.PriorPositionSigmaM = priorPositionSigmaM;
        ekfSettings.PriorVelocitySigmaMps = priorVelocitySigmaMps;
        ekfSettings.Seed = (ulong)seed;
        ekfSettings.UseBatchInitialization = useBatchInitialization;
        ekfSettings.FilterModel = dragFilterModel;
        ekfSettings.BPriorFraction = ballisticPriorPercent / 100.0;

        try
        {
            prediction = new OrbitPredictionModel(input);
            ekf = new EkfTrackingDemo(prediction, ekfSettings);
            errorMessage = "";
        }
        catch (ArgumentException e)
        {
            errorMessage = e.Message;
            return;
        }
        catch (FormatException e)
        {
            // TLE 칸에 숫자가 아닌 글자가 있을 때 (TwoLineElement.Parse)
            errorMessage = "TLE 를 읽을 수 없다: " + e.Message;
            return;
        }

        simTime = 0.0;
        stationMarker.localPosition = ToUnity(prediction.Station.Position);
        BuildEkfGraph();
    }

    // ───────────────────────── 시연 녹화용 조작 (OrbitDemoRecorder) ─────────────────────────

    /// <summary>현재 예측 결과. 계산 오류가 있으면 null</summary>
    public OrbitPredictionModel Prediction
    {
        get { return prediction; }
    }

    /// <summary>현재 EKF 추적 결과</summary>
    public EkfTrackingDemo Ekf
    {
        get { return ekf; }
    }

    /// <summary>화면 시각 [s]. 예측 기간 밖이면 끝으로 자른다</summary>
    public double SimTime
    {
        get { return simTime; }
        set
        {
            simTime = value;
            if (simTime < 0.0) simTime = 0.0;
            if (prediction != null && simTime > prediction.EndTime) simTime = prediction.EndTime;
        }
    }

    public bool Playing
    {
        get { return playing; }
        set { playing = value; }
    }

    /// <summary>공개 필드 값으로 입력 칸을 다시 채우고 다시 계산한다 (「다시 계산」 버튼과 같은 계산)</summary>
    public void RecalculateFromFields()
    {
        FieldsFromInspector();
        Recalculate();
    }

    /// <summary>카메라 방향·거리. 각도는 도, 거리는 Unity 단위(1 = 1000 km)</summary>
    public void SetCamera(float yawDeg, float pitchDeg, float distance)
    {
        cameraYaw = yawDeg;
        cameraPitch = pitchDeg;
        cameraDistance = distance;
    }

    public float CameraYaw
    {
        get { return cameraYaw; }
    }

    /// <summary>위성 표시 위치 (Unity 월드 좌표)</summary>
    public Vector3 SatelliteWorldPosition
    {
        get { return satellite.position; }
    }

    // ───────────────────────── 장면 객체 ─────────────────────────

    void CreateSceneObjects()
    {
        float earthDiameter = (float)(2.0 * EarthConstants.Radius / KmPerUnit);

        earthPivot = new GameObject("Earth Pivot").transform;
        earthPivot.SetParent(transform, false);

        GameObject earth = new GameObject("Earth");
        earth.AddComponent<MeshFilter>().sharedMesh = EarthMesh.Create(144, 72);
        Renderer earthRenderer = earth.AddComponent<MeshRenderer>();
        earthModel = earth.transform;
        earthModel.SetParent(earthPivot, false);
        earthModel.localScale = Vector3.one * earthDiameter;
        if (earthMaterial != null) earthRenderer.sharedMaterial = earthMaterial;
        else earthRenderer.sharedMaterial = MakeUnlitMaterial(new Color(0.2f, 0.35f, 0.7f));

        stationMarker = MakeMarker("Ground Station", new Color(1.0f, 0.25f, 0.25f), 0.08f, earthPivot);   // 지름 80 km
        satellite = MakeMarker("Satellite", new Color(1.0f, 0.9f, 0.2f), 0.18f, transform);

        orbitLine = MakeLine("Predicted Orbit", new Color(0.3f, 0.9f, 1.0f, 0.6f), 0.02f, false);   // 이 객체 기준 좌표
        numericalLine = MakeLine("Numerical Orbit (TLE mode)", new Color(1.0f, 0.4f, 0.8f, 0.6f), 0.015f, false);
        sightLine = MakeLine("Line of Sight", new Color(0.3f, 1.0f, 0.3f), 0.03f, true);   // 자전하는 지상국과 위성의 월드 좌표
        sightLine.positionCount = 2;
    }

    Transform MakeMarker(string objectName, Color color, float size, Transform parent)
    {
        GameObject marker = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        marker.name = objectName;
        Destroy(marker.GetComponent<Collider>());
        marker.transform.SetParent(parent, false);
        marker.transform.localScale = Vector3.one * size;
        marker.GetComponent<Renderer>().sharedMaterial = MakeUnlitMaterial(color);
        return marker.transform;
    }

    LineRenderer MakeLine(string objectName, Color color, float width, bool worldSpace)
    {
        GameObject go = new GameObject(objectName);
        go.transform.SetParent(transform, false);
        LineRenderer line = go.AddComponent<LineRenderer>();
        line.useWorldSpace = worldSpace;
        line.widthMultiplier = width;
        line.sharedMaterial = MakeUnlitMaterial(color);
        line.startColor = color;
        line.endColor = color;
        return line;
    }

    static Material MakeUnlitMaterial(Color color)
    {
        // URP 프로젝트이므로 URP Unlit 을 먼저 찾고, 없으면 내장 셰이더로 대신한다
        Shader shader = Shader.Find("Universal Render Pipeline/Unlit");
        if (shader == null) shader = Shader.Find("Sprites/Default");
        Material material = new Material(shader);
        material.color = color;
        if (material.HasProperty("_BaseColor")) material.SetColor("_BaseColor", color);
        if (color.a < 1.0f && material.HasProperty("_Surface"))
        {
            // URP Unlit 반투명 설정
            material.SetFloat("_Surface", 1.0f);
            material.SetFloat("_Blend", 0.0f);
            material.SetOverrideTag("RenderType", "Transparent");
            material.SetInt("_SrcBlend", (int)UnityEngine.Rendering.BlendMode.SrcAlpha);
            material.SetInt("_DstBlend", (int)UnityEngine.Rendering.BlendMode.OneMinusSrcAlpha);
            material.SetInt("_ZWrite", 0);
            material.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
            material.renderQueue = (int)UnityEngine.Rendering.RenderQueue.Transparent;
        }
        return material;
    }

    /// <summary>
    /// 궤도선을 그린다. showFullPrediction 이 꺼져 있으면 현재 시각부터 한 주기(+1 표본)만 그린다.
    /// 매 프레임 부른다.
    /// </summary>
    void UpdateOrbitLine()
    {
        DrawTrajectory(orbitLine, prediction.InertialStates);
        if (prediction.HasComparison && showNumericalOrbit) DrawTrajectory(numericalLine, prediction.ComparisonStates);
        else numericalLine.positionCount = 0;
    }

    void DrawTrajectory(LineRenderer line, System.Collections.Generic.List<StateVector> states)
    {
        int total = states.Count;
        int start = 0;
        int count = total;
        if (!showFullPrediction)
        {
            double fraction;
            prediction.Locate(simTime, out start, out fraction);
            int periodSamples = (int)Math.Ceiling(prediction.Period / prediction.Input.OutputInterval) + 1;
            count = Math.Min(periodSamples, total - start);
        }
        if (count < 2)
        {
            line.positionCount = 0;
            return;
        }
        line.positionCount = count;
        for (int k = 0; k < count; k++)
        {
            line.SetPosition(k, ToUnity(states[start + k].Position));
        }
    }

    /// <summary>관성계·ECEF 벡터 [km] → Unity 좌표. z(북극) 를 Unity y(위) 로 보낸다</summary>
    static Vector3 ToUnity(Vector3D r)
    {
        return new Vector3((float)(r.x / KmPerUnit), (float)(r.z / KmPerUnit), (float)(r.y / KmPerUnit));
    }

    // ───────────────────────── 매 프레임 ─────────────────────────

    void Update()
    {
        UpdateCamera();
        UpdateCapture();
        if (prediction == null) return;

        if (playing)
        {
            simTime += Time.deltaTime * timeScale;
            if (simTime >= prediction.EndTime)
            {
                simTime = prediction.EndTime;
                playing = false;
            }
        }

        // 지구 자전: 궤도요소 모드 θ = ωₑ t, TLE 모드 θ = GMST(기점 + t). Unity y 축 회전은 왼손 좌표라 부호를 바꾼다
        double thetaDeg = prediction.EarthRotationAngle(simTime) * RadToDeg;
        thetaDeg = thetaDeg % 360.0;
        earthPivot.localRotation = Quaternion.Euler(0.0f, -(float)thetaDeg, 0.0f);
        earthModel.localRotation = Quaternion.Euler(0.0f, earthTextureYawOffsetDeg, 0.0f);

        satellite.localPosition = ToUnity(prediction.InertialPositionAt(simTime));
        UpdateOrbitLine();

        Observation now = CurrentObservation();
        bool visible = now.Elevation * RadToDeg >= minElevationDeg;
        sightLine.enabled = visible;
        if (visible)
        {
            sightLine.SetPosition(0, stationMarker.position);
            sightLine.SetPosition(1, satellite.position);
        }
    }

    /// <summary>
    /// README 용 화면 저장. F12 = 스크린샷 1장, F11 = GIF 용 연속 프레임(recordFrameCount 장).
    /// 저장 위치는 프로젝트 폴더의 docs/images/orbit-viz. 파일은 프레임 끝에 비동기로 쓰인다.
    /// </summary>
    void UpdateCapture()
    {
        string baseFolder = System.IO.Path.Combine(Application.dataPath, "..", "docs", "images", "orbit-viz");
        string stamp = DateTime.Now.ToString("yyyyMMdd-HHmmss", CultureInfo.InvariantCulture);

        if (Input.GetKeyDown(KeyCode.F12))
        {
            System.IO.Directory.CreateDirectory(baseFolder);
            string path = System.IO.Path.Combine(baseFolder, "shot_" + stamp + ".png");
            ScreenCapture.CaptureScreenshot(path, captureSuperSize);
            Debug.Log("[OrbitCalculateView] 스크린샷 저장: " + System.IO.Path.GetFullPath(path));
        }

        if (Input.GetKeyDown(KeyCode.F11) && recordFramesLeft == 0)
        {
            recordFolder = System.IO.Path.Combine(baseFolder, "frames_" + stamp);
            System.IO.Directory.CreateDirectory(recordFolder);
            recordFramesLeft = recordFrameCount;
            recordFrameIndex = 0;
            recordNextTime = Time.unscaledTime;
            Debug.Log("[OrbitCalculateView] 프레임 녹화 시작: " + System.IO.Path.GetFullPath(recordFolder));
        }

        if (recordFramesLeft > 0 && Time.unscaledTime >= recordNextTime)
        {
            // GIF 크기를 줄이려고 녹화 프레임은 배율 1 로 저장한다
            string path = System.IO.Path.Combine(recordFolder, "frame_" + recordFrameIndex.ToString("D3") + ".png");
            ScreenCapture.CaptureScreenshot(path, 1);
            recordFrameIndex++;
            recordFramesLeft--;
            recordNextTime += recordIntervalSec;
            if (recordFramesLeft == 0) Debug.Log("[OrbitCalculateView] 프레임 녹화 끝: " + recordFrameIndex + "장");
        }
    }

    /// <summary>현재 시각 바로 앞 표본의 관측 (출력 간격 단위)</summary>
    Observation CurrentObservation()
    {
        int index;
        double fraction;
        prediction.Locate(simTime, out index, out fraction);
        return prediction.Observations[index];
    }

    void UpdateCamera()
    {
        if (viewCamera == null) return;
        if (Input.GetMouseButton(1))
        {
            cameraYaw += Input.GetAxis("Mouse X") * 4.0f;
            cameraPitch -= Input.GetAxis("Mouse Y") * 4.0f;
            cameraPitch = Mathf.Clamp(cameraPitch, -89.0f, 89.0f);
        }
        float scroll = Input.mouseScrollDelta.y;
        if (scroll != 0.0f) cameraDistance = Mathf.Clamp(cameraDistance * (1.0f - scroll * 0.1f), 8.0f, 200.0f);

        Quaternion rotation = Quaternion.Euler(cameraPitch, cameraYaw, 0.0f);
        viewCamera.transform.position = rotation * new Vector3(0.0f, 0.0f, -cameraDistance);
        viewCamera.transform.rotation = rotation;
    }

    // ───────────────────────── 화면 패널 ─────────────────────────

    void OnGUI()
    {
        DrawInputPanel(useTle ? new Rect(10, 10, 560, 540) : new Rect(10, 10, 300, useDrag ? 730 : 660));
        if (prediction == null) return;
        DrawStatusPanel(new Rect(Screen.width - 390, 10, 380, 280));
        DrawPassPanel(new Rect(Screen.width - 390, 300, 380, 230));
        DrawEkfPanel(new Rect(10, Screen.height - 290, 620, 280));
    }

    void FieldsFromInspector()
    {
        double[] values =
        {
            perigeeAltitudeKm, apogeeAltitudeKm, inclinationDeg, raanDeg,
            argPerigeeDeg, trueAnomalyDeg, predictionHours,
            stationLatitudeDeg, stationLongitudeDeg, minElevationDeg,
            priorPositionSigmaM, priorVelocitySigmaMps
        };
        fieldTexts = new string[values.Length];
        for (int i = 0; i < values.Length; i++) fieldTexts[i] = values[i].ToString("0.###", CultureInfo.InvariantCulture);
        ballisticText = ballisticCoefficient.ToString("0.#####", CultureInfo.InvariantCulture);
        ballisticPriorText = ballisticPriorPercent.ToString("0.###", CultureInfo.InvariantCulture);
    }

    /// <summary>입력 문자열을 숫자로 바꾼다. 하나라도 틀리면 아무것도 바꾸지 않고 false</summary>
    bool FieldsToValues()
    {
        double[] values = new double[fieldTexts.Length];
        for (int i = 0; i < fieldTexts.Length; i++)
        {
            if (!double.TryParse(fieldTexts[i], NumberStyles.Float, CultureInfo.InvariantCulture, out values[i]))
            {
                errorMessage = FieldLabels[i] + " 값을 숫자로 읽을 수 없다";
                return false;
            }
        }
        perigeeAltitudeKm = values[0];
        apogeeAltitudeKm = values[1];
        inclinationDeg = values[2];
        raanDeg = values[3];
        argPerigeeDeg = values[4];
        trueAnomalyDeg = values[5];
        predictionHours = values[6];
        stationLatitudeDeg = values[7];
        stationLongitudeDeg = values[8];
        minElevationDeg = values[9];
        priorPositionSigmaM = values[10];
        priorVelocitySigmaMps = values[11];

        double b, bPrior;
        if (!double.TryParse(ballisticText, NumberStyles.Float, CultureInfo.InvariantCulture, out b))
        {
            errorMessage = "탄도계수 B 값을 숫자로 읽을 수 없다";
            return false;
        }
        if (!double.TryParse(ballisticPriorText, NumberStyles.Float, CultureInfo.InvariantCulture, out bPrior))
        {
            errorMessage = "B 사전 불확도 값을 숫자로 읽을 수 없다";
            return false;
        }
        ballisticCoefficient = b;
        ballisticPriorPercent = bPrior;
        return true;
    }

    void DrawInputPanel(Rect area)
    {
        GUILayout.BeginArea(area, GUI.skin.box);
        GUILayout.BeginHorizontal();
        if (GUILayout.Toggle(!useTle, " 궤도요소", GUI.skin.button)) useTle = false;
        if (GUILayout.Toggle(useTle, " TLE (SGP4)", GUI.skin.button)) useTle = true;
        GUILayout.EndHorizontal();

        // 궤도요소 칸은 0~5, 공통 칸(예측 기간·지상국·최소 고각·EKF 사전 σ)은 6~11
        int firstField = 0;
        if (useTle)
        {
            GUILayout.Label("TLE 입력 (시각 0 = TLE 기점 UTC)");
            tleName = LabeledField("이름", tleName);
            tleLine1 = LabeledField("1행", tleLine1);
            tleLine2 = LabeledField("2행", tleLine2);
            firstField = 6;
        }
        else
        {
            GUILayout.Label("궤도 입력 (t = 0 의 궤도요소)");
        }
        for (int i = firstField; i < fieldTexts.Length; i++)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(FieldLabels[i], GUILayout.Width(140));
            fieldTexts[i] = GUILayout.TextField(fieldTexts[i]);
            GUILayout.EndHorizontal();
        }
        if (useTle) showNumericalOrbit = GUILayout.Toggle(showNumericalOrbit, " 수치 전파(2체 + J2) 비교 궤도선 (분홍)");
        else
        {
            useJ2 = GUILayout.Toggle(useJ2, " J2 섭동 포함 (끄면 2체)");
            useDrag = GUILayout.Toggle(useDrag, " 대기 항력 포함 (M6 지수 대기)");
            if (useDrag)
            {
                GUILayout.BeginHorizontal();
                GUILayout.Label("탄도계수 B [m²/kg]", GUILayout.Width(140));
                ballisticText = GUILayout.TextField(ballisticText);
                GUILayout.EndHorizontal();
                GUILayout.Label("EKF 필터 모델 (참값에는 항력이 있음)");
                dragFilterModel = (DragFilterModel)GUILayout.Toolbar((int)dragFilterModel, FilterModelLabels);
                if (dragFilterModel == DragFilterModel.EstimateBallistic)
                {
                    GUILayout.BeginHorizontal();
                    GUILayout.Label("B 사전 불확도 [%]", GUILayout.Width(140));
                    ballisticPriorText = GUILayout.TextField(ballisticPriorText);
                    GUILayout.EndHorizontal();
                }
            }
        }
        useBatchInitialization = GUILayout.Toggle(useBatchInitialization, " 첫 통과 배치 궤도결정으로 EKF 시작 (M4)");
        if (GUILayout.Button("다시 계산"))
        {
            if (FieldsToValues()) Recalculate();
        }

        if (errorMessage.Length > 0)
        {
            GUILayout.Label("오류: " + errorMessage);
        }
        else if (prediction != null && prediction.IsTleMode != useTle)
        {
            GUILayout.Label("입력 방식을 바꿨다. 「다시 계산」을 누르면 적용된다");
        }
        else if (prediction != null && prediction.IsTleMode)
        {
            TwoLineElement tle = prediction.Tle;
            GUILayout.Label(tle.Name + " (번호 " + tle.SatelliteNumber + "), 기점 " + prediction.UtcLabel(0.0, true) + " UTC");
            GUILayout.Label("평균 장반경 " + prediction.SemiMajorAxis.ToString("F1") + " km, 이심률 " + prediction.Eccentricity.ToString("F7")
                            + ", 경사각 " + (tle.Inclination * RadToDeg).ToString("F4") + "°");
            GUILayout.Label("주기 " + (prediction.Period / 60.0).ToString("F2") + " 분, 근지점 고도 " + prediction.Sgp4.PerigeeAltitudeKm.ToString("F1")
                            + " km, B* " + tle.Bstar.ToString("E4") + ", 표본 " + prediction.Times.Count + "개");
            GUILayout.Label("전파: SGP4 (WGS-72, TEME). 지구 회전: GMST82, 극운동·UT1 − UTC 무시");
            if (prediction.PropagationNote.Length > 0) GUILayout.Label(prediction.PropagationNote);
        }
        else if (prediction != null)
        {
            GUILayout.Label("장반경 " + prediction.SemiMajorAxis.ToString("F1") + " km, 이심률 " + prediction.Eccentricity.ToString("F5"));
            GUILayout.Label("주기 " + (prediction.Period / 60.0).ToString("F2") + " 분, 표본 " + prediction.Times.Count + "개");
            string gravity = prediction.Input.UseJ2 ? "2체 + J2" : "2체";
            if (prediction.UsesDrag)
            {
                GUILayout.Label("전파: " + gravity + " + 항력(B " + prediction.Input.BallisticCoefficient.ToString("0.#####")
                                + " m²/kg), RK4 " + prediction.Input.OutputInterval.ToString("F0") + " s");
                GUILayout.Label("분홍 선: 항력 없는 궤도 (같은 RK4)");
            }
            else
            {
                GUILayout.Label("전파: RK45(rtol 1e-12), " + gravity);
            }
        }
        GUILayout.EndArea();
    }

    static string LabeledField(string label, string text)
    {
        GUILayout.BeginHorizontal();
        GUILayout.Label(label, GUILayout.Width(40));
        string result = GUILayout.TextField(text == null ? "" : text);
        GUILayout.EndHorizontal();
        return result;
    }

    void DrawStatusPanel(Rect area)
    {
        int index;
        double fraction;
        prediction.Locate(simTime, out index, out fraction);
        StateVector inertial = prediction.InertialStates[index];
        StateVector ecef = prediction.EcefStateAt(index);
        Geodetic geo = GeodeticConverter.EcefToWgs84(ecef.Position);
        Observation o = prediction.Observations[index];
        bool visible = o.Elevation * RadToDeg >= minElevationDeg;

        GUILayout.BeginArea(area, GUI.skin.box);
        if (prediction.IsTleMode)
        {
            GUILayout.Label("UTC " + prediction.UtcLabel(simTime, true) + " (기점 +" + FormatTime(simTime) + ")");
        }
        else
        {
            GUILayout.Label("시각 T+" + FormatTime(simTime) + " / " + FormatTime(prediction.EndTime));
        }
        GUILayout.Label("고도 " + (inertial.Position.Magnitude() - EarthConstants.Radius).ToString("F1") + " km, 속력 "
                        + inertial.Velocity.Magnitude().ToString("F3") + " km/s");
        GUILayout.Label("위도 " + (geo.Latitude * RadToDeg).ToString("F2") + "°, 경도 " + (geo.Longitude * RadToDeg).ToString("F2") + "°");
        GUILayout.Label("지상국에서: 고각 " + (o.Elevation * RadToDeg).ToString("F2") + "°, 방위각 "
                        + (o.Azimuth * RadToDeg).ToString("F1") + "°");
        GUILayout.Label("지상국까지 거리 " + o.Range.ToString("F0") + " km");
        GUILayout.Label(visible ? "상태: 보임 (초록 선)" : "상태: 안 보임");
        if (index < prediction.ComparisonStates.Count)
        {
            Vector3D d = prediction.ComparisonMinusPrimaryRsw(index);
            GUILayout.Label(prediction.ComparisonLabel + ": R " + d.x.ToString("F3") + ", S " + d.y.ToString("F3") + ", W " + d.z.ToString("F3")
                            + " km (|Δr| " + d.Magnitude().ToString("F3") + " km)");
        }

        GUILayout.BeginHorizontal();
        if (GUILayout.Button(playing ? "일시정지" : "재생"))
        {
            if (!playing && simTime >= prediction.EndTime) simTime = 0.0;
            playing = !playing;
        }
        if (GUILayout.Button("1×")) timeScale = 1.0f;
        if (GUILayout.Button("60×")) timeScale = 60.0f;
        if (GUILayout.Button("600×")) timeScale = 600.0f;
        if (GUILayout.Button("3600×")) timeScale = 3600.0f;
        GUILayout.EndHorizontal();
        GUILayout.Label("배속 " + timeScale.ToString("F0") + "×");
        simTime = GUILayout.HorizontalSlider((float)simTime, 0.0f, (float)prediction.EndTime);
        GUILayout.EndArea();
    }

    void DrawPassPanel(Rect area)
    {
        GUILayout.BeginArea(area, GUI.skin.box);
        GUILayout.Label("지상국 통과 예측 (최소 고각 " + minElevationDeg.ToString("F0") + "°, " + prediction.Passes.Count + "회)");
        if (prediction.IsTleMode) GUILayout.Label("번호  AOS (UTC)          TCA         LOS         최대 고각");
        else GUILayout.Label("번호  AOS        TCA        LOS        최대 고각");
        passScroll = GUILayout.BeginScrollView(passScroll);
        for (int i = 0; i < prediction.Passes.Count; i++)
        {
            PredictedPass p = prediction.Passes[i];
            string line;
            if (prediction.IsTleMode)
            {
                line = (i + 1).ToString().PadRight(5) + prediction.UtcLabel(p.AosTime, false) + "  " + ClockLabel(p.TcaTime) + "  "
                       + ClockLabel(p.LosTime) + "  " + p.MaxElevationDeg.ToString("F1") + "°";
            }
            else
            {
                line = (i + 1).ToString().PadRight(5) + FormatTime(p.AosTime) + "  " + FormatTime(p.TcaTime) + "  "
                       + FormatTime(p.LosTime) + "  " + p.MaxElevationDeg.ToString("F1") + "°";
            }
            if (simTime >= p.AosTime && simTime <= p.LosTime) line += "  ← 지금";
            if (GUILayout.Button(line, GUI.skin.label))
            {
                simTime = p.AosTime;   // 누르면 그 통과의 AOS 로 이동
            }
        }
        GUILayout.EndScrollView();
        GUILayout.Label("줄을 누르면 그 통과의 AOS 로 이동");
        GUILayout.EndArea();
    }

    // ───────────────────────── EKF 그래프 ─────────────────────────

    const int GraphWidth = 540;
    const int GraphHeight = 140;

    /// <summary>위치 오차(주황)와 3σ(하늘색)를 로그 축 점 그래프로 텍스처에 그린다. 시각 축은 0 ~ 예측 끝</summary>
    void BuildEkfGraph()
    {
        if (ekfGraph == null)
        {
            ekfGraph = new Texture2D(GraphWidth, GraphHeight, TextureFormat.RGBA32, false);
            ekfGraph.filterMode = FilterMode.Point;
        }
        Color background = new Color(0.08f, 0.08f, 0.1f, 0.9f);
        Color[] pixels = new Color[GraphWidth * GraphHeight];
        for (int i = 0; i < pixels.Length; i++) pixels[i] = background;

        // 축 범위: 모든 값의 최소 / 2 ~ 최대 × 2
        double min = Math.Min(ekf.PriorPositionErrorM, ekf.PriorThreeSigmaM);
        double max = Math.Max(ekf.PriorPositionErrorM, ekf.PriorThreeSigmaM);
        if (ekf.BatchUsed)
        {
            min = Math.Min(min, Math.Min(ekf.BatchPositionErrorM, ekf.BatchThreeSigmaM));
            max = Math.Max(max, Math.Max(ekf.BatchPositionErrorM, ekf.BatchThreeSigmaM));
        }
        for (int e = 0; e < ekf.Epochs.Count; e++)
        {
            min = Math.Min(min, Math.Min(ekf.Epochs[e].PositionErrorM, ekf.Epochs[e].ThreeSigmaM));
            max = Math.Max(max, Math.Max(ekf.Epochs[e].PositionErrorM, ekf.Epochs[e].ThreeSigmaM));
        }
        min = Math.Max(min, 1e-3);
        graphLogMin = Math.Floor(Math.Log10(min));
        graphLogMax = Math.Ceiling(Math.Log10(max));
        if (graphLogMax <= graphLogMin) graphLogMax = graphLogMin + 1.0;

        // 10 배마다 가로 눈금선
        Color grid = new Color(0.3f, 0.3f, 0.35f, 1.0f);
        for (double decade = graphLogMin; decade <= graphLogMax; decade += 1.0)
        {
            int y = GraphY(Math.Pow(10.0, decade));
            for (int x = 0; x < GraphWidth; x++) SetPixel(pixels, x, y, grid);
        }

        Color sigmaColor = new Color(0.4f, 0.8f, 1.0f);
        Color errorColor = new Color(1.0f, 0.6f, 0.2f);
        PlotDot(pixels, ekf.PriorTime, ekf.PriorThreeSigmaM, sigmaColor);
        PlotDot(pixels, ekf.PriorTime, ekf.PriorPositionErrorM, errorColor);
        if (ekf.BatchUsed)
        {
            // 배치 해는 첫 관측 시각의 상태다. 첫 통과가 끝난 시각(BatchEndTime)에 계산이 끝나므로 그 자리에 찍는다
            Color batchColor = new Color(0.4f, 1.0f, 0.4f);
            PlotDot(pixels, ekf.BatchEndTime, ekf.BatchThreeSigmaM, new Color(0.7f, 1.0f, 0.7f));
            PlotDot(pixels, ekf.BatchEndTime, ekf.BatchPositionErrorM, batchColor);
        }
        for (int e = 0; e < ekf.Epochs.Count; e++)
        {
            PlotDot(pixels, ekf.Epochs[e].Time, ekf.Epochs[e].ThreeSigmaM, sigmaColor);
            PlotDot(pixels, ekf.Epochs[e].Time, ekf.Epochs[e].PositionErrorM, errorColor);
        }

        ekfGraph.SetPixels(pixels);
        ekfGraph.Apply();
    }

    int GraphX(double t)
    {
        int x = (int)(t / prediction.EndTime * (GraphWidth - 1));
        return Mathf.Clamp(x, 0, GraphWidth - 1);
    }

    /// <summary>값 [m] → 텍스처 y (아래가 0)</summary>
    int GraphY(double value)
    {
        double logValue = Math.Log10(Math.Max(value, 1e-6));
        double ratio = (logValue - graphLogMin) / (graphLogMax - graphLogMin);
        int y = (int)(ratio * (GraphHeight - 1));
        return Mathf.Clamp(y, 0, GraphHeight - 1);
    }

    void PlotDot(Color[] pixels, double t, double value, Color color)
    {
        int cx = GraphX(t);
        int cy = GraphY(value);
        for (int dx = -1; dx <= 1; dx++)
        {
            for (int dy = -1; dy <= 1; dy++) SetPixel(pixels, cx + dx, cy + dy, color);
        }
    }

    static void SetPixel(Color[] pixels, int x, int y, Color color)
    {
        if (x < 0 || x >= GraphWidth || y < 0 || y >= GraphHeight) return;
        pixels[y * GraphWidth + x] = color;
    }

    void DrawEkfPanel(Rect area)
    {
        GUI.Box(area, GUIContent.none);
        float x0 = area.x + 10;
        float y = area.y + 5;
        GUI.Label(new Rect(x0, y, area.width - 20, 20),
                  "EKF 추적 시연: 합성 관측(ρ σ " + sigmaRangeM.ToString("F0") + " m, 각 σ " + sigmaAngleDeg.ToString("F3")
                  + "°), 사전 위치 σ " + priorPositionSigmaM.ToString("F0") + " m");
        y += 20;

        if (!ekf.HasObservations)
        {
            GUI.Label(new Rect(x0, y, area.width - 20, 20), "예측 기간 안에 통과가 없어 관측이 없다");
            return;
        }

        Rect graphRect = new Rect(x0, y, GraphWidth, GraphHeight);
        GUI.DrawTexture(graphRect, ekfGraph);

        // 아직 오지 않은 시각은 어둡게 가린다 (추적은 시각 순서로 진행되므로)
        float cursor = graphRect.x + GraphX(simTime);
        Color previous = GUI.color;
        GUI.color = new Color(0.0f, 0.0f, 0.0f, 0.65f);
        GUI.DrawTexture(new Rect(cursor, graphRect.y, graphRect.xMax - cursor, graphRect.height), Texture2D.whiteTexture);
        GUI.color = Color.white;
        GUI.DrawTexture(new Rect(cursor, graphRect.y, 1, graphRect.height), Texture2D.whiteTexture);
        GUI.color = previous;

        GUI.Label(new Rect(graphRect.x + 2, graphRect.y, 120, 20), "1e" + graphLogMax.ToString("F0") + " m");
        GUI.Label(new Rect(graphRect.x + 2, graphRect.yMax - 18, 120, 20), "1e" + graphLogMin.ToString("F0") + " m");
        y += GraphHeight + 2;

        string summary;
        int last = ekf.LastEpochAtOrBefore(simTime);
        if (last < 0)
        {
            summary = "갱신 전: 위치 오차 " + ekf.PriorPositionErrorM.ToString("F1") + " m, 3σ " + ekf.PriorThreeSigmaM.ToString("F1") + " m";
        }
        else
        {
            EkfEpoch e = ekf.Epochs[last];
            summary = "갱신 " + (last + 1) + "/" + ekf.Epochs.Count + "회 (T+" + FormatTime(e.Time) + "): 위치 오차 "
                      + e.PositionErrorM.ToString("F2") + " m, 3σ " + e.ThreeSigmaM.ToString("F2") + " m, NIS " + e.Nis.ToString("F2");
        }
        if (ekf.Diverged) summary += "  (필터 발산으로 중단)";
        GUI.Label(new Rect(x0, y, area.width - 20, 20), summary);
        y += 18;

        if (ekf.TruthHasDrag)
        {
            string dragLine = "참값 항력 B " + ekf.TrueBallistic.ToString("0.#####") + " m²/kg, 필터 " + FilterModelLabels[(int)ekf.FilterModel];
            if (ekf.FilterModel == DragFilterModel.ProcessNoise)
            {
                dragLine += " (q " + EkfTrackingDemo.DragProcessNoise.ToString("0.#E+0") + " km²/s³)";
            }
            else if (ekf.FilterModel == DragFilterModel.EstimateBallistic)
            {
                if (last < 0)
                {
                    dragLine += ": 사전 B " + ekf.PriorBallistic.ToString("F6") + " ± " + ekf.PriorBallisticSigma.ToString("F6");
                }
                else
                {
                    EkfEpoch eb = ekf.Epochs[last];
                    dragLine += ": B 추정 " + eb.BallisticEstimate.ToString("F6") + " ± " + eb.BallisticSigma.ToString("F6");
                }
            }
            GUI.Label(new Rect(x0, y, area.width - 20, 20), dragLine);
            y += 18;
        }

        if (ekf.BatchAttempted)
        {
            string batchLine;
            if (!ekf.BatchUsed)
            {
                batchLine = "배치 궤도결정 실패, 사전 상태로 EKF 시작: " + ekf.BatchNote;
            }
            else if (simTime < ekf.BatchEndTime)
            {
                batchLine = "배치 궤도결정: 첫 통과 관측을 모으는 중 (T+" + FormatTime(ekf.BatchEndTime) + " 에 계산)";
            }
            else
            {
                batchLine = "배치 궤도결정(첫 통과 " + ekf.BatchEpochCount + "시각): 반복 " + ekf.BatchIterations + "회, J "
                            + ekf.BatchCost.ToString("F1") + " (기대 " + (ekf.BatchMeasurementCount - 6) + "), 위치 오차 "
                            + ekf.BatchPositionErrorM.ToString("F1") + " m, 3σ " + ekf.BatchThreeSigmaM.ToString("F1") + " m";
            }
            GUI.Label(new Rect(x0, y, area.width - 20, 20), batchLine);
            y += 18;
        }
        string legend = "주황: 실제 위치 오차, 하늘색: 필터의 3σ (주황이 아래면 일관)";
        if (ekf.BatchUsed) legend += ". 초록: 배치 해 오차, 연두: 배치 3σ";
        if (prediction.IsTleMode) legend += ". 참값: SGP4 기점 상태의 2체 + J2 전파, 필터는 첫 관측부터";
        GUI.Label(new Rect(x0, y, area.width - 20, 40), legend);
    }

    /// <summary>TLE 모드 통과 표의 시각 (UTC HH:mm:ss)</summary>
    string ClockLabel(double t)
    {
        string full = prediction.UtcLabel(t, false);   // MM-dd HH:mm:ss
        return full.Substring(6);
    }

    static string FormatTime(double seconds)
    {
        int total = (int)Math.Floor(seconds);
        int h = total / 3600;
        int m = (total % 3600) / 60;
        int s = total % 60;
        return h.ToString("00") + ":" + m.ToString("00") + ":" + s.ToString("00");
    }
}
