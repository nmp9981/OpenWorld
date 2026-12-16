using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;

/// <summary>검증 결과 표의 한 줄 (docs/verification-plan.md 5.2절 양식)</summary>
public sealed class VerificationRow
{
    public string Id;
    public string Item;
    public string Kind;        // 기준 / 성질 / 왕복
    public string Reference;
    public string Measured;
    public string Tolerance;
    public bool Pass;
    public string Analysis;    // FAIL 일 때 원인 분석. 비우지 않는다.
}

/// <summary>
/// 테스트가 만든 판정 줄을 모아 docs/results 에 Markdown·CSV 로 남긴다.
/// 판정은 PASS/FAIL 두 가지만 쓴다. FAIL 의 원인 분석이 비어 있으면 "미확인"으로 채운다.
/// </summary>
public sealed class VerificationReport
{
    readonly string moduleId;
    readonly string title;
    readonly List<VerificationRow> rows = new List<VerificationRow>();
    readonly List<KeyValuePair<string, string>> runInfo = new List<KeyValuePair<string, string>>();
    readonly List<string> observations = new List<string>();
    readonly StringBuilder series = new StringBuilder();   // 그림용 시계열 (판정과 무관)
    int seriesCount;

    public VerificationReport(string moduleId, string title)
    {
        this.moduleId = moduleId;
        this.title = title;
    }

    public IReadOnlyList<VerificationRow> Rows => rows;

    public void AddRunInfo(string key, string value)
    {
        runInfo.Add(new KeyValuePair<string, string>(key, value));
    }

    /// <summary>판정 대상이 아닌 관찰 기록 (판정 줄과 섞지 않는다)</summary>
    public void AddObservation(string text)
    {
        observations.Add(text);
    }

    /// <summary>
    /// 그림용 시계열 한 점. 판정에 쓰지 않는다.
    /// &lt;모듈&gt;_&lt;시각&gt;_series.csv 에 series, case, x, y 열로 쌓는다 (긴 형식).
    /// </summary>
    public void AddSeriesPoint(string seriesName, string caseName, double x, double y)
    {
        series.Append(Csv(seriesName)).Append(',').Append(Csv(caseName)).Append(',')
              .Append(x.ToString("R", CultureInfo.InvariantCulture)).Append(',')
              .Append(y.ToString("R", CultureInfo.InvariantCulture)).Append('\n');
        seriesCount++;
    }

    public VerificationRow Add(string id, string item, string kind, string reference,
                               string measured, string tolerance, bool pass, string analysis = "")
    {
        VerificationRow row = new VerificationRow();
        row.Id = id;
        row.Item = item;
        row.Kind = kind;
        row.Reference = reference;
        row.Measured = measured;
        row.Tolerance = tolerance;
        row.Pass = pass;
        if (pass) row.Analysis = "—";
        else if (string.IsNullOrEmpty(analysis)) row.Analysis = "미확인 — 채점 단계에서 분석";
        else row.Analysis = analysis;
        rows.Add(row);
        return row;
    }

    /// <summary>프로젝트 폴더 아래 docs/results 에 파일 두 개를 쓰고 Markdown 경로를 돌려준다.</summary>
    public string Write()
    {
        string projectDir = Directory.GetParent(Application.dataPath).FullName;
        string outDir = Path.Combine(projectDir, "docs", "results");
        Directory.CreateDirectory(outDir);

        DateTime now = DateTime.Now;
        string stamp = now.ToString("yyyyMMdd-HHmmss", CultureInfo.InvariantCulture);
        string mdPath = Path.Combine(outDir, moduleId + "_" + stamp + ".md");
        string csvPath = Path.Combine(outDir, moduleId + "_" + stamp + ".csv");

        int passCount = 0;
        for (int i = 0; i < rows.Count; i++) if (rows[i].Pass) passCount++;

        StringBuilder md = new StringBuilder();
        md.AppendLine("# " + moduleId + " 결과 — " + title);
        md.AppendLine();
        md.AppendLine("이 파일은 테스트가 자동으로 만든다. 손으로 고치지 않는다.");
        md.AppendLine();
        md.AppendLine("## 실행 정보");
        md.AppendLine();
        md.AppendLine("| 항목 | 값 |");
        md.AppendLine("|---|---|");
        md.AppendLine("| 실행 일시 | " + now.ToString("yyyy-MM-dd HH:mm:ss", CultureInfo.InvariantCulture) + " (로컬 시각) |");
        md.AppendLine("| 커밋 | " + GitDescribe() + " |");
        md.AppendLine("| Unity 버전 | " + Application.unityVersion + " |");
        for (int i = 0; i < runInfo.Count; i++)
            md.AppendLine("| " + Cell(runInfo[i].Key) + " | " + Cell(runInfo[i].Value) + " |");
        md.AppendLine();
        md.AppendLine("## 요약");
        md.AppendLine();
        md.AppendLine("| 판정 줄 | PASS | FAIL |");
        md.AppendLine("|---|---|---|");
        md.AppendLine("| " + rows.Count + " | " + passCount + " | " + (rows.Count - passCount) + " |");
        md.AppendLine();
        md.AppendLine("## 결과 표");
        md.AppendLine();
        md.AppendLine("| ID | 검증 항목 | 종류 | 기준값 | 측정값 | 허용오차 | 판정 | 실패 시 원인 분석 |");
        md.AppendLine("|---|---|---|---|---|---|---|---|");
        for (int i = 0; i < rows.Count; i++)
        {
            VerificationRow r = rows[i];
            md.AppendLine("| " + Cell(r.Id) + " | " + Cell(r.Item) + " | " + Cell(r.Kind) + " | " + Cell(r.Reference)
                + " | " + Cell(r.Measured) + " | " + Cell(r.Tolerance) + " | " + (r.Pass ? "PASS" : "FAIL")
                + " | " + Cell(r.Analysis) + " |");
        }
        if (observations.Count > 0)
        {
            md.AppendLine();
            md.AppendLine("## 관찰 기록 (판정 대상 아님)");
            md.AppendLine();
            for (int i = 0; i < observations.Count; i++) md.AppendLine("- " + observations[i]);
        }
        File.WriteAllText(mdPath, md.ToString(), new UTF8Encoding(false));

        StringBuilder csv = new StringBuilder();
        csv.AppendLine("id,item,kind,reference,measured,tolerance,verdict,analysis");
        for (int i = 0; i < rows.Count; i++)
        {
            VerificationRow r = rows[i];
            csv.AppendLine(Csv(r.Id) + "," + Csv(r.Item) + "," + Csv(r.Kind) + "," + Csv(r.Reference) + ","
                + Csv(r.Measured) + "," + Csv(r.Tolerance) + "," + (r.Pass ? "PASS" : "FAIL") + "," + Csv(r.Analysis));
        }
        File.WriteAllText(csvPath, csv.ToString(), new UTF8Encoding(true));   // 엑셀이 한글을 읽도록 BOM

        if (seriesCount > 0)
        {
            string seriesPath = Path.Combine(outDir, moduleId + "_" + stamp + "_series.csv");
            File.WriteAllText(seriesPath, "series,case,x,y\n" + series.ToString(), new UTF8Encoding(true));
        }

        return mdPath;
    }

    // 표 칸 안의 세로막대·줄바꿈은 표를 깨뜨리므로 바꾼다
    static string Cell(string s)
    {
        if (s == null) return "";
        return s.Replace("|", "\\|").Replace("\r", " ").Replace("\n", " ");
    }

    static string Csv(string s)
    {
        if (s == null) return "";
        return "\"" + s.Replace("\"", "\"\"") + "\"";
    }

    /// <summary>
    /// 커밋 해시와 미커밋 변경 여부. git 을 못 부르면 "미확인".
    /// docs/results 는 이 기록기가 쓰는 출력 폴더라 변경 판정에서 뺀다.
    /// 빼지 않으면 한 번 실행 안에서도 앞 모듈의 결과 파일 때문에 뒤 모듈이 「미커밋」으로 찍힌다(계획서 Q-74).
    /// </summary>
    static string GitDescribe()
    {
        string hash = RunGit("rev-parse --short=7 HEAD");
        if (string.IsNullOrEmpty(hash)) return "미확인 (git 실행 실패)";
        // ":/" 는 저장소 전체, ":(exclude)docs/results" 는 작업 폴더(프로젝트 폴더) 기준 상대 경로다.
        string status = RunGit("status --porcelain -- \":/\" \":(exclude)docs/results\"");
        bool dirty = !string.IsNullOrEmpty(status);
        return hash.Trim() + (dirty ? " + 미커밋 변경 있음" : "");
    }

    static string RunGit(string args)
    {
        try
        {
            ProcessStartInfo psi = new ProcessStartInfo("git", args);
            psi.WorkingDirectory = Directory.GetParent(Application.dataPath).FullName;
            psi.RedirectStandardOutput = true;
            psi.UseShellExecute = false;
            psi.CreateNoWindow = true;
            using (Process p = Process.Start(psi))
            {
                string output = p.StandardOutput.ReadToEnd();
                p.WaitForExit(5000);
                return p.ExitCode == 0 ? output : null;
            }
        }
        catch (Exception)
        {
            return null;
        }
    }
}
