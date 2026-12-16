/// <summary>
/// 상태 n 개와 상태천이행렬 Φ (n×n) 를 함께 적분하는 적분기 (M4 의 6상태, M6 의 7상태 항력 포함).
/// 확장 상태 s 의 배치는 모든 구현이 같다: s[0..n-1] = 상태, s[n + n·i + j] = Φᵢⱼ (행 우선).
/// 필터와 배치는 이 약속만 알면 상태 크기에 상관없이 같은 코드를 쓴다.
/// </summary>
public interface IVariationalPropagator
{
    /// <summary>상태 개수 n (확장 상태 길이는 n + n²)</summary>
    int StateSize { get; }

    /// <summary>확장 상태 s 를 제자리에서 h 초 진행한다</summary>
    void Step(double[] s, double h);
}

/// <summary>확장 상태 [x, Φ] 를 다루는 도움 함수 (IVariationalPropagator 의 배치 약속)</summary>
public static class AugmentedState
{
    /// <summary>초기 상태 x0 (n개) 와 Φ(0) = I 로 확장 상태를 새로 만든다</summary>
    public static double[] Create(double[] x0, int n)
    {
        double[] s = new double[n + n * n];
        Reset(s, x0, n);
        return s;
    }

    /// <summary>이미 잡아 둔 확장 상태 s 를 [x0, I] 로 다시 채운다 (스텝마다 Φ 를 I 에서 다시 시작할 때)</summary>
    public static void Reset(double[] s, double[] x0, int n)
    {
        for (int i = 0; i < s.Length; i++) s[i] = 0.0;
        for (int i = 0; i < n; i++)
        {
            s[i] = x0[i];
            s[n + n * i + i] = 1.0;
        }
    }

    /// <summary>Φᵢⱼ (행 = 시각 t 의 상태 성분, 열 = 초기 상태 성분)</summary>
    public static double Phi(double[] s, int n, int i, int j)
    {
        return s[n + n * i + j];
    }
}
