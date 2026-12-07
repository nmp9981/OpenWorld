// 자동 생성 파일 — 손으로 고치지 말 것.
// 생성: python docs/reference/m1_reference.py --cs <이 파일 경로>
// 근거: docs/m1-answer-key.md (Python decimal 45자리 계산, 17 유효숫자로 반올림)
public static class M1ReferenceData
{
    public const double Mu = 398600.4418;
    public const double PerigeeRadius = 6778.1363;
    public const double InclinationDeg = 51.6;
    public const double RaanDeg = 30.0;
    public const double OneDay = 86400.0;

    public sealed class Checkpoint
    {
        public string Label; public double Time;
        public double Rx, Ry, Rz, Vx, Vy, Vz;
    }

    public sealed class OrbitCase
    {
        public string Name; public double E; public double ArgpDeg;
        public double A, P, N, Period, Energy, AngMom;
        public double R0x, R0y, R0z, V0x, V0y, V0z;
        public double Hx, Hy, Hz;
        public Checkpoint[] Checkpoints;
    }

    public static readonly OrbitCase[] Cases =
    {
        new OrbitCase
        {
            Name = "ORB-A", E = 0.0, ArgpDeg = 0.0,
            A = 6.77813630000000000e3, P = 6.77813630000000000e3, N = 1.13136682887085265e-3,
            Period = 5.55362341094129979e3, Energy = -2.94033952813843534e1, AngMom = 5.19785352213836182e4,
            R0x = 5.87003822611346097e3, R0y = 3.38906815000000000e3, R0z = 0.0,
            V0x = -2.38165406727513048e0, V0y = 4.12514585057359096e0, V0z = 6.00979917951473815e0,
            Hx = 2.03676189871895315e4, Hy = -3.52777509150168267e4, Hz = 3.22863517748804080e4,
            Checkpoints = new Checkpoint[]
            {
                new Checkpoint { Label = "M=90deg", Time = 1.38840585273532495e3,
                    Rx = -2.10511215858441979e3, Ry = 3.64616121429920678e3, Rz = 5.31198107117277560e3,
                    Vx = -6.64116653322867142e0, Vy = -3.83427928569270717e0, Vz = 0.0 },
                new Checkpoint { Label = "M=180deg", Time = 2.77681170547064989e3,
                    Rx = -5.87003822611346097e3, Ry = -3.38906815000000000e3, Rz = 0.0,
                    Vx = 2.38165406727513048e0, Vy = -4.12514585057359096e0, Vz = -6.00979917951473815e0 },
                new Checkpoint { Label = "t=1day", Time = 8.64000000000000000e4,
                    Rx = -4.74925765992286076e3, Ry = -4.45786684711695455e3, Rz = -1.87486174274725272e3,
                    Vx = 4.57237360565099740e0, Vy = -2.50635360680969101e0, Vz = -5.62302247645755520e0 },
            }
        },
        new OrbitCase
        {
            Name = "ORB-B", E = 1.00000000000000000e-1, ArgpDeg = 45.0,
            A = 7.53126255555555556e3, P = 7.45594993000000000e3, N = 9.65977933066336567e-4,
            Period = 6.50448120200288418e3, Energy = -2.64630557532459181e1, AngMom = 5.45155476551110057e4,
            R0x = 2.66220475301578657e3, R0y = 4.97465839069869305e3, R0z = 3.75613783696085017e3,
            V0x = -6.69150284867918767e0, V0y = 2.15712417841632288e-1, V0z = 4.45698635828659575e0,
            Hx = 2.13617390099227612e4, Hy = -3.69996173032123078e4, Hz = 3.38622114166286487e4,
            Checkpoints = new Checkpoint[]
            {
                new Checkpoint { Label = "M=90deg", Time = 1.62612030050072105e3,
                    Rx = -6.79327499716342447e3, Ry = -9.01853557326151223e2, Rz = 3.30007776670352922e3,
                    Vx = -2.22288341278396128e0, Vy = -5.27976958756205583e0, Vz = -4.36666102683849209e0 },
                new Checkpoint { Label = "M=180deg", Time = 3.25224060100144209e3,
                    Rx = -3.25380580924151692e3, Ry = -6.08013803307618039e3, Rz = -4.59083513406326132e3,
                    Vx = 5.47486596710115355e0, Vy = -1.76491978234062781e-1, Vz = -3.64662520223448744e0 },
                new Checkpoint { Label = "t=1day", Time = 8.64000000000000000e4,
                    Rx = -7.12956279756091270e3, Ry = -2.01400385782935901e3, Rz = 2.29702918077213996e3,
                    Vx = -8.98651894228721030e-1, Vy = -5.00340635342390124e0, Vz = -4.90007433425854472e0 },
            }
        },
        new OrbitCase
        {
            Name = "ORB-C", E = 7.00000000000000000e-1, ArgpDeg = 45.0,
            A = 2.25937876666666667e4, P = 1.15228317100000000e4, N = 1.85902539895695905e-4,
            Period = 3.37982757562370317e4, Energy = -8.82101858441530602e0, AngMom = 6.77717183668309349e4,
            R0x = 2.66220475301578657e3, R0y = 4.97465839069869305e3, R0z = 3.75613783696085017e3,
            V0x = -8.31862956565229079e0, V0y = 2.68165722605937417e-1, V0z = 5.54076107149384459e0,
            Hx = 2.65561261379074260e4, Hy = -4.59965597230635276e4, Hz = 4.20962524292038324e4,
            Checkpoints = new Checkpoint[]
            {
                new Checkpoint { Label = "M=90deg", Time = 8.44956893905925792e3,
                    Rx = -2.23039433575853345e4, Ry = -2.03891998047760443e4, Rz = -8.20801599691502226e3,
                    Vx = -2.44243714003279434e-4, Vy = -1.88761384873099238e0, Vz = -2.06235120587909800e0 },
                new Checkpoint { Label = "M=180deg", Time = 1.68991378781185158e4,
                    Rx = -1.50858269337561239e4, Ry = -2.81897308806259273e4, Rz = -2.12847810761114843e4,
                    Vx = 1.46799345276216896e0, Vy = -4.73233628128124854e-2, Vz = -9.77781365557737281e-1 },
                new Checkpoint { Label = "t=1day", Time = 8.64000000000000000e4,
                    Rx = -1.21094107840977943e4, Ry = -2.79190677541899577e4, Rz = -2.28666917262645208e4,
                    Vx = 1.65209165930096746e0, Vy = 3.32683944312335858e-1, Vz = -6.78702638206669836e-1 },
            }
        },
    };
}
