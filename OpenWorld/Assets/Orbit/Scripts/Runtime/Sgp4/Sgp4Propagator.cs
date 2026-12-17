/// <summary>SGP4 결과 코드. 번호는 Vallado 외(2006) C++ 코드와 같다.</summary>
public enum Sgp4Error
{
    None = 0,
    /// <summary>평균 이심률 e ≥ 1 또는 e &lt; −0.001</summary>
    MeanEccentricity = 1,
    /// <summary>평균운동 n ≤ 0</summary>
    MeanMotion = 2,
    /// <summary>섭동 이심률이 [0, 1] 밖 (심우주 경로에서만 생긴다)</summary>
    PerturbedEccentricity = 3,
    /// <summary>반통로 p &lt; 0</summary>
    SemiLatusRectum = 4,
    /// <summary>위성이 지표 아래로 내려갔다 (추락)</summary>
    Decayed = 6,
    /// <summary>주기 225분 이상(심우주). 이 구현은 저궤도만 다룬다 (Q-80)</summary>
    DeepSpaceNotSupported = 100,
}

/// <summary>한 시각의 SGP4 결과. Error 가 None 이 아니면 위치·속도를 쓰지 않는다.</summary>
public readonly struct Sgp4State
{
    public readonly Sgp4Error Error;
    /// <summary>TEME 위치 [km]</summary>
    public readonly Vector3D Position;
    /// <summary>TEME 속도 [km/s]</summary>
    public readonly Vector3D Velocity;

    public Sgp4State(Sgp4Error error, Vector3D position, Vector3D velocity)
    {
        Error = error;
        Position = position;
        Velocity = velocity;
    }
}

/// <summary>
/// SGP4 저궤도 전파기 (주기 225분 미만). 상수는 WGS-72, 좌표는 TEME.
/// 근거: docs/m7-answer-key.md 2.2~2.4절. 식과 연산 순서는 Vallado, Crawford, Hujsak, Kelso (2006)
/// AIAA 2006-6753 의 C++ 코드(SGP4.cpp: getgravconst wgs72, initl, sgp4init, sgp4)의 method = 'n' 경로를 따른다.
/// 운용 모드 'a'·'i' 의 차이는 심우주 경로에만 있으므로 이 구현에는 모드 인자가 없다(정답지 1.2절).
/// 변수 이름은 C++ 코드와 맞춰 두었다(대조하기 쉽게). 단위: 길이 = 지구 반지름, 시간 = 분.
/// </summary>
public sealed class Sgp4Propagator
{
    // ── WGS-72 상수 (getgravconst, wgs72) ──
    public const double Mu = 398600.8;                // km³/s²
    public const double RadiusEarthKm = 6378.135;     // km
    public const double J2 = 0.001082616;
    public const double J3 = -0.00000253881;
    public const double J4 = -0.00000165597;
    public static readonly double Xke = 60.0 / MathUtility.Sqrt(RadiusEarthKm * RadiusEarthKm * RadiusEarthKm / Mu);
    static readonly double J3OverJ2 = J3 / J2;
    static readonly double VKmPerSec = RadiusEarthKm * Xke / 60.0;

    const double TwoPi = 2.0 * ConstUtility.PI;
    const double X2o3 = 2.0 / 3.0;
    const double Temp4 = 1.5e-12;

    // ── TLE 평균 요소 (라디안, rad/min) ──
    readonly double bstar, ecco, argpo, inclo, mo, nodeo;

    // ── 초기화 결과 ──
    public TwoLineElement Tle { get; }
    /// <summary>초기화 단계의 오류 (심우주면 DeepSpaceNotSupported, t = 0 전파 오류면 그 코드)</summary>
    public Sgp4Error InitError { get; private set; }
    /// <summary>Brouwer 평균운동 n₀″ [rad/min]</summary>
    public double NoUnkozai { get; private set; }
    /// <summary>Brouwer 장반경 a₀″ [지구 반지름]</summary>
    public double SemiMajorAxisEarthRadii { get; private set; }
    public double SemiMajorAxisKm => SemiMajorAxisEarthRadii * RadiusEarthKm;
    /// <summary>근지점 고도 [km] = (a₀″(1 − e) − 1) Rₑ</summary>
    public double PerigeeAltitudeKm { get; private set; }
    /// <summary>주기 2π / n₀″ [min]</summary>
    public double PeriodMinutes { get; private set; }
    /// <summary>단순 항력 (근지점 220 km 미만)</summary>
    public bool IsSimplified { get; private set; }
    /// <summary>대기 매개변수 s 를 조정했는지 (근지점 156 km 미만)</summary>
    public bool SFourAdjusted { get; private set; }
    /// <summary>대기 매개변수 s 의 고도 [km] (조정하지 않으면 78)</summary>
    public double SFourKm { get; private set; }
    /// <summary>e ≤ 1×10⁻⁴ 이라 C3·xmcof 를 0 으로 둔 경우</summary>
    public bool LowEccentricity { get; private set; }

    double con41, cc1, cc4, cc5, d2, d3, d4, delmo, eta, argpdot, omgcof, sinmao,
           t2cof, t3cof, t4cof, t5cof, x1mth2, x7thm1, mdot, nodedot, xlcof, xmcof, nodecf, aycof;

    public Sgp4Propagator(TwoLineElement tle)
    {
        Tle = tle;
        bstar = tle.Bstar;
        ecco = tle.Eccentricity;
        argpo = tle.ArgumentOfPerigee;
        inclo = tle.Inclination;
        mo = tle.MeanAnomaly;
        nodeo = tle.RightAscension;
        Initialize(tle.MeanMotion);
    }

    /// <summary>sgp4init 의 method = 'n' 부분</summary>
    void Initialize(double noKozai)
    {
        double ss = 78.0 / RadiusEarthKm + 1.0;
        double qzms2ttemp = (120.0 - 78.0) / RadiusEarthKm;
        double qzms2t = qzms2ttemp * qzms2ttemp * qzms2ttemp * qzms2ttemp;

        // ── initl: Kozai → Brouwer 평균운동 (정답지 2.2절) ──
        double eccsq = ecco * ecco;
        double omeosq = 1.0 - eccsq;
        double rteosq = MathUtility.Sqrt(omeosq);
        double cosio = MathUtility.Cos(inclo);
        double cosio2 = cosio * cosio;
        double ak = MathUtility.Pow(Xke / noKozai, X2o3);
        double d1 = 0.75 * J2 * (3.0 * cosio2 - 1.0) / (rteosq * omeosq);
        double del = d1 / (ak * ak);
        double adel = ak * (1.0 - del * del - del * (1.0 / 3.0 + 134.0 * del * del / 81.0));
        del = d1 / (adel * adel);
        double noUnkozai = noKozai / (1.0 + del);
        double ao = MathUtility.Pow(Xke / noUnkozai, X2o3);
        double sinio = MathUtility.Sin(inclo);
        double po = ao * omeosq;
        double con42 = 1.0 - 5.0 * cosio2;
        con41 = -con42 - cosio2 - cosio2;
        double posq = po * po;
        double rp = ao * (1.0 - ecco);

        NoUnkozai = noUnkozai;
        SemiMajorAxisEarthRadii = ao;
        PeriodMinutes = TwoPi / noUnkozai;
        PerigeeAltitudeKm = (rp - 1.0) * RadiusEarthKm;
        InitError = Sgp4Error.None;

        if (PeriodMinutes >= 225.0)
        {
            InitError = Sgp4Error.DeepSpaceNotSupported;
            return;
        }

        // ── 분기 조건 (정답지 2.3절) ──
        IsSimplified = rp < (220.0 / RadiusEarthKm + 1.0);
        double sfour = ss;
        double qzms24 = qzms2t;
        double perige = (rp - 1.0) * RadiusEarthKm;
        SFourKm = 78.0;
        if (perige < 156.0)
        {
            SFourAdjusted = true;
            sfour = perige - 78.0;
            if (perige < 98.0) sfour = 20.0;
            SFourKm = sfour;
            double qzms24temp = (120.0 - sfour) / RadiusEarthKm;
            qzms24 = qzms24temp * qzms24temp * qzms24temp * qzms24temp;
            sfour = sfour / RadiusEarthKm + 1.0;
        }
        LowEccentricity = !(ecco > 1.0e-4);

        // ── 항력·중력 계수 ──
        double pinvsq = 1.0 / posq;
        double tsi = 1.0 / (ao - sfour);
        eta = ao * ecco * tsi;
        double etasq = eta * eta;
        double eeta = ecco * eta;
        double psisq = MathUtility.Abs(1.0 - etasq);
        double coef = qzms24 * MathUtility.Pow(tsi, 4.0);
        double coef1 = coef / MathUtility.Pow(psisq, 3.5);
        double cc2 = coef1 * noUnkozai * (ao * (1.0 + 1.5 * etasq + eeta * (4.0 + etasq))
                     + 0.375 * J2 * tsi / psisq * con41 * (8.0 + 3.0 * etasq * (8.0 + etasq)));
        cc1 = bstar * cc2;
        double cc3 = 0.0;
        if (ecco > 1.0e-4)
            cc3 = -2.0 * coef * tsi * J3OverJ2 * noUnkozai * sinio / ecco;
        x1mth2 = 1.0 - cosio2;
        cc4 = 2.0 * noUnkozai * coef1 * ao * omeosq *
              (eta * (2.0 + 0.5 * etasq) + ecco * (0.5 + 2.0 * etasq)
               - J2 * tsi / (ao * psisq) *
                 (-3.0 * con41 * (1.0 - 2.0 * eeta + etasq * (1.5 - 0.5 * eeta))
                  + 0.75 * x1mth2 * (2.0 * etasq - eeta * (1.0 + etasq)) * MathUtility.Cos(2.0 * argpo)));
        cc5 = 2.0 * coef1 * ao * omeosq * (1.0 + 2.75 * (etasq + eeta) + eeta * etasq);

        double cosio4 = cosio2 * cosio2;
        double temp1 = 1.5 * J2 * pinvsq * noUnkozai;
        double temp2 = 0.5 * temp1 * J2 * pinvsq;
        double temp3 = -0.46875 * J4 * pinvsq * pinvsq * noUnkozai;
        mdot = noUnkozai + 0.5 * temp1 * rteosq * con41
               + 0.0625 * temp2 * rteosq * (13.0 - 78.0 * cosio2 + 137.0 * cosio4);
        argpdot = -0.5 * temp1 * con42 + 0.0625 * temp2 * (7.0 - 114.0 * cosio2 + 395.0 * cosio4)
                  + temp3 * (3.0 - 36.0 * cosio2 + 49.0 * cosio4);
        double xhdot1 = -temp1 * cosio;
        nodedot = xhdot1 + (0.5 * temp2 * (4.0 - 19.0 * cosio2) + 2.0 * temp3 * (3.0 - 7.0 * cosio2)) * cosio;
        omgcof = bstar * cc3 * MathUtility.Cos(argpo);
        xmcof = 0.0;
        if (ecco > 1.0e-4)
            xmcof = -X2o3 * coef * bstar / eeta;
        nodecf = 3.5 * omeosq * xhdot1 * cc1;
        t2cof = 1.5 * cc1;
        if (MathUtility.Abs(cosio + 1.0) > 1.5e-12)
            xlcof = -0.25 * J3OverJ2 * sinio * (3.0 + 5.0 * cosio) / (1.0 + cosio);
        else
            xlcof = -0.25 * J3OverJ2 * sinio * (3.0 + 5.0 * cosio) / Temp4;
        aycof = -0.5 * J3OverJ2 * sinio;
        double delmotemp = 1.0 + eta * MathUtility.Cos(mo);
        delmo = delmotemp * delmotemp * delmotemp;
        sinmao = MathUtility.Sin(mo);
        x7thm1 = 7.0 * cosio2 - 1.0;

        // 단순 항력이 아니면 고차 항력 계수 D2~D4 와 t³~t⁵ 계수
        if (!IsSimplified)
        {
            double cc1sq = cc1 * cc1;
            d2 = 4.0 * ao * tsi * cc1sq;
            double temp = d2 * tsi * cc1 / 3.0;
            d3 = (17.0 * ao + sfour) * temp;
            d4 = 0.5 * temp * ao * tsi * (221.0 * ao + 31.0 * sfour) * cc1;
            t3cof = d2 + 2.0 * cc1sq;
            t4cof = 0.25 * (3.0 * d3 + cc1 * (12.0 * d2 + 10.0 * cc1sq));
            t5cof = 0.2 * (3.0 * d4 + 12.0 * cc1 * d3 + 6.0 * d2 * d2 + 15.0 * cc1sq * (2.0 * d2 + cc1sq));
        }

        // sgp4init 처럼 t = 0 에서 한 번 돌려 오류를 확인한다
        Sgp4State first = Propagate(0.0);
        InitError = first.Error;
    }

    /// <summary>
    /// 기점 뒤 tsince [min] 의 TEME 위치·속도. 오류가 나면 Error 에 코드를 담는다(정답지 2.4절).
    /// 추락(Decayed)일 때도 C++ 처럼 위치·속도는 계산해 담지만, 쓰면 안 된다.
    /// </summary>
    public Sgp4State Propagate(double tsince)
    {
        if (PeriodMinutes >= 225.0)
            return new Sgp4State(Sgp4Error.DeepSpaceNotSupported, new Vector3D(0, 0, 0), new Vector3D(0, 0, 0));

        double t = tsince;

        // ── 1. 중력·항력의 영년 변화 ──
        double xmdf = mo + mdot * t;
        double argpdf = argpo + argpdot * t;
        double nodedf = nodeo + nodedot * t;
        double argpm = argpdf;
        double mm = xmdf;
        double t2 = t * t;
        double nodem = nodedf + nodecf * t2;
        double tempa = 1.0 - cc1 * t;
        double tempe = bstar * cc4 * t;
        double templ = t2cof * t2;

        if (!IsSimplified)
        {
            double delomg = omgcof * t;
            double delmtemp = 1.0 + eta * MathUtility.Cos(xmdf);
            double delm = xmcof * (delmtemp * delmtemp * delmtemp - delmo);
            double temp0 = delomg + delm;
            mm = xmdf + temp0;
            argpm = argpdf - temp0;
            double t3 = t2 * t;
            double t4 = t3 * t;
            tempa = tempa - d2 * t2 - d3 * t3 - d4 * t4;
            tempe = tempe + bstar * cc5 * (MathUtility.Sin(mm) - sinmao);
            templ = templ + t3cof * t3 + t4 * (t4cof + t * t5cof);
        }

        double nm = NoUnkozai;
        double em = ecco;
        double inclm = inclo;

        // ── 2. 오류 검사 ──
        if (nm <= 0.0) return Fail(Sgp4Error.MeanMotion);
        double am = MathUtility.Pow(Xke / nm, X2o3) * tempa * tempa;
        nm = Xke / MathUtility.Pow(am, 1.5);
        em = em - tempe;
        if (em >= 1.0 || em < -0.001) return Fail(Sgp4Error.MeanEccentricity);
        if (em < 1.0e-6) em = 1.0e-6;
        mm = mm + NoUnkozai * templ;
        double xlm = mm + argpm + nodem;

        nodem = Fmod(nodem, TwoPi);
        argpm = Fmod(argpm, TwoPi);
        xlm = Fmod(xlm, TwoPi);
        mm = Fmod(xlm - argpm - nodem, TwoPi);

        double sinim = MathUtility.Sin(inclm);
        double cosim = MathUtility.Cos(inclm);
        double ep = em;
        double xincp = inclm;
        double argpp = argpm;
        double nodep = nodem;
        double mp = mm;
        double sinip = sinim;
        double cosip = cosim;

        // ── 3. 장주기 주기항 ──
        double axnl = ep * MathUtility.Cos(argpp);
        double temp = 1.0 / (am * (1.0 - ep * ep));
        double aynl = ep * MathUtility.Sin(argpp) + temp * aycof;
        double xl = mp + argpp + nodep + temp * xlcof * axnl;

        // ── 4. 케플러 방정식 (E + ω 에 대한 뉴턴 반복) ──
        double u = Fmod(xl - nodep, TwoPi);
        double eo1 = u;
        double tem5 = 9999.9;
        int ktr = 1;
        double sineo1 = 0.0, coseo1 = 0.0;
        while (MathUtility.Abs(tem5) >= 1.0e-12 && ktr <= 10)
        {
            sineo1 = MathUtility.Sin(eo1);
            coseo1 = MathUtility.Cos(eo1);
            tem5 = 1.0 - coseo1 * axnl - sineo1 * aynl;
            tem5 = (u - aynl * coseo1 + axnl * sineo1 - eo1) / tem5;
            if (MathUtility.Abs(tem5) >= 0.95)
                tem5 = tem5 > 0.0 ? 0.95 : -0.95;
            eo1 = eo1 + tem5;
            ktr = ktr + 1;
        }

        // ── 5. 단주기 주기항 ──
        double ecose = axnl * coseo1 + aynl * sineo1;
        double esine = axnl * sineo1 - aynl * coseo1;
        double el2 = axnl * axnl + aynl * aynl;
        double pl = am * (1.0 - el2);
        if (pl < 0.0) return Fail(Sgp4Error.SemiLatusRectum);

        double rl = am * (1.0 - ecose);
        double rdotl = MathUtility.Sqrt(am) * esine / rl;
        double rvdotl = MathUtility.Sqrt(pl) / rl;
        double betal = MathUtility.Sqrt(1.0 - el2);
        temp = esine / (1.0 + betal);
        double sinu = am / rl * (sineo1 - aynl - axnl * temp);
        double cosu = am / rl * (coseo1 - axnl + aynl * temp);
        double su = MathUtility.ArkTan2(sinu, cosu);
        double sin2u = (cosu + cosu) * sinu;
        double cos2u = 1.0 - 2.0 * sinu * sinu;
        temp = 1.0 / pl;
        double temp1 = 0.5 * J2 * temp;
        double temp2 = temp1 * temp;

        double mrt = rl * (1.0 - 1.5 * temp2 * betal * con41) + 0.5 * temp1 * x1mth2 * cos2u;
        su = su - 0.25 * temp2 * x7thm1 * sin2u;
        double xnode = nodep + 1.5 * temp2 * cosip * sin2u;
        double xinc = xincp + 1.5 * temp2 * cosip * sinip * cos2u;
        double mvt = rdotl - nm * temp1 * x1mth2 * sin2u / Xke;
        double rvdot = rvdotl + nm * temp1 * (x1mth2 * cos2u + 1.5 * con41) / Xke;

        // ── 6. 방향 벡터와 단위 변환 ──
        double sinsu = MathUtility.Sin(su);
        double cossu = MathUtility.Cos(su);
        double snod = MathUtility.Sin(xnode);
        double cnod = MathUtility.Cos(xnode);
        double sini = MathUtility.Sin(xinc);
        double cosi = MathUtility.Cos(xinc);
        double xmx = -snod * cosi;
        double xmy = cnod * cosi;
        double ux = xmx * sinsu + cnod * cossu;
        double uy = xmy * sinsu + snod * cossu;
        double uz = sini * sinsu;
        double vx = xmx * cossu - cnod * sinsu;
        double vy = xmy * cossu - snod * sinsu;
        double vz = sini * cossu;

        var r = new Vector3D((mrt * ux) * RadiusEarthKm, (mrt * uy) * RadiusEarthKm, (mrt * uz) * RadiusEarthKm);
        var v = new Vector3D((mvt * ux + rvdot * vx) * VKmPerSec,
                             (mvt * uy + rvdot * vy) * VKmPerSec,
                             (mvt * uz + rvdot * vz) * VKmPerSec);

        // ── 7. 추락 검사 ──
        if (mrt < 1.0) return new Sgp4State(Sgp4Error.Decayed, r, v);
        return new Sgp4State(Sgp4Error.None, r, v);
    }

    static Sgp4State Fail(Sgp4Error error)
    {
        return new Sgp4State(error, new Vector3D(0, 0, 0), new Vector3D(0, 0, 0));
    }

    /// <summary>
    /// C 의 fmod: x − trunc(x / y)·y, 부호는 x 를 따른다.
    /// 몫을 정수로 자른 뒤 곱해 빼므로 C 의 정확한 fmod 와 마지막 자리에서 다를 수 있다(각도 수백 rad 에서 1e-14 rad 수준).
    /// </summary>
    static double Fmod(double x, double y)
    {
        double q = x / y;
        double truncated = q >= 0.0 ? MathUtility.Floor(q) : -MathUtility.Floor(-q);
        return x - truncated * y;
    }
}
