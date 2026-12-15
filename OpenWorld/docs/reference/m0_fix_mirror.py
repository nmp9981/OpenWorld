# M0 결함 F-01·F-02 수정식의 Python 복제본 (2026-12-16)
# MathUtility.cs 에 넣은 fdlibm 방식 Sin·Cos·ArkTan·ArkTan2·ArkSin·ArkCos 와 같은 연산 순서다.
# 쓰임: C# 에 넣기 전에 Python math(≤0.5 ulp)와 비교해 ulp 를 미리 쟀다. 채점 보고서 7.2절.
import math, struct
def hi32(v): return struct.unpack('<q', struct.pack('<d', v))[0] >> 32
INVPIO2=6.36619772367581382433e-01
P1=1.57079632673412561417e+00; P1T=6.07710050650619224932e-11
P2=6.07710050630396597660e-11; P2T=2.02226624879595063154e-21
P3=2.02226624871116645580e-21; P3T=8.47842766036889956997e-32
S1=-1.66666666666666324348e-01;S2=8.33333333332248946124e-03;S3=-1.98412698298579493134e-04
S4=2.75573137070700676789e-06;S5=-2.50507602534068634195e-08;S6=1.58969099521155010221e-10
C1=4.16666666666666019037e-02;C2=-1.38888888888741095749e-03;C3=2.48015872894767294178e-05
C4=-2.75573143513906633035e-07;C5=2.08757232129817482790e-09;C6=-1.13596475577881948265e-11
def ksin(x,y):
    z=x*x; v=z*x; r=S2+z*(S3+z*(S4+z*(S5+z*S6)))
    return x-((z*(0.5*y-v*r)-y)-v*S1)
def kcos(x,y):
    z=x*x; r=z*(C1+z*(C2+z*(C3+z*(C4+z*(C5+z*C6)))))
    hz=0.5*z; w=1.0-hz
    return w+(((1.0-w)-hz)+(z*r-x*y))
def expo(v): return (hi32(v)>>20)&0x7ff
def red(x):
    n=float(round(x*INVPIO2))  # 반올림 방식은 결과에 무관(|r|≲π/4+)
    r=x-n*P1; w=n*P1T; y0=r-w
    j=expo(x)
    if j-expo(y0)>16:
        t=r; w=n*P2; r=t-w; w=n*P2T-((t-r)-w); y0=r-w
        if j-expo(y0)>49:
            t=r; w=n*P3; r=t-w; w=n*P3T-((t-r)-w); y0=r-w
    y1=(r-y0)-w
    return int(n),y0,y1
def Sin(x):
    if abs(x)<=0.7853981633974483: return ksin(x,0.0) if abs(x)>=2**-27 else x
    n,a,b=red(x); q=n&3
    return [ksin(a,b),kcos(a,b),-ksin(a,b),-kcos(a,b)][q]
def Cos(x):
    if abs(x)<=0.7853981633974483: return kcos(x,0.0)
    n,a,b=red(x); q=n&3
    return [kcos(a,b),-ksin(a,b),-kcos(a,b),ksin(a,b)][q]
AHI=[4.63647609000806093515e-01,7.85398163397448278999e-01,9.82793723247329054082e-01,1.57079632679489655800e+00]
ALO=[2.26987774529616870924e-17,3.06161699786838301793e-17,1.39033110312309984516e-17,6.12323399573676603587e-17]
AT=[3.33333333333329318027e-01,-1.99999999998764832476e-01,1.42857142725034663711e-01,-1.11111104054623557880e-01,
    9.09088713343650656196e-02,-7.69187620504482999495e-02,6.66107313738753120669e-02,-5.83357013379057348645e-02,
    4.97687799461593236017e-02,-3.65315727442169155270e-02,1.62858201153657823623e-02]
def atan(x):
    neg=x<0; ax=abs(x)
    if ax>=2.0**66: z=AHI[3]+ALO[3]; return -z if neg else z
    if ax<0.4375:
        if ax<2**-27: return x
        i=-1
    elif ax<1.1875:
        if ax<0.6875: i=0; x=(2.0*ax-1.0)/(2.0+ax)
        else: i=1; x=(ax-1.0)/(ax+1.0)
    elif ax<2.4375: i=2; x=(ax-1.5)/(1.0+1.5*ax)
    else: i=3; x=-1.0/ax
    z=x*x; w=z*z
    s1=z*(AT[0]+w*(AT[2]+w*(AT[4]+w*(AT[6]+w*(AT[8]+w*AT[10])))))
    s2=w*(AT[1]+w*(AT[3]+w*(AT[5]+w*(AT[7]+w*AT[9]))))
    if i<0: return x-x*(s1+s2)
    z=AHI[i]-((x*(s1+s2)-ALO[i])-x)
    return -z if neg else z
PI=3.1415926535897931160; PILO=1.2246467991473531772e-16; PIO2=1.5707963267948965580
def atan2(y,x):
    if x==1.0: return atan(y)
    k=expo(y)-expo(x)
    if k>60: z=PIO2+0.5*PILO; return z if y>0 else -z   # |y/x| 아주 큼
    if x<0 and k<-60: z=0.0
    else: z=atan(abs(y/x))
    if x>0: return z if y>=0 else -z
    return (PI-(z-PILO)) if y>=0 else ((z-PILO)-PI)
def asin(x): return atan2(x, math.sqrt((1.0-x)*(1.0+x)))
def acos(x):
    if x==-1.0: return PI
    return 2.0*atan2(math.sqrt((1.0-x)*(1.0+x)),1.0+x)
