# M7 기준 자료

M7 정답지([../../m7-answer-key.md](../../m7-answer-key.md))의 판정에 쓰는 외부 자료다. 받은 뒤 고치지 않는다.

## vallado2006/

Vallado, Crawford, Hujsak, Kelso (2006) 「Revisiting Spacetrack Report #3」 AIAA 2006-6753 의 공식 검증 자료에서 옮겼다.

| 항목 | 내용 |
|---|---|
| 원본 | celestrak.org/publications/AIAA/2006-6753/AIAA-2006-6753.zip (1,248,284 bytes, 서버 수정일 2023-05-10) |
| 원본 SHA-256 | 3642043b706c76be87cf012db3f22e04da6b80498d00f515e51879e0ffadc115 |
| 받은 날 | 2026-12-18 (한국 시각) |
| 옮긴 곳 | zip 의 `sgp4/cpp/testsgp4/TestSGP4/` |
| 실행 설정 | 운용 모드 `a`, 상수 WGS-72 (zip 의 `sgp4_CodeReadme.pdf` 의 검증 실행 안내) |
| 재배포 조건 | 미확인. CelesTrak 공개 배포 자료 |

| 파일 | SHA-256 |
|---|---|
| SGP4-VER.TLE | d246d1d9d768ace445a38a965713fa9ba52d80fd8a41a0502ff83d7acffe2881 |
| 00005.e | 5fd9b6dedbd755f0f336b143a076bbe6308e22c2f79f21910367963868b64869 |
| 06251.e | d806df44648b1009dfd0ba7d8ff5348638c35255df94945299ce7b29cb1718aa |
| 22312.e | 1887dbb63c6171764cb11ce491677fc9ef2310743be940ee6c9a707ef471425e |
| 28057.e | d58b215fe5b8f7366932039dd2b8045b2fd0e124ff4bbb3f96ce011e300c1953 |
| 28350.e | b0c4f0f8469a5a1ae5f5d8f83a4391fa304f57e38c0644c9b1d2425f75cbbd3b |
| 28872.e | 2f55c5c3e41937e6ff1b0ce864d763fadc0166d54db71bc1da70cd31855a5b06 |
| 29141.e | 417301ee82439ecd6417ef24d753e87654f41accdffd327b84761e4c89a049c7 |
| 29238.e | 407799532017eaab9041d6bb6db623e865e80e6b9b08dd2b4ce0160da3431288 |
| 88888.e | a1549d80a97e13bb1195c399197abb2e13947bb6be889fa17ab4576bd540d671 |

`.e` 는 STK 궤도력 형식이다. 좌표는 TEME, 시각은 기점 뒤 초, 위치는 km(소수 8자리), 속도는 km/s(소수 9자리)다. 저궤도(주기 225분 미만) 9개 사례만 옮겼다.

## iss_25544.tle

| 항목 | 내용 |
|---|---|
| 원본 | celestrak.org/NORAD/elements/gp.php?CATNR=25544&FORMAT=TLE |
| 받은 시각 | 2026-12-17 17:41:07 UTC |
| SHA-256 | adb73dce1653c54f638f9dbbedd3c791fc86cbd3cbe27240723bde716571036e |
| 기점 | 2026년 연중 351.38521832 일 (2026-12-17 09:14:42.86 UTC) |

판정에는 쓰지 않고 관찰 O-1~O-3 에만 쓴다.
