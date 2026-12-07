# aerospace-simulation-

DHC-2 Beaver 고정익 6DOF 동역학 모델(MATLAB/Simulink) 기반의 비행제어·유도 설계 과제입니다.

## 구성

| 폴더 | 주제 | 핵심 내용 |
| :-- | :-- | :-- |
| [문제 1](문제%201) | SCAS 및 Autopilot 설계 | 트림 계산, Autopilot → CAS → SAS 3단 제어기 설계, 고도·속도·방위 명령 응답 검증 |
| [문제 2](문제%202) | Pursuit / PN 유도 법칙 설계 | 경로점(WP1~WP4) 추종, Pursuit · PN(N=3) · Hybrid(Pursuit→PN) 비교 |

## 공통 조건

- 기체: DeHavilland DHC-2 Beaver (`AC_param.mat`)
- 설계 기준점(트림): 고도 2,202 m, 대기속도 45 m/s, 수평 직선 정상비행
- 문제 2는 문제 1과 같은 트림·SAS·CAS·Autopilot 게인을 사용하되 폴더는 서로 독립적으로 실행됩니다.

## 실행 방법

각 문제 폴더에서 MATLAB(Simulink, Aerospace Toolbox 필요)으로 아래 순서대로 실행합니다.

| 문제 | 실행 순서 |
| :-- | :-- |
| 문제 1 | `build_problem1` → `run_problem1` |
| 문제 2 | `build_problem2` → `run_problem2` |

## 결과 문서

각 폴더의 `결과/` 안에 코드 분석, 설계 근거, 결과 그래프를 정리한 문서가 있습니다.

- [문제 1 코드 분석 및 결과](문제%201/결과/문제1_코드분석_및_결과.md)
- [문제 2 코드 분석 및 결과](문제%202/결과/문제2_코드분석_및_결과.md)
