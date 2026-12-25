# 해상 구조 드론 자율비행 및 AI 조건부 투하 소프트웨어 (SIL)

실물 기체가 없는 환경에서 PX4 SITL 시뮬레이션을 구축해, 기존 팀 캡스톤 디자인의 한계(카메라 미장착·수동 투하)를 보완한 개인 소프트웨어 프로젝트입니다.

## 개발 환경
- Windows 11 / WSL2 (Ubuntu 22.04)
- PX4-Autopilot (`sihsim_quadx`), QGroundControl (QGC)
- Python (`mavsdk<4`, OpenCV, YOLOv8, PyULog, Matplotlib)

## 주요 파일
- `mission_drop_test.py` : 자동 이륙 → 목표 좌표 이동 → AUX 서보 투하 → RTL 복귀
- `ai_rescue_mission.py` : Offboard 속도 제어 기반 표적 중앙 정렬 및 조건부 투하
- `analyze_log.py` : PX4 비행 로그(`.ulg`) 파싱 및 궤적·고도 그래프 생성

## 검증 결과
![Flight Analysis](flight_analysis.png)

- 2D 궤적: 출발점(0, 0)에서 북동쪽 표적 지점까지 추종 이동 후 투하 및 RTL 복귀 완료
- 고도 안정성: 추종·유지 구간(8~20초) 약 4.7~5.0m 유지

## 트러블슈팅
- **WSL2–Windows QGC 연결 해제:** 호스트 IP(`172.18.192.1`) 확인 후 `mavlink start`로 UDP 14550 포워딩
- **MAVSDK 버전 충돌:** `v4.2.1` 네이티브 바인딩 `TypeError` 발생 → `mavsdk<4`로 고정 설치하여 해결
