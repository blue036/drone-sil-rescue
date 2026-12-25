import glob
import os
import numpy as np
import matplotlib.pyplot as plt
from pyulog import ULog

# 1. 가장 최근 생성된 .ulg 파일 자동 탐색
log_files = glob.glob(
    os.path.expanduser("~/PX4-Autopilot/build/**/*.ulg"),
    recursive=True
)
if not log_files:
    raise FileNotFoundError(".ulg 로그 파일을 찾을 수 없습니다.")

latest_log = max(log_files, key=os.path.getmtime)
print(f"분석할 로그 파일: {latest_log}")

# 2. ULog 데이터 로드
ulog = ULog(latest_log)

# 로컬 위치 데이터 (vehicle_local_position) 추출
pos_data = ulog.get_dataset("vehicle_local_position").data
t = (pos_data["timestamp"] - pos_data["timestamp"][0]) * 1e-6  # 초(sec) 단위 변환
x = pos_data["x"]  # North (m)
y = pos_data["y"]  # East (m)
alt = -pos_data["z"]  # NED 좌표계이므로 부호 반전 -> 고도(m)

# 액추에이터 출력 데이터 (actuator_outputs)로 투하 시점 탐색 시도
drop_idx = None
try:
    act_data = ulog.get_dataset("actuator_outputs").data
    act_t = (act_data["timestamp"] - pos_data["timestamp"][0]) * 1e-6
    # output[0] 등이 아니라 AUX/서보 명령이 튄 시점을 간단히 탐색 (환경에 따라 인덱스 상이)
    # 여기서는 로그에 값이 기록된 경우 최대 변화 시점 참고용으로만 활용
    ch = act_data.get("output[0]")
    if ch is not None and np.ptp(ch) > 100:
        peak_t = act_t[np.argmax(ch)]
        drop_idx = int(np.argmin(np.abs(t - peak_t)))
except Exception:
    pass

# 3. 그래프 생성 (1행 2열: 2D 비행 궤적 / 시간별 고도 변화)
fig, axes = plt.subplots(1, 2, figsize=(13, 5))

# [왼쪽] XY 비행 궤적
axes[0].plot(y, x, label="Flight Path", color="#1f77b4", linewidth=2)
axes[0].scatter(y[0], x[0], color="green", s=80, zorder=5, label="Takeoff/Home")
if drop_idx is not None:
    axes[0].scatter(y[drop_idx], x[drop_idx], color="red", s=90, marker="X", zorder=6, label="Actuator Peak")
axes[0].set_title("2D Flight Trajectory (NED)")
axes[0].set_xlabel("East (m)")
axes[0].set_ylabel("North (m)")
axes[0].grid(True, linestyle="--", alpha=0.6)
axes[0].legend()
axes[0].axis("equal")

# [오른쪽] 고도 안정성 그래프
axes[1].plot(t, alt, label="Actual Altitude", color="#2ca02c", linewidth=2)
axes[1].axhline(10.0, color="red", linestyle="--", linewidth=1.2, label="Target Alt (10m)")
if drop_idx is not None:
    axes[1].axvline(t[drop_idx], color="orange", linestyle=":", linewidth=1.5, label="Actuator Peak")
axes[1].set_title("Altitude Stability Over Time")
axes[1].set_xlabel("Time (s)")
axes[1].set_ylabel("Altitude (m)")
axes[1].grid(True, linestyle="--", alpha=0.6)
axes[1].legend()

plt.tight_layout()
output_path = "flight_analysis.png"
plt.savefig(output_path, dpi=150)
print(f"그래프 저장 완료: {os.path.abspath(output_path)}")

# 간단한 정량 지표 출력 (포트폴리오 기재용)
print(f"- 최대 고도: {np.max(alt):.2f} m")
print(f"- 평균 고도(이륙 후 5m 이상 구간): {np.mean(alt[alt > 5.0]):.2f} m")
print(f"- 고도 표준편차(5m 이상 구간): {np.std(alt[alt > 5.0]):.2f} m")
print(f"- 총 비행 시간: {t[-1]:.1f} s")
