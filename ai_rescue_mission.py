import asyncio
import math
import numpy as np
import cv2
from mavsdk import System
from mavsdk.offboard import OffboardError, VelocityBodyYawspeed
from ultralytics import YOLO

# 화면 해상도 및 카메라 설정 (가상 테스트용)
FRAME_W, FRAME_H = 640, 480
CENTER_X, CENTER_Y = FRAME_W // 2, FRAME_H // 2

# P-제어 게인 (오차 픽셀 -> 기체 속도 m/s 변환)
KP_XY = 0.004
MAX_SPEED = 1.5          # 최대 추종 속도 (m/s)
DROP_TOLERANCE_PX = 35   # 화면 중앙 허용 오차 (반경 35px 이내)
HOLD_REQUIRED_FRAMES = 10 # 중앙 정렬 유지 프레임 수 (조건부 투하)


def create_simulated_frame(target_x: int, target_y: int) -> np.ndarray:
    """해상 조난자(붉은/주황색 구명조끼 객체)를 모사하는 가상 프레임 생성"""
    frame = np.full((FRAME_H, FRAME_W, 3), (180, 120, 40), dtype=np.uint8)  # 바다색 배경
    cv2.circle(frame, (target_x, target_y), 22, (0, 100, 255), -1)         # 조난자 모사
    return frame


def detect_target_sim(frame: np.ndarray, yolo_model):
    """
    실제 영상/이미지 입력 시 YOLO 탐지 결과를 반환합니다.
    가상 도형 프레임에서는 색상 기반 검출로 좌표를 바로 반환하여
    Offboard 제어 로직을 즉시 검증할 수 있게 구성했습니다.
    """
    # 실제 사람/해상 이미지 사용 시 주석 해제:
    # results = yolo_model(frame, classes=[0], verbose=False)  # class 0: person
    # for r in results:
    #     if len(r.boxes) > 0:
    #         x1, y1, x2, y2 = r.boxes[0].xyxy[0].cpu().numpy()
    #         return int((x1 + x2) / 2), int((y1 + y2) / 2), "YOLO"

    # 가상 테스트용 객체 검출 (BGR 기준 주황색 영역)
    lower = np.array([0, 80, 200])
    upper = np.array([50, 140, 255])
    mask = cv2.inRange(frame, lower, upper)
    moments = cv2.moments(mask)
    if moments["m00"] > 0:
        cx = int(moments["m10"] / moments["m00"])
        cy = int(moments["m01"] / moments["m00"])
        return cx, cy, "SIM_TARGET"
    return None, None, None


async def run():
    print("YOLOv8 모델 로드 중 (최초 실행 시 가중치 자동 다운로드)...")
    model = YOLO("yolov8n.pt")  # 가장 가벼운 나노 모델

    drone = System()
    await drone.connect(system_address="udp://:14540")

    print("드론 연결 대기 중...")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("드론 연결 완료!")
            break

    print("GPS 및 홈 위치 확인 중...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print("GPS 정상 확인!")
            break

    print("시동(Arming) 및 이륙(10m)...")
    await drone.action.arm()
    await drone.action.set_takeoff_altitude(10.0)
    await drone.action.takeoff()
    await asyncio.sleep(8)

    # Offboard 모드 진입 전 초기 속도 0 명령 전송 (PX4 필수 규칙)
    print("Offboard 모드 전환 중...")
    await drone.offboard.set_velocity_body(VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
    try:
        await drone.offboard.start()
        print("Offboard 모드 시작 완료!")
    except OffboardError as e:
        print(f"Offboard 시작 실패: {e._result.result}")
        await drone.action.return_to_launch()
        return

    # 가상 조난자 초기 위치 (화면 오른쪽 위 구석에 있다고 가정)
    target_x, target_y = 520, 110
    hold_count = 0
    dropped = False

    print("AI 표적 탐지 및 중앙 정렬(Offboard 제어) 시작...")
    for step in range(120):
        frame = create_simulated_frame(int(target_x), int(target_y))
        cx, cy, src = detect_target_sim(frame, model)

        if cx is not None and cy is not None:
            err_x = cx - CENTER_X  # +면 오른쪽, -면 왼쪽
            err_y = cy - CENTER_Y  # +면 아래(후진), -면 위(전진)
            dist_px = math.hypot(err_x, err_y)

            # P 제어: 기체 기준 전후(forward), 좌우(right) 속도 계산
            vy_right = max(-MAX_SPEED, min(MAX_SPEED, KP_XY * err_x))
            vx_forward = max(-MAX_SPEED, min(MAX_SPEED, -KP_XY * err_y))

            await drone.offboard.set_velocity_body(
                VelocityBodyYawspeed(vx_forward, vy_right, 0.0, 0.0)
            )

            # 드론 이동에 따라 카메라 속 표적이 중앙으로 가까워지는 효과 시뮬레이션
            target_x -= vy_right * 12.0
            target_y += vx_forward * 12.0

            print(
                f"[{step:03d}] {src} 오차: dx={err_x:+4d}px, dy={err_y:+4d}px "
                f"| 거리={dist_px:5.1f}px | 속도(fwd={vx_forward:+.2f}, right={vy_right:+.2f})"
            )

            if dist_px <= DROP_TOLERANCE_PX:
                hold_count += 1
                print(f"  -> 중앙 정렬 유지 중 ({hold_count}/{HOLD_REQUIRED_FRAMES})")
                if hold_count >= HOLD_REQUIRED_FRAMES:
                    print(">>> 투하 조건 충족! AUX 서보 투하 실행 (Actuator 1 -> 1.0) <<<")
                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0)
                    )
                    await drone.action.set_actuator(1, 1.0)
                    await asyncio.sleep(2)
                    await drone.action.set_actuator(1, -1.0)
                    dropped = True
                    break
            else:
                hold_count = 0
        else:
            await drone.offboard.set_velocity_body(VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
            print(f"[{step:03d}] 표적 미탐지 - 호버링 대기")

        await asyncio.sleep(0.2)

    if not dropped:
        print("최대 탐색 시간 초과 - 미투하 상태로 복귀합니다.")

    # Offboard 종료 후 자동 복귀(RTL)
    try:
        await drone.offboard.stop()
    except OffboardError:
        pass

    print("자동 복귀(RTL) 시작...")
    await drone.action.return_to_launch()

    async for armed in drone.telemetry.armed():
        if not armed:
            print("착륙 및 시동 해제 완료! AI 구조 미션 종료.")
            break


if __name__ == "__main__":
    asyncio.run(run())
