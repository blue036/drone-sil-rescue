import asyncio
from mavsdk import System


async def run():
    drone = System()
    # PX4 SITL 기본 MAVSDK 수신 포트 연결 (WSL2 내부 통신)
    await drone.connect(system_address="udp://:14540")

    print("드론 연결 대기 중...")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("드론 연결 완료!")
            break

    print("GPS 및 홈 위치 확보 대기 중...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print("GPS 정상 확인!")
            break

    # 현재 홈 위치(이륙 지점) 가져오기
    async for home in drone.telemetry.home():
        home_lat = home.latitude_deg
        home_lon = home.longitude_deg
        home_alt = home.absolute_altitude_m
        break

    # 목표 좌표 설정 (현재 위치에서 북쪽으로 약 22m, 동쪽으로 약 22m 이동)
    target_lat = home_lat + 0.0002
    target_lon = home_lon + 0.0002
    target_alt = home_alt + 10.0  # 이륙 고도 + 10m

    print("시동(Arming)...")
    await drone.action.arm()

    print("이륙(Takeoff)...")
    await drone.action.set_takeoff_altitude(10.0)
    await drone.action.takeoff()
    await asyncio.sleep(8)

    print(f"목표 좌표로 이동 중: ({target_lat:.6f}, {target_lon:.6f})")
    await drone.action.goto_location(target_lat, target_lon, target_alt, 0.0)
    await asyncio.sleep(10)

    print("AUX 서보 투하 명령 실행 (Actuator 1 -> 1.0)...")
    # 첫 번째 액추에이터 출력값을 최대로 설정하여 투하 모사
    await drone.action.set_actuator(1, 1.0)
    await asyncio.sleep(3)

    print("서보 원위치 복귀 (Actuator 1 -> -1.0)...")
    await drone.action.set_actuator(1, -1.0)
    await asyncio.sleep(1)

    print("자동 복귀(RTL) 시작...")
    await drone.action.return_to_launch()

    # 착륙 후 자동 시동 해제될 때까지 대기
    async for armed in drone.telemetry.armed():
        if not armed:
            print("착륙 및 시동 해제 완료! 미션 종료.")
            break


if __name__ == "__main__":
    asyncio.run(run())
