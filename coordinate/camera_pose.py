"""Pan 90 / Tilt 10 전방 카메라 전용 서보 초기화."""
from time import sleep


def initialize_camera_pose():
    # Raspbot_Lib.Ctrl_Servo와 같은 버스·주소·레지스터로 전송한다.
    # 드라이버가 I2C 예외를 출력만 하고 무시하므로 여기서는 직접 오류를 확인한다.
    try:
        from smbus import SMBus
        bus = SMBus(1)
        try:
            bus.write_i2c_block_data(0x2B, 0x02, [1, 90])
            sleep(0.5)
            bus.write_i2c_block_data(0x2B, 0x02, [2, 10])
        finally:
            bus.close()
    except (ImportError, OSError) as exc:
        raise SystemExit(f"카메라 서보 초기화 실패, 실행 중단 ({exc})") from exc

    sleep(1.0)
    print("Camera servo commands sent: pan=90 tilt=10 (no angle feedback)", flush=True)
