import time

from unitree_actuator_open_sdk import (
    MotorCmd,
    MotorData,
    MotorMode,
    MotorType,
    SerialPort,
    queryGearRatio,
    queryMotorMode,
)


serial = SerialPort('/dev/ttyUSB0')
cmd = MotorCmd()
data = MotorData()

TARGET_HZ = 400.0
TARGET_PERIOD_S = 1.0 / TARGET_HZ
REPORT_INTERVAL_S = 2.0

report_t0 = time.perf_counter()
report_count = 0

while True:
    loop_start = time.perf_counter()
    data.motorType = MotorType.GO_2
    cmd.motorType = MotorType.GO_2
    cmd.mode = queryMotorMode(MotorType.GO_2, MotorMode.FOC)
    cmd.id = 0
    cmd.kp = 0.0
    cmd.kd = 0.01
    cmd.q = 0.0
    cmd.dq = -6.28 * queryGearRatio(MotorType.GO_2)
    cmd.tau = 0.0
    serial.sendRecv(cmd, data)

    now = time.perf_counter()
    elapsed = now - loop_start
    sleep_s = TARGET_PERIOD_S - elapsed
    if sleep_s > 0:
        time.sleep(sleep_s)

    report_count += 1
    report_now = time.perf_counter()
    report_elapsed = report_now - report_t0
    if report_elapsed >= REPORT_INTERVAL_S:
        print(f"loop_hz: {report_count / report_elapsed:.1f}")
        report_t0 = report_now
        report_count = 0

