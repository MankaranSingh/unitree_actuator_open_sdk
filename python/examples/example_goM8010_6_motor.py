import math
import sys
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


motor_ids = [int(arg) for arg in sys.argv[1:]] if len(sys.argv) > 1 else [0]
num_motors = len(motor_ids)

TARGET_HZ = 600.0
TARGET_PERIOD_S = 1.0 / TARGET_HZ
REPORT_INTERVAL_S = 2.0
SLEEP_GUARD_S = 0.0002

serial = SerialPort('/dev/ttyUSB0')

output_kp = 10.0
output_kd = 2.0
output_tau = 0.0
gear_ratio = queryGearRatio(MotorType.GO_M8010_6)
sin_counter = 0.0

rotor_kp = output_kp / (gear_ratio * gear_ratio)
rotor_kd = output_kd / (gear_ratio * gear_ratio)
rotor_tau = output_tau / gear_ratio

# Read initial angle for each motor.
output_angle_c = []
for motor_id in motor_ids:
    cmd = MotorCmd()
    data = MotorData()
    cmd.motorType = MotorType.GO_M8010_6
    data.motorType = MotorType.GO_M8010_6
    cmd.mode = queryMotorMode(MotorType.GO_M8010_6, MotorMode.FOC)
    cmd.id = motor_id
    cmd.kp = 0.0
    cmd.kd = 0.0
    cmd.q = 0.0
    cmd.dq = 0.0
    cmd.tau = 0.0

    ok = serial.sendRecv(cmd, data)
    if not ok:
        raise RuntimeError(f"init sendRecv failed for motor id {motor_id}")
    output_angle_c.append((data.q / gear_ratio) * (180.0 / math.pi))

# Pre-build command and data arrays.
cmds = []
datas = []
foc_mode = queryMotorMode(MotorType.GO_M8010_6, MotorMode.FOC)
for motor_id in motor_ids:
    cmd = MotorCmd()
    data = MotorData()
    cmd.motorType = MotorType.GO_M8010_6
    data.motorType = MotorType.GO_M8010_6
    cmd.mode = foc_mode
    cmd.id = motor_id
    cmd.kp = rotor_kp
    cmd.kd = rotor_kd
    cmd.dq = 0.0
    cmd.tau = 0.0
    cmds.append(cmd)
    datas.append(data)

report_t0 = time.perf_counter()
report_count = 0
report_comm_s = 0.0
report_overruns = 0
report_send_fail = 0
next_tick = report_t0

while True:
    loop_start = time.perf_counter()
    sin_counter += 3 * 0.0001

    for i in range(num_motors):
        output_angle_d = output_angle_c[i] + 360.0 * math.sin(2 * math.pi * sin_counter)
        cmds[i].q = (output_angle_d * (math.pi / 180.0)) * gear_ratio

    comm_start = time.perf_counter()
    for i in range(num_motors):
        if not serial.sendRecv(cmds[i], datas[i]):
            report_send_fail += 1
    comm_end = time.perf_counter()
    report_comm_s += comm_end - comm_start

    next_tick += TARGET_PERIOD_S
    sleep_s = next_tick - comm_end
    if sleep_s > 0:
        if sleep_s > SLEEP_GUARD_S:
            time.sleep(sleep_s - SLEEP_GUARD_S)
        while True:
            now = time.perf_counter()
            if now >= next_tick:
                break
    else:
        report_overruns += 1
        now = comm_end
        next_tick = comm_end

    report_count += 1
    report_elapsed = now - report_t0
    if report_elapsed >= REPORT_INTERVAL_S:
        avg_comm_ms = 1000.0 * report_comm_s / report_count
        print(
            f"loop_hz: {report_count / report_elapsed:.1f}, "
            f"comm_ms: {avg_comm_ms:.3f}, "
            f"overruns: {report_overruns}/{report_count}, "
            f"send_fail: {report_send_fail}"
        )
        report_t0 = now
        report_count = 0
        report_comm_s = 0.0
        report_overruns = 0
        report_send_fail = 0

