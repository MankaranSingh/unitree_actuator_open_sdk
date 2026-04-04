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

TARGET_HZ = 400.0
TARGET_PERIOD_S = 1.0 / TARGET_HZ
REPORT_INTERVAL_S = 2.0

serial = SerialPort('/dev/ttyUSB0')
# A1 default serial bitrate is 4.8 Mbps.
serial.resetSerial(16, 4800000, 20000)

output_kp = 15.0
output_kd = 0.6
gear_ratio = queryGearRatio(MotorType.A1)
sin_counter = 0.0

rotor_kp = (output_kp / (gear_ratio * gear_ratio)) / 26.07
rotor_kd = (output_kd / (gear_ratio * gear_ratio)) * 100.0

# Read initial angle for each motor.
output_angle_c = []
for motor_id in motor_ids:
    cmd = MotorCmd()
    data = MotorData()
    cmd.motorType = MotorType.A1
    data.motorType = MotorType.A1
    cmd.mode = queryMotorMode(MotorType.A1, MotorMode.FOC)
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
foc_mode = queryMotorMode(MotorType.A1, MotorMode.FOC)
for motor_id in motor_ids:
    cmd = MotorCmd()
    data = MotorData()
    cmd.motorType = MotorType.A1
    data.motorType = MotorType.A1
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

while True:
    loop_start = time.perf_counter()
    sin_counter += 3 * 0.0001

    for i in range(num_motors):
        output_angle_d = output_angle_c[i] + 360.0 * math.sin(2 * math.pi * sin_counter)
        cmds[i].q = (output_angle_d * (math.pi / 180.0)) * gear_ratio

    send_ok = []
    for i in range(num_motors):
        send_ok.append(serial.sendRecv(cmds[i], datas[i]))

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

