#include <unistd.h>
#include "serialPort/SerialPort.h"
#include "unitreeMotor/unitreeMotor.h"
#include <math.h>
#include <cstdlib>
#include <vector>
#define PI 3.1415926

int main(int argc, char** argv) {

  std::vector<int> motor_ids;
  if (argc > 1) {
    for (int i = 1; i < argc; i++) {
      motor_ids.push_back(std::atoi(argv[i]));
    }
  } else {
    motor_ids.push_back(0);
  }

  int num_motors = motor_ids.size();

  SerialPort  serial("/dev/ttyUSB0");
  MotorCmd    cmd;
  MotorData   data;

  float output_kp = 10.0;
  float output_kd = 0.3;
  float output_tau = 0.0;
  float gear_ratio = queryGearRatio(MotorType::GO_M8010_6);
  float sin_counter = 0.0;

  // Match the working Python example: API commands are rotor-side.
  float rotor_kp = output_kp / (gear_ratio * gear_ratio);
  float rotor_kd = output_kd / (gear_ratio * gear_ratio);
  float rotor_tau = output_tau / gear_ratio;

  // Read initial angle for each motor
  std::vector<float> output_angle_c(num_motors);
  for (int i = 0; i < num_motors; i++) {
    cmd.motorType = MotorType::GO_M8010_6;
    data.motorType = MotorType::GO_M8010_6;
    cmd.mode = queryMotorMode(MotorType::GO_M8010_6, MotorMode::FOC);
    cmd.id = motor_ids[i];
    cmd.kp = 0.0;
    cmd.kd = 0.0;
    cmd.q = 0.0;
    cmd.dq = 0.0;
    cmd.tau = 0.0;

    std::cout << "Using motor id: " << motor_ids[i] << std::endl;
    if (!serial.sendRecv(&cmd, &data)) {
      std::cerr << "init sendRecv failed for motor id " << motor_ids[i] << std::endl;
    }
    output_angle_c[i] = (data.q / gear_ratio) * (180 / PI);
  }

  // Pre-build command and data vectors to avoid per-iteration setup overhead
  std::vector<MotorCmd> cmds(num_motors);
  std::vector<MotorData> datas(num_motors);
  int foc_mode = queryMotorMode(MotorType::GO_M8010_6, MotorMode::FOC);
  for (int i = 0; i < num_motors; i++) {
    cmds[i].motorType = MotorType::GO_M8010_6;
    datas[i].motorType = MotorType::GO_M8010_6;
    cmds[i].mode = foc_mode;
    cmds[i].id = motor_ids[i];
    cmds[i].kp = rotor_kp;
    cmds[i].kd = rotor_kd;
    cmds[i].dq = 0.0;
    cmds[i].tau = rotor_tau;
  }

  while(true) 
  {
    sin_counter += 3 * 0.0001;

    for (int i = 0; i < num_motors; i++) {
      float output_angle_d = output_angle_c[i] + 360 * sin(2 * PI * sin_counter);
      cmds[i].q = (output_angle_d * (PI / 180)) * gear_ratio;
    }

    // Send to all motors sequentially (inherent serial bus constraint)
    const bool ok = serial.sendRecv(cmds, datas);

    for (int i = 0; i < num_motors; i++) {
      std::cout <<  std::endl;
      std::cout <<  "motor_id: " << motor_ids[i] << std::endl;
      std::cout <<  "sendRecv.ok: " << ok << std::endl;
      std::cout <<  "cmd.q(rotor rad): " << cmds[i].q << std::endl;
      std::cout <<  "cmd.kp(rotor): " << cmds[i].kp << std::endl;
      std::cout <<  "cmd.kd(rotor): " << cmds[i].kd << std::endl;
      std::cout <<  "motor.mode: " << (int)datas[i].mode << std::endl;
      std::cout <<  "motor.q: "    << datas[i].q / gear_ratio    <<  std::endl;
      std::cout <<  "motor.temp: "   << datas[i].temp   <<  std::endl;
      std::cout <<  "motor.W: "      << datas[i].dq / gear_ratio      <<  std::endl;
      std::cout <<  "motor.merror: " << datas[i].merror <<  std::endl;
      std::cout <<  std::endl;
    }

    usleep(200);
  }

}
