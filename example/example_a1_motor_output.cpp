#include <unistd.h>
#include "serialPort/SerialPort.h"
#include "unitreeMotor/unitreeMotor.h"
#include <math.h>
#include <cstdlib>
#define PI 3.1415926

int main(int argc, char** argv) {

  int motor_id = 0;
  if (argc > 1) {
    motor_id = std::atoi(argv[1]);
  }

  // A1 default serial bitrate is 4.8 Mbps.
  SerialPort  serial("/dev/ttyUSB0", 16, 4800000);
  MotorCmd    cmd;
  MotorData   data;

  float output_kp = 15;
  float output_kd = 0.6;
  float rotor_kp = 0;
  float rotor_kd = 0;
  float gear_ratio = queryGearRatio(MotorType::A1);
  float sin_counter = 0.0;

  rotor_kp = (output_kp / (gear_ratio * gear_ratio)) / 26.07;
  rotor_kd = (output_kd / (gear_ratio * gear_ratio)) * 100.0;

  cmd.motorType = MotorType::A1;
  data.motorType = MotorType::A1;
  cmd.mode  = queryMotorMode(MotorType::A1,MotorMode::FOC);
  cmd.id    = motor_id;
  cmd.kp    = 0.0;
  cmd.kd    = 0.0;
  cmd.q     = 0.0;
  cmd.dq    = 0.0;
  cmd.tau   = 0.0;
  std::cout << "Using motor id: " << motor_id << std::endl;
  if (!serial.sendRecv(&cmd,&data)) {
    std::cerr << "init sendRecv failed" << std::endl;
  }
  float output_angle_c;
  output_angle_c = (data.q / gear_ratio) * (180/PI);
  while(true) 
  {
    sin_counter+= 3 * 0.0001;
    float output_angle_d;
    output_angle_d = output_angle_c + 360 * sin(2*PI*sin_counter);
    float rotor_angle_d = (output_angle_d * (PI/180)) * gear_ratio;
    cmd.motorType = MotorType::A1;
    data.motorType = MotorType::A1;
    cmd.mode  = queryMotorMode(MotorType::A1,MotorMode::FOC);
    cmd.id    = motor_id;
    cmd.kp    = rotor_kp;
    cmd.kd    = rotor_kd;
    cmd.q     = rotor_angle_d;
    cmd.dq    = 0.0;
    cmd.tau   = 0.0;
    const bool ok = serial.sendRecv(&cmd,&data);


    std::cout <<  std::endl;
    std::cout <<  "sendRecv.ok: " << ok << std::endl;
    std::cout <<  "cmd.q(rotor rad): " << cmd.q << std::endl;
    std::cout <<  "cmd.kp(rotor): " << cmd.kp << std::endl;
    std::cout <<  "cmd.kd(rotor): " << cmd.kd << std::endl;
    std::cout <<  "motor.mode: " << (int)data.mode << std::endl;
    std::cout <<  "motor.q: "    << data.q / gear_ratio    <<  std::endl;
    std::cout <<  "motor.temp: "   << data.temp   <<  std::endl;
    std::cout <<  "motor.W: "      << data.dq / gear_ratio     <<  std::endl;
    std::cout <<  "motor.merror: " << data.merror <<  std::endl;
    std::cout <<  "rotor_kp: " << rotor_kp <<  std::endl;
    std::cout <<  "rotor_kd: " << rotor_kd <<  std::endl;
    std::cout <<  std::endl;

    usleep(200);
  }

}
