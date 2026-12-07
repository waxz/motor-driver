#include "damiao.h"
#include "unistd.h"
#include <cmath>

#include <iostream>
#include <csignal>
#include <atomic>
#include <thread>
#include <chrono>
#include "SignalHandler.hpp"



damiao::Motor motor_1(damiao::DM4310,0x01, 0x11);
damiao::Motor motor_3(damiao::DM4310,0x03, 0x13);
std::shared_ptr<SerialPort> serial;
damiao::Motor_Control dm(serial);


int main(int argc, char  *argv[])
{
      // Register the handler for the SIGINT signal (Ctrl+C)
    SignalHandler::setup();

    std::cout << "Program running. Press Ctrl+C to stop.\n";


  serial = std::make_shared<SerialPort>("/dev/m1", B921600);
  dm = damiao::Motor_Control(serial);

  damiao::Motor M1 = motor_3;


  dm.addMotor(&M1);
  // dm.addMotor(&M2);
  dm.enable(M1);
  // dm.disable(M2);
  sleep(1);
  if(dm.switchControlMode(M1,damiao::VEL_MODE))
    std::cout << "Switch to VEL_MODE Success" << std::endl;
  // if(dm.switchControlMode(M1, damiao::MIT_MODE))
  //   std::cout << "Switch to MIT Success" << std::endl;
  if(dm.switchControlMode(M1, damiao::POS_VEL_MODE))
    std::cout << "Switch to POS_VEL_MODE Success" << std::endl;
  // std::cout<<"motor1 PMAX:"<<dm.read_motor_param(M1, damiao::PMAX)<<std::endl;
  // std::cout<<"motor2 UV_Value:"<<dm.read_motor_param(M1, damiao::UV_Value)<<std::endl;
  // std::cout<<"motor2 PMAX:"<<dm.read_motor_param(M2, damiao::PMAX)<<std::endl;
  // std::cout<<"motor2 UV_Value:"<<dm.read_motor_param(M2, damiao::UV_Value)<<std::endl;
  // if(dm.change_motor_param(M1, damiao::UV_Value, 12.6f))
  //   std::cout << "Change UV_Value Success" << std::endl;
  // std::cout<<"motor1 UV_Value:"<<dm.read_motor_param(M1, damiao::UV_Value)<<std::endl;
  // if(dm.change_motor_param(M2, damiao::UV_Value, 12.6f))
  //   std::cout << "Change UV_Value Success" << std::endl;
  // std::cout<<"motor2 UV_Value:"<<dm.read_motor_param(M2, damiao::UV_Value)<<std::endl;
  // if(dm.change_motor_param(M1,damiao::CTRL_MODE,1))
  //   std::cout << "Change CTRL_MODE Success" << std::endl;
  // std::cout<<"motor1 CTRL_MODE:"<<dm.read_motor_param(M1, damiao::CTRL_MODE)<<std::endl;
  // dm.save_motor_param(M1);
  // dm.save_motor_param(M2);
  dm.enable(M1);
  // dm.enable(M2);
  sleep(1);
  while(SignalHandler::keep_running())
  {
    float q = sin(std::chrono::system_clock::now().time_since_epoch().count() / 1e9);
    // dm.control_mit(M1, 30, 0.3, q*10, 0, 0);
    // dm.control_vel(M1, q*100);
    dm.control_pos_vel(M1, q*10,1);
    dm.refresh_motor_status(M1);
    // dm.refresh_motor_status(M2);
   std::cout<<"motor1--- POS:"<<M1.Get_Position()<<" VEL:"<<M1.Get_Velocity()<<" TAU:"<<M1.Get_tau()<<" ERR:"<<M1.Get_Err()<<std::endl;
    // std::cout<<"motor2--- POS:"<<M2.Get_Position()<<" VEL:"<<M2.Get_Velocity()<<" CUR:"<<M2.Get_tau()<<std::endl;
    usleep(1000);
    // std::cout<<"motor1 pos:"<<M1.Get_Position()<<std::endl;
    
  }   

  dm.control_vel(M1, 0);

  sleep(1);

  dm.disable(M1);



  return 0;
}
