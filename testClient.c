/*
 *
 * main.c
 *
 *
 *
 *
 */
#include "command_execution.h"
#include "homing_gpio.h"
#include "system.h"
#include "timer.h"
#include "tmc2209.h"
#include "usci.h"
#include "state.h"
#include <stddef.h>


void main(void) {

  // disable global interrupt for initialize
  Interrupt_disableGlobal();

  // initialize device to a known state, run first to lock in the clk speed
  Device_init();
  Device_initGPIO();
  Board_init();

  // initialize timer1 for velocity profile
  timer1_Initialize();

  // initialize timer0 for sampling limit switch reading
  timer0_Initialize();

  // initialize SCIA module for UART to laptop
  SCIA_initialize();

  // initialize SCIB module for motor control
  SCIB_initialize();

  // interupt section
  // enable PIE
  Interrupt_enablePIE();
  //
  Interrupt_initModule();
  //
  Interrupt_initVectorTable();
  //
  Interrupt_register(INT_TIMER1, &cpuTimer1_ISR);
  Interrupt_enable(INT_TIMER1);
  //
  Interrupt_register(INT_TIMER0, &cpuTimer0_ISR);
  Interrupt_enable(INT_TIMER0);
  //
  Interrupt_register(INT_SCIA_RX, &sciaRX_ISR);
  Interrupt_enable(INT_SCIA_RX);

  // inititialize GPIO use for homing
  homing_gpio_initialize();

  // local variable
  CMD cmdList[NUM_COMMANDS];
  int index = -1;
  uint16_t rd = 0;

  // initialize data struct
  command_Inittialize(cmdList);

  // initialize motion profile, information for each axis
  motion_profile_initialize(axes);

  // initialize coordinate tracking
  coordinate_initialize(&coordinate);

  // initialize joints angle tracking
  joint_angle_initialize(&joints);

  // initialize motor driver board
  motor_drivers_initialize(axes);

  // initialize global interrupt
  Interrupt_enableGlobal();
  ERTM; // enable real time interrupt

  command_Selection();
  while(1){
    if(rxLine[rd].full == 1){
      index = command_Parser(cmdList, rxLine[rd].data);
      rxLine[rd].full = 0;
      rd = rd ^ 1;
      if(index != -1){
        command_execute(cmdList,index);
      }
    }
    state_handler();
  }
} 



