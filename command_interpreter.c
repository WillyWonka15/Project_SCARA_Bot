#include "command_interpreter.h"
#include "system.h"
#include "usci.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <strings.h>

/*Function: usciInit
 * - initialize the structure CMD that is use to store user input and all of the
 * mode for SCARA BOT Argument: *cmd Return: NONE
 *
 *
 * Author: WN
 * Date: 2026/04/05
 * */
void command_Inittialize(CMD *cmdList) {
  int i = 0;
  int j = 0;
  int16_t nArgs[NUM_COMMANDS] = {CMD0_NARGS, CMD1_NARGS, CMD2_NARGS, CMD3_NARGS,
                                 CMD4_NARGS, CMD5_NARGS, CMD6_NARGS, CMD7_NARGS,
                                 CMD8_NARGS, CMD9_NARGS, CMD10_NARGS};

  // initialize the command name
  cmdList[INDEX_MOVE].name = CMD0;
  cmdList[INDEX_HOME].name = CMD1;
  cmdList[INDEX_JOG].name = CMD2;
  cmdList[INDEX_TEACH].name = CMD3;
  cmdList[INDEX_END].name = CMD4;
  cmdList[INDEX_RECORD].name = CMD5;
  cmdList[INDEX_ADD_DELAY].name = CMD6;
  cmdList[INDEX_RUN].name = CMD7;
  cmdList[INDEX_POS].name = CMD8;
  cmdList[INDEX_STOP].name = CMD9;
  cmdList[INDEX_STATE].name = CMD10;
  // initialize the argument array and the number of argument for each command
  for (j = 0; j < NUM_COMMANDS; j++) {
    cmdList[j].nargs = nArgs[j];
    cmdList[j].joint = -1;
    for (i = 0; i < MAX_ARG; i++) {
      cmdList[j].args[i] = 0;
    }
  }
}
/*Function: command_selection
 * - display a list ofcommand with description for user to choose from
 * Argument: none
 * Return: NONE
 *
 *
 * Author: WN
 * Date: 2026/04/05
 * */
void command_Selection(void) {
  // Clean the screen everytime running
  //ANSI_sequence(CLEAR_SCREEN_SEQUENCE);
  //ANSI_sequence(CURSOR_HOME_SEQUENCE);

  SCIA_TXstr("Please choose from the list of the following commands:");
  ANSI_sequence(CURSOR_DOWN_1LINE);
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("MOVE X Y Z");
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("Function: allow user to move TCP to their desire x & y & z "
             "coordiate\r\nArgument: X - x coordinate in mm\r\n          Y - y "
             "coordinate in mm\r\n          Z- z absolute distance in mm");
  ANSI_sequence(CURSOR_DOWN_1LINE);
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("HOME");
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("Function: home the TCP to x:0 and y:0 also hard reset the "
             "coordinate values\r\nArgument: NONE");
  ANSI_sequence(CURSOR_DOWN_1LINE);
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("JOG Joint Distance");
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr(
      "Function: allow user to drive any axis by increment or decrement value "
      "of the input\r\nArgument: Joint - J1,J2,Z to choose axis to jog "
      "\r\n          Distance - angle input in degree or z distance in mm");
  ANSI_sequence(CURSOR_DOWN_1LINE);
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("TEACH");
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("Function: Mark the start of teaching mode\r\nArgument: NONE");
  ANSI_sequence(CURSOR_DOWN_1LINE);
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("END");
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("Function: Mark the end of teaching mode\r\nArgument: NONE");
  ANSI_sequence(CURSOR_DOWN_1LINE);
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("RECORD");
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("Function: Record the last move "
             "in teach mode\r\nArgument: NONE");
  ANSI_sequence(CURSOR_DOWN_1LINE);
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("ADD_DELAY time");
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("Function: add a delay in ms in between last recorded move "
             "and next record move\r\nArgument: time - A number "
             "represent the delay time in millisecond");
  ANSI_sequence(CURSOR_DOWN_1LINE);
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("RUN");
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr(
      "Function: play back recorded move in teach mode\r\nArgument: None");
  ANSI_sequence(CURSOR_DOWN_1LINE);
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("POS");
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr(
      "Function: update current position\r\nArgument: None");
  ANSI_sequence(CURSOR_DOWN_1LINE);
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("STOP");
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr(
      "Function: stop the current motion of the robot\r\nArgument: None");
  ANSI_sequence(CURSOR_DOWN_1LINE);
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr("STATE");
  ANSI_sequence(CURSOR_DOWN_1LINE);

  SCIA_TXstr(
      "Function: get update on what state the robot is in\r\nArgument: None");
  ANSI_sequence(CURSOR_DOWN_1LINE);
  ANSI_sequence(CURSOR_DOWN_1LINE);
}
/*Function: command_Parser
 * - Take input line from user then tokenize it and validate
 * Argument: CMD *cmdList, char *userInput
 * - CMD *cmdList point to the array that contain the preset command name as
 * well as the number of argument
 * - char *userInput is the array contain what user type in
 * Return: index number that match with what command user input or -1 if there
 * was an error
 *
 * Author: WN
 * Date: 2026/04/30
 * */
int command_Parser(CMD *cmdList, volatile char *userInput) {
  // local variable
  int i = 0;
  int index = 0;
  float val = 0;
  // local variable use for tokenization
  char seps[] = " ";
  char *tok = NULL;
  char *pEnd = NULL;

  //
  ANSI_sequence(CURSOR_DOWN_1LINE);

  // tokenize the first part of the input string
  tok = strtok((char *)userInput, seps);
  // if no command name were found
  if (tok == NULL) {
    SCIA_TXstr("Did not find any command name\r\n");
    return -1;
  }
  // validate command name if found something
  else {
    index = commmand_Validate(cmdList, tok);
    // check for error
    if (index == -1) {
      SCIA_TXstr("Wrong command name\r\n");
      return -1;
    }
  }

  // validate joint input, for JOG command only
  if (index == INDEX_JOG) {
    tok = strtok(NULL, seps);
    int joint = parseJoint(tok);
    if (joint == -1) {
      SCIA_TXstr("Wrong input to select axis\r\n");
      return -1;
    } else {
      cmdList[index].joint = joint;
    }
  }

  // once know the index of the command, continue to store the argument
  for (i = 0; i < cmdList[index].nargs; i++) {
    // keep tokenize the input string
    tok = strtok(NULL, seps);
    // if found no trailing argument
    if (tok == NULL) {
      SCIA_TXstr("Please enter the argument\r\n");
      return -1;
    }
    // if found something, continue to validate it
    else {
      errno = 0;
      val = strtof(tok, &pEnd);
      // check if there are extra character behind
      if (*pEnd != '\0') {
        SCIA_TXstr("Extra character behind argument\r\n");
        return -1;
      }
      // over flown character
      else if (errno == ERANGE) {
        SCIA_TXstr("Overflown input\r\n");
        return -1;
      }
      // check for argument value range
      // if input value biger than int16 range (change to the x & y range of
      //  robot)
      else if (val < -32768 || val > 32768) {
        SCIA_TXstr("Input value outside of int16 range\r\n");
        return -1;
      }
      // store agument once pass validation
      cmdList[index].args[i] = val;
    }
  }
  return index;
}

/*Function: command_validate
 * - compare the command the user input versus the preset command to determine
 which command it is by return the index matching with that command
 * Argument: CMD *cmdList, char *cmdName
 *
 * Return: -1 if user did not enter any valid command name, if user enter valid
 command then return: *0 for MOVE *1 for HOME *2 for USER_DRIVE
 *
 * Author: WN
 * Date: 2026/04/22
 * */
int commmand_Validate(CMD *cmdList, char *cmdName) {
  int found_command = -1;
  int i = 0;
  // loop to check the name against all command name possible, return matching
  // index if found
  for (i = 0; i < NUM_COMMANDS; i++) {
    // found_command will be 0 if found a match
    found_command = strcmp(cmdName, cmdList[i].name);
    // exit the loop immediately if found a matching command
    if (found_command == 0) {
      return i;
    }
  }
  // return -1 if did not find any matching command
  return -1;
}

/*Function: command_Getter
 * use function in usci.c to get and store user input commadn into an array
 * Argument: char *userInput
 *
 *
 * Return: 0 if there is no error and -1 if there is an error
 *
 * Author: WN
 * Date: 2026/04/22
 * */
int command_Getter(char *userInput) {
  // local variable
  int error = 0;

  // call the function to get user input
  error = SCIA_RXstr(userInput);
  // if user input is longer than max character allowed, set error flag
  if (error == -1) {
    SCIA_TXstr("Input exceed allowed characters.\r\n");
    return -1;
  } else {
    return 0;
  }
}

int parseJoint(const char *tok) {
  if (strcmp(tok, "J1") == 0)
    return 0;
  if (strcmp(tok, "J2") == 0)
    return 1;
  if (strcmp(tok, "Z") == 0)
    return 2;
  return -1; // invalid
}
