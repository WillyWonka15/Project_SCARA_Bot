#include "state.h"
#include "command_execution.h"
#include "kinematics.h"
#include "motion_planner.h"
#include "tmc2209.h"
#include "usci.h"
#include <strings.h>

static RobotState state = STATE_IDDLE;
static int playIndex = 0;
static uint32_t delayStart = 0;
static PlayPhase playPhase = PLAY_MOVING;


/*Function: play_start_point
 * - start the current index playback point
 * Argument: int i
 * Return: None
 *
 * Author: WN
 * Date: 2026/10/21
 */
static void play_start_point(int i) {
  // assign angles
  joints.prev_theta1 = joints.theta1;
  joints.prev_theta2 = joints.theta2;
  joints.prev_z = joints.z;
  joints.theta1 = program[i].theta1;
  joints.theta2 = program[i].theta2;
  joints.z = program[i].z;
  //
  playPhase = PLAY_MOVING;
  // plan move
  plan_move(axes, &joints);
}

/*Function:  state_get
 * - return the current state value
 * Argument: None
 * Return: RobotState value holding current state
 *
 *
 * Author: WN
 * Date: 2026/10/21
 */
RobotState state_get(void) { return state; }

/*Function:  state_set
 * - set state variable to s
 * Argument: RobotState s
 * Return: None
 *
 *
 * Author: WN
 * Date: 2026/10/21
 */
void state_set(RobotState s) { state = s; }

/*Function:  state_handler
 * - handler for each states
 * Argument: None
 * Return: None
 *
 *
 * Author: WN
 * Date: 2026/10/21
 */
void state_handler(void) {
  switch (state) {
  case STATE_IDDLE: {
    break;
  }
  case STATE_MOVING: {
    if (axes[AXIS_J1].is_moving || axes[AXIS_J2].is_moving ||
        axes[AXIS_Z].is_moving) {
      return;
    }
    // upodate coordinate
    update_coordinate(axes, &coordinate);

    // reset speed
    move_complete(axes);

    // confirming message
    SCIA_TXstr("DONE\r\n");

    // change state value
    state_set(STATE_IDDLE);

    break;
  }
  case STATE_HOMING: {
    if (axes[AXIS_J1].is_moving || axes[AXIS_J2].is_moving ||
        axes[AXIS_Z].is_moving) {
      return;
    }
    // update coordinate
    update_coordinate(axes, &coordinate);

    // reset speed
    move_complete(axes);

    // confirming message
    SCIA_TXstr("DONE\r\n");

    // change state value
    state_set(STATE_IDDLE);

    break;
  }
  case STATE_PLAYBACK: {
    playback_update();
    break;
  }
  case STATE_ERROR: {
    break;
  }
  }
}

/*Function: play_next_point
 * - increase playback index and inititate another move if index is still under
 * the max recorded coordinate 
 * Argument: None 
 * Return: None
 *
 * Author: WN
 * Date: 2026/10/21
 */
static void play_next_point(void) {
  // increase playIndex
  playIndex++;
  // stop if play index is at the limit
  if (playIndex >= teach.num_waypoints) {
    state_set(STATE_IDDLE);
    SCIA_TXstr("DONE\r\n");
  }
  // keep moving if playIndex is still under
  else {
    play_start_point(playIndex);
  }
}

/*Function: playback_update
 * - handle what happen after a move is done and delay if any
 * Argument: None
 * Return: None
 *
 * Author: WN
 * Date: 2026/10/21
 */
void playback_update(void) {
  // PLAY_MOVING
  if (playPhase == PLAY_MOVING) {
    if (axes[AXIS_J1].is_moving || axes[AXIS_J2].is_moving ||
        axes[AXIS_Z].is_moving) {
      return; // still moving, check again next pass
    }

    // move just completed
    move_complete(axes);
    if (program[playIndex].delay > 0) {
      delayStart = msTick;
      playPhase = PLAY_DELAY;
    } else {
      play_next_point();
    }
  }
  // PLAY_DELAY
  else {
    if ((uint32_t)(msTick - delayStart) < (uint32_t)program[playIndex].delay) {
      return; // delay not over yet
    }
    play_next_point();
  }
}

/*Function: playback_begin
 * - call once to initiate play index in playback state
 * Argument: None
 * Return: None
 *
 * Author: WN
 * Date: 2026/10/21
 */
void playback_begin(void) {
  playIndex = 0;
  play_start_point(0);
}

// call by STOP
void playback_stop(void) {
  playIndex = 0;
  playPhase = PLAY_MOVING;
}
