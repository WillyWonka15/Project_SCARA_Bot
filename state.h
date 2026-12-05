#ifndef STATE_H_
#define STATE_H_

typedef enum{STATE_IDDLE, STATE_MOVING, STATE_HOMING, STATE_PLAYBACK, STATE_ERROR, NUM_STATE} RobotState;

typedef enum{PLAY_MOVING, PLAY_DELAY} PlayPhase;

RobotState state_get(void);
void state_set(RobotState s);
void state_handler(void);
void playback_begin(void);
void playback_stop(void);
void playback_update(void);

#endif

