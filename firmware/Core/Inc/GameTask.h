#ifndef INC_GAMETASK_H_
#define INC_GAMETASK_H_

#include "ApplicationCode.h"
#include "cmsis_os.h"

extern osThreadId_t gameTaskHandle;
extern const osThreadAttr_t gameTaskAttr;

extern GameState shared_game_state;
extern osMutexId_t shared_game_state_mutex;

void GameTask(void* args);

#endif /* INC_GAMETASK_H_ */
