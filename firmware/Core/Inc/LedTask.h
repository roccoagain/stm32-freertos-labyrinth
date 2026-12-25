#ifndef INC_LEDTASK_H_
#define INC_LEDTASK_H_

#include "cmsis_os.h"

extern osThreadId_t ledTaskHandle;
extern const osThreadAttr_t ledTaskAttr;

void LedTask(void* args);

#endif /* INC_LEDTASK_H_ */
