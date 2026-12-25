#ifndef INC_LCDTASK_H_
#define INC_LCDTASK_H_

#include "cmsis_os.h"

extern osThreadId_t lcdTaskHandle;
extern const osThreadAttr_t lcdTaskAttr;

void LcdTask(void* args);

#endif /* INC_LCDTASK_H_ */
