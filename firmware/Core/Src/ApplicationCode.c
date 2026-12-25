#include "ApplicationCode.h"

#include "GameTask.h"
#include "LedTask.h"
#include "LCDTask.h"
#include "cmsis_os.h"

void ApplicationInit(void) {
    // This is empty because I do init in the beginnings of my tasks
    // Later, if I need to init something that doesn't belong to a specific task, I can put it here
}

void ApplicationInitTasks(void) {
    shared_game_state = (GameState){0};
    shared_game_state_mutex = osMutexNew(NULL);

    gameTaskHandle = osThreadNew(GameTask, NULL, &gameTaskAttr);
    lcdTaskHandle = osThreadNew(LcdTask, NULL, &lcdTaskAttr);
    ledTaskHandle = osThreadNew(LedTask, NULL, &ledTaskAttr);
}
