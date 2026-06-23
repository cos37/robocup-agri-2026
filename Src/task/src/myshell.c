#include "shell.h"
#include "chass.h"
#include <stdio.h>
#include <stdlib.h>
#include "FreeRTOS.h"
#include "task.h"
#include "shell_port.h"
#include "myshell.h"

extern Shell shell;

void vShellTask(void *pvParameters) {
    shellPortInit();  // 初始化 Shell
    for (;;) {
        shellTask(&shell);
        vTaskDelay(pdMS_TO_TICKS(5));  // 每 ms 轮询一次
    }
}

int GetCurrentPos(int argc, char *argv[])
{
    printf("x = %.2f, y = %.2f, yaw = %.2f",g_robot_pos.x,g_robot_pos.y,g_robot_pos.yaw);

    return 0;
}

SHELL_EXPORT_CMD(SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
                 pos, GetCurrentPos, "Show current position");

