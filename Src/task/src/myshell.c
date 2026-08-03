#include "shell.h"
#include "chass.h"
#include <stdio.h>
#include <stdlib.h>
#include "FreeRTOS.h"
#include "task.h"
#include "shell_port.h"
#include "myshell.h"
#include <string.h>
#include "application.h"
#include "arm.h"
#include "arm_port.h"
#include "tim.h"
#include "k230.h"
#include "voice.h"

extern Shell shell;

void vShellTask(void *pvParameters) {
    shellPortInit();  // 初始化 Shell
    for (;;) {
        shellTask(&shell);
        vTaskDelay(pdMS_TO_TICKS(5));  // 每 ms 轮询一次
    }
}

int VoicePlayCmd(int argc, char *argv[])
{
    if (argc < 2) {
        printf("Usage: voice <1-20|99>\r\n");
        return -1;
    }

    int id = atoi(argv[1]);

    if (!((id >= 1 && id <= 20) || id == 99)) {
        printf("invalid voice id\r\n");
        return -1;
    }

    if (!Voice_Play((VoiceClip)id)) {
        printf("voice queue full\r\n");
        return -1;
    }

    printf("play voice %d\r\n", id);
    return 0;
}

int VoiceFruitCmd(int argc, char *argv[])
{
    if (argc < 3) {
        printf("Usage: fruit <11-20> <quantity 1-10>\r\n");
        return -1;
    }

    int fruit = atoi(argv[1]);
    int quantity = atoi(argv[2]);

    if (fruit < 11 || fruit > 20 ||
        quantity < 1 || quantity > 10) {
        printf("invalid fruit or quantity\r\n");
        return -1;
    }

    if (!Voice_PlayFruit((VoiceClip)fruit, (uint8_t)quantity)) {
        printf("voice queue full\r\n");
        return -1;
    }

    printf("play fruit %d, quantity %d\r\n", fruit, quantity);
    return 0;
}

int VoiceStopCmd(int argc, char *argv[])
{
    (void)argc;
    (void)argv;

    if (!Voice_Stop()) {
        printf("voice queue full\r\n");
        return -1;
    }

    printf("voice stop\r\n");
    return 0;
}

int GetCurrentPos(int argc, char *argv[])
{
    printf("x = %.2f, y = %.2f, yaw = %.2f \n",g_robot_pos.x,g_robot_pos.y,g_robot_pos.yaw);

    return 0;
}

int SetNavigationPoint(int argc,char*argv[])
{
    if (argc < 4)
    {
        printf("Usage: nav <x> <y> <yaw>\r\n");
        return -1;
    }

    float x = atof(argv[1]);
    float y = atof(argv[2]);
    float yaw = atof(argv[3]);

    if(Navigation_Req(x,y,yaw))
    {
        printf("failed\n");
        return -1;
    }else
    {
        printf("ok\n");
    }
    return 0;
}

int NavPoint(int argc, char *argv[])
{
    // 1. 检查参数个数
    if (argc < 2) {
        printf("Usage: point <a|b|c|z>\r\n");
        return -1;   // 必须退出
    }

    // 2. 使用 strcmp 比较字符串
    if (strcmp(argv[1], "a") == 0) {
        printf("move to point a (0.8, 0.8, 0.0)\r\n");
        Navigation_Req(0.8f, 0.8f, 0.0f);
    } else if (strcmp(argv[1], "b") == 0) {
        printf("move to point b (0.8, 0.0, 0.0)\r\n");
        Navigation_Req(0.8f, 0.0f, 0.0f);
    } else if (strcmp(argv[1], "c") == 0) {
        printf("move to point c (0.0, 0.8, 0.0)\r\n");
        Navigation_Req(0.0f, 0.8f, 0.0f);
    } else if (strcmp(argv[1], "z") == 0) {
        printf("move to point z (0.0, 0.0, 0.0)\r\n");
        Navigation_Req(0.0f, 0.0f, 0.0f);
    } else {
        printf("no such point: %s\r\n", argv[1]);
        return -1;
    }
    return 0;
}

int SetSpeed(int argc,char*argv[])
{
    if(argc < 3)
    {
        printf("Usage: nav <x> <y> <yaw> \r\n");
        return -1;
    }

    float liner = atof(argv[1]);
    float angler = atof(argv[2]);

    Chass_SetSpeed(liner,angler);
    return 0;

}

int GetPlus(int argc,char*argv[])
{
    printf("left = %ld , right = %ld \n",Chass_LeftPulse(),Chass_RightPulse());
    return 0;
}

int ROBOCUPSTART(int argc,char*argv[])
{
    AppStart();
    printf("robocup start !!, hope NO 1 \r\n");
    return 0;
}

int ArmPortWrite(int argc,char*argv[])
{
    if(argc<3)
    {
        printf("Usage: arm_write <joint> <deg> \r\n");
        return -1;
    }
    uint8_t id = (uint8_t)atoi(argv[1]);
    joint_t* m = GetJoint(id);
    if(m==NULL)
    {
        printf("no such joint \r\n");
    }
    float rad = atof(argv[2]) /180.0f *PI;
    
    if(m!=NULL)
    {
        m->write_angle(rad);
        printf("rad = %.2f  \r\n",rad);
    }
    return 0;
}

int ArmPortRead(int argc,char*argv[])
{
    if(argc<2)
    {
        printf("Usage: arm_read <joint> \r\n");
        return -1;
    }
    uint8_t id = (uint8_t)atoi(argv[1]);
    joint_t* m=GetJoint(id);
    if(m!=NULL)
    {
        float deg = m->read_angle()/PI*180.0f;
        printf("deg get  %.2f \r\n ",deg);
        
    }
    return 0;
}


int IKReq(int argc,char*argv[])
{
    if(argc<5)
    {
        printf("Usage: ik <x> <y> <z> <pitch>\r\n");
        return -1;
    }

    // 如果上次出错卡住了，先清除
    if (ArmGetError() != ARM_ERR_NONE) {
        printf("[ARM] clearing error: %d\r\n", ArmGetError());
        ArmClearError();
    }

    float x = atof(argv[1]);
    float y = atof(argv[2]);
    float z = atof(argv[3]);
    float pitch = atof(argv[4]);
    int s = ArmReq(x,y,z,pitch,2);
    if(s)
    {
        printf("Arm State is not IDLE,is %d \r\n",s);
        return -1;
    }

    return 0;
}

// void TreePrint(int argc,char*argv[])
// {
//     GetTransformBetweenNodes
// }

int MyServe(int argc,char*argv[])
{
    if(argc<2)
    {
        printf("Usage: serve <angle> \r\n");
        return -1;
    }
    uint8_t angle = (uint8_t)atoi(argv[1]);
    set_servo_angle(angle);
    return 0;
}

int K230SendCmd(int argc,char*argv[])
{
    if(argc<2)
    {
        printf("Usage: k230 <cmd> \r\n");
        return -1;
    }
    uint8_t cmd = (uint8_t)atoi(argv[1]);
    if(cmd<1 || cmd>3)
    {
        printf("cmd must be 1~3 \r\n");
        return -1;
    }
    enum K230SendCmd_e c = (enum K230SendCmd_e)cmd;
    xQueueSend(k230_cmd_tx_queue,&c,pdMS_TO_TICKS(1));
    return 0;
}

/**
 * @brief 从机械臂队列里读一个数据
 * 
 */

int ReadObjFromArmQueue(int argc,char*argv[])
{
    struct ObjPositionMessage_t msg;
    if(xQueueReceive(arm_target_queue,&msg,pdMS_TO_TICKS(100))==pdTRUE)
    {
        if(msg.type==1)
        {
            printf("xyz: %.2f,%.2f,%.2f \r\n",msg.fposition[0],msg.fposition[1],msg.fposition[2]);
        }else if(msg.type==2)
        {
            printf("pixel: %d,%d \r\n",msg.pixel[0],msg.pixel[1]);
        }
    }else
    {
        printf("no data from arm queue \r\n");
    }
    return 0;
}

int SetGrabAim(int argc,char*argv[])
{
    if(argc<3)
    {
        printf("Usage: grab <x> <y> \r\n");
        return -1;
    }
    float x = atof(argv[1]);
    float y = atof(argv[2]);
    float aim[2] = {x,y};
    if(xQueueSend(grab_ac_req,&aim,pdMS_TO_TICKS(1))!=pdTRUE)
    {
        printf("grab ac queue full \r\n");
        return -1;
    }
    return 0;
}

static void PrintOneNode(ArmTreeNode_t* node)
{
    if (!node) return;
    printf("===== %s =====\r\n", node->name);
    printf("[Local]\r\n");
    print_matrix(node->p_local);
    printf("[Absolute]\r\n");
    print_matrix(node->p_absolute);
    printf("\r\n");
}

static void PrintTreeWalk(ArmTreeNode_t* node)
{
    if (!node) return;
    PrintOneNode(node);
    PrintTreeWalk(node->child);
    PrintTreeWalk(node->next_sibling);
}

int PrintMartix(int argc, char* argv[])
{
    ArmMatrixUpdate();   // 先刷新矩阵

    if (argc < 2) {
        // 默认：打印末端执行器
        PrintOneNode(e_grab);
    } else if (strcmp(argv[1], "all") == 0) {
        // 打印全部节点
        PrintTreeWalk(base);
    } else {
        // 按名字查找
        ArmTreeNode_t* node = FindNodeByName(base, argv[1]);
        if (node) {
            PrintOneNode(node);
        } else {
            printf("node '%s' not found\r\n", argv[1]);
            printf("nodes: base j1 j2 j3 d_j34 j4 d1 grab\r\n");
            return -1;
        }
    }
    return 0;
}

SHELL_EXPORT_CMD(SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
                 pos, GetCurrentPos, "Show current position");

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),  // 类型选 MAIN
    nav,                                                           // 终端敲的命令名
    SetNavigationPoint,                                             // 对应的 C 函数
    "navigation to aim point "                                   // 帮助描述
);

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),  // 类型选 MAIN
    speed,                                                           // 终端敲的命令名
    SetSpeed,                                             // 对应的 C 函数
    "set chass speed"                                   // 帮助描述
);

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),  // 类型选 MAIN
    plus,                                                           // 终端敲的命令名
    GetPlus,                                             // 对应的 C 函数
    "get puls"                                   // 帮助描述
);

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),  // 类型选 MAIN
    point,                                                           // 终端敲的命令名
    NavPoint,                                             // 对应的 C 函数
    "navigation to set point"                                   // 帮助描述
);

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),  // 类型选 MAIN
    robocup,                                                           // 终端敲的命令名
    ROBOCUPSTART,                                             // 对应的 C 函数
    "robocup strat"                                   // 帮助描述
);

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),  // 类型选 MAIN
    arm_write,                                                           // 终端敲的命令名
    ArmPortWrite,                                             // 对应的 C 函数
    "arm test to write deg"                                   // 帮助描述
);

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),  // 类型选 MAIN
    arm_read,                                                           // 终端敲的命令名
    ArmPortRead,                                             // 对应的 C 函数
    "arm test to read deg"                                   // 帮助描述
);

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),  // 类型选 MAIN
    ik,                                                           // 终端敲的命令名
    IKReq,                                             // 对应的 C 函数
    "arm move to position"                                   // 帮助描述
);
SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),  // 类型选 MAIN
    serve,                                                           // 终端敲的命令名
    MyServe,                                             // 对应的 C 函数
    "set serve angle"                                   // 帮助描述
);
SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),  // 类型选 MAIN
    k230,                                                           // 终端敲的命令名
    K230SendCmd,                                             // 对应的 C 函数
    "send command to k230"                                   // 帮助描述
);

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),  // 类型选 MAIN
    arm_queue,                                                           // 终端敲的命令名
    ReadObjFromArmQueue,                                             // 对应的 C 函数
    "read obj from arm queue"                                   // 帮助描述
);

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    voice,
    VoicePlayCmd,
    "play voice: voice <1-20|99>"
);

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    fruit,
    VoiceFruitCmd,
    "play fruit and quantity: fruit <11-20> <1-10>"
);

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    voice_stop,
    VoiceStopCmd,
    "stop voice"
);

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    grab,
    SetGrabAim,
    "set grab aim: grab <x> <y>"
);

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    matrix,
    PrintMartix,
    "print node matrix: matrix [name|all]"
);

int FKCmp(int argc, char* argv[])
{
    if (argc < 5) {
        printf("Usage: fk_cmp <j1_deg> <j2_deg> <j3_deg> <j4_deg>\r\n");
        return -1;
    }

    float a1 = atof(argv[1]) * PI / 180.0f;
    float a2 = atof(argv[2]) * PI / 180.0f;
    float a3 = atof(argv[3]) * PI / 180.0f;
    float a4 = atof(argv[4]) * PI / 180.0f;

    float mx, my, mz, mp;
    float gx, gy, gz, gp;

    ArmFK(a1, a2, a3, a4, &mx, &my, &mz, &mp);
    ArmFK_Geom(a1, a2, a3, a4, &gx, &gy, &gz, &gp);

    printf("        Matrix(DH)   Geometric\r\n");
    printf("  x:    %8.4f     %8.4f   diff=%.4f\r\n", mx, gx, mx - gx);
    printf("  y:    %8.4f     %8.4f   diff=%.4f\r\n", my, gy, my - gy);
    printf("  z:    %8.4f     %8.4f   diff=%.4f\r\n", mz, gz, mz - gz);
    printf("pitch:  %8.4f     %8.4f   diff=%.4f\r\n", mp, gp, mp - gp);
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    fk_cmp,
    FKCmp,
    "compare matrix FK vs geometric FK: fk_cmp <j1> <j2> <j3> <j4> (deg)"
);

int ArmApproach(int argc, char* argv[])
{
    float dist = 0.12f;
    if (argc >= 2) dist = atof(argv[1]);

    printf("approach %.3f m along tool Z...\r\n", dist);
    return ArmMoveRel(0, 0, dist, STRATEGY_DIRECT);
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    approach,
    ArmApproach,
    "move forward along tool: approach [distance_m]"
);




 