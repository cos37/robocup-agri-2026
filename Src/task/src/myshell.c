#include "shell.h"
#include "chass.h"
#include "can.h"
#include "emm42_motor.h"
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
#include "tof.h"
#include "nav_smipefy_c.h"
#include "grabservice.h"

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

    if (!((id >= 1 && id <= 32) || id == 99)) {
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
    if(cmd<1 || cmd>5)
    {
        printf("cmd must be 1~5 \r\n");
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
    struct GrabReq_t req = {x, y, 0, 0};   // 手动抓取默认直接抓（A区）
    if(xQueueSend(grab_ac_req,&req,pdMS_TO_TICKS(1))!=pdTRUE)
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

int ArmContor(int argc, char* argv[])
{
    if (argc < 2) {
        printf("Usage: arm_contor <enable|disable>\r\n");
        return -1;
    }

    if (strcmp(argv[1], "enable") == 0) {
        PortArmEnable();
        printf("arm enabled\r\n");
    } else if (strcmp(argv[1], "disable") == 0) {
        PortArmDisable();
        printf("arm disabled\r\n");
    } else {
        printf("invalid argument: %s\r\n", argv[1]);
        return -1;
    }
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),  // 类型选 MAIN
    arm_contor,                                                           // 终端敲的命令名
    ArmContor,                                             // 对应的 C 函数
    "navigation to aim point "                                   // 帮助描述
);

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

int K230QueueCmd(int argc, char *argv[])
{
    if (argc < 2) {
        printf("Usage: k230q <cmd 1-5>\r\n");
        printf("  1: DXDY     2: TYPE     3: XYZ\r\n");
        printf("  4: QR       5: DECISION\r\n");
        return -1;
    }

    int cmd = atoi(argv[1]);

    switch (cmd) {
        case 1: { // DXDY → arm_target_queue (type=2)
            struct ObjPositionMessage_t pos;
            if (xQueueReceive(arm_target_queue, &pos, pdMS_TO_TICKS(100)) == pdTRUE) {
                if (pos.type == 2) {
                    printf("DXDY: dx=%d dy=%d\r\n", pos.pixel[0], pos.pixel[1]);
                } else {
                    printf("DXDY: wrong type=%d, val=%.3f %.3f %.3f\r\n",
                           pos.type, pos.fposition[0], pos.fposition[1], pos.fposition[2]);
                }
            } else {
                printf("DXDY: no data (timeout)\r\n");
            }
            break;
        }
        case 2: { // TYPE → obj_type_queue
            struct ObjMessage_t obj;
            if (xQueueReceive(obj_type_queue, &obj, pdMS_TO_TICKS(100)) == pdTRUE) {
                printf("TYPE: lable=0x%02X name=\"%s\" code=%d",
                       obj.lable, obj.name, FruitNameToCode(obj.name));
                if (obj.lable == OBJ_RIPE)
                    printf(" [RIPE]");
                if (obj.lable & OBJ_GOOFF)
                    printf(" [GOOFF]");
                if (obj.lable == 0x00)
                    printf(" [IMMATURE]");
                if (obj.lable == 0xFF)
                    printf(" [NO_TARGET]");
                printf("\r\n");
            } else {
                printf("TYPE: no data (timeout)\r\n");
            }
            break;
        }
        case 3: { // XYZ → arm_target_queue (type=1)
            struct ObjPositionMessage_t pos;
            if (xQueueReceive(arm_target_queue, &pos, pdMS_TO_TICKS(100)) == pdTRUE) {
                if (pos.type == 1) {
                    printf("XYZ: x=%.4f y=%.4f z=%.4f\r\n",
                           pos.fposition[0], pos.fposition[1], pos.fposition[2]);
                } else {
                    printf("XYZ: wrong type=%d, val=%d %d\r\n",
                           pos.type, pos.pixel[0], pos.pixel[1]);
                }
            } else {
                printf("XYZ: no data (timeout)\r\n");
            }
            break;
        }
        case 4: { // QR → qr_position_queue
            struct QRPositionMessage_t qr;
            if (xQueueReceive(qr_position_queue, &qr, pdMS_TO_TICKS(100)) == pdTRUE) {
                if (qr.count == 0) {
                    printf("QR: FAIL (count=0, scan timeout/invalid)\r\n");
                } else {
                    printf("QR: count=%d positions:", qr.count);
                    for (uint8_t i = 0; i < qr.count && i < 8; i++) {
                        printf(" %d", qr.positions[i]);
                    }
                    printf(" types:");
                    for (uint8_t i = 0; i < qr.count && i < 8; i++) {
                        printf(" %d", qr.types[i]);
                    }
                    printf("\r\n");
                }
            } else {
                printf("QR: no data (timeout)\r\n");
            }
            break;
        }
        case 5: { // DECISION → decision_queue
            struct DecisionMessage_t dec;
            if (xQueueReceive(decision_queue, &dec, pdMS_TO_TICKS(100)) == pdTRUE) {
                printf("DECISION: 0x%02X", dec.decision);
                switch (dec.decision) {
                    case DECISION_SKIP:         printf(" SKIP\r\n");          break;
                    case DECISION_GRAB:         printf(" GRAB\r\n");          break;
                    case DECISION_BAD_GRAB:     printf(" BAD_GRAB\r\n");      break;
                    case DECISION_IMMATURE:     printf(" IMMATURE\r\n");      break;
                    case DECISION_WRONG_TYPE:   printf(" WRONG_TYPE\r\n");    break;
                    case DECISION_QR_NOT_READY: printf(" QR_NOT_READY\r\n");  break;
                    case DECISION_TASK_DONE:    printf(" TASK_DONE\r\n");     break;
                    case DECISION_NO_TARGET:    printf(" NO_TARGET\r\n");     break;
                    default:                    printf(" UNKNOWN\r\n");       break;
                }
            } else {
                printf("DECISION: no data (timeout)\r\n");
            }
            break;
        }
        default:
            printf("invalid cmd %d, valid: 1-5\r\n", cmd);
            return -1;
    }
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    k230q,
    K230QueueCmd,
    "read K230 queue by cmd: k230q <1-5> (1=DXDY 2=TYPE 3=XYZ 4=QR 5=DECISION)"
);

/* ================================================================
 * TOF200F 测距调试
 * ================================================================ */

int TofReadCmd(int argc, char *argv[])
{
    if (argc < 2) {
        printf("Usage: tof <id> [count]\r\n");
        return -1;
    }

    uint8_t id = (uint8_t)atoi(argv[1]);
    int count = (argc >= 3) ? atoi(argv[2]) : 1;
    if (count < 1 || count > 100) count = 1;

    for (int i = 0; i < count; i++) {
        uint16_t d = TofGetDistance(id, 500);
        if (d == TOF_DISTANCE_INVALID) {
            if (g_tof_last_reply) {
                printf("[%d] tof id=%d: out of range (no target)\r\n", i, id);
            } else {
                printf("[%d] tof id=%d: no response/timeout\r\n", i, id);
            }
        } else {
            printf("[%d] tof id=%d: %d mm\r\n", i, id, d);
        }
        if (count > 1) vTaskDelay(pdMS_TO_TICKS(100));
    }
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    tof,
    TofReadCmd,
    "read TOF distance: tof <id> [count] (mm)"
);

/* ================================================================
 * AUTOTOF：读取自动测距结果（无需手动触发，直接读最新值）
 * ================================================================ */
int TofAutoCmd(int argc, char *argv[])
{
    int count = (argc >= 2) ? atoi(argv[1]) : 1;
    if (count < 1 || count > 1000) count = 1;

    for (int i = 0; i < count; i++) {
        printf("auto tof[%d]: %d mm\r\n", i, TofGetAutoDistance());
        if (count > 1) vTaskDelay(pdMS_TO_TICKS(200));
    }
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    tofauto,
    TofAutoCmd,
    "read auto TOF distance (no trigger, AUTOTOF mode): tofauto [count]"
);

/* 调试：查看 TOF 串口到底收没收到字节 */
int TofDbgCmd(int argc, char *argv[])
{
    (void)argc;
    (void)argv;

    // printf("TOF tx=%u, rx bytes=%u, valid frames=%u\r\n",
    //        (unsigned)g_tof_tx_cnt,
    //        (unsigned)g_tof_rx_byte_cnt, (unsigned)g_tof_frame_cnt);

    /* 按接收顺序打印最近 16 个原始字节 */
    uint16_t start = g_tof_rx_byte_cnt & (TOF_RAW_LEN - 1);
    printf("raw (old->new): ");
    for (int i = 0; i < TOF_RAW_LEN; i++) {
        printf("%02X ", g_tof_raw[(start + i) & (TOF_RAW_LEN - 1)]);
    }
    printf("\r\n");
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    tofdbg,
    TofDbgCmd,
    "show TOF raw rx bytes and frame/byte counters"
);

/* ================================================================
 * TOF 校准：写 0x0021(xtalk) 校准寄存器
 * 传入校准距离，模块收到后自行完成串扰校准；规格书注明需重启才生效
 * ================================================================ */

int TofCalibCmd(int argc, char *argv[])
{
    if (argc < 3) {
        printf("Usage: tofcalib <id> <distance>\r\n");
        return -1;
    }

    uint8_t id = (uint8_t)atoi(argv[1]);
    uint16_t dist = (uint16_t)atoi(argv[2]);

    TofWriteRegister(id, TOF_REG_XTALK_CAL, dist);
    printf("[TOFCALIB] id=%d write 0x0021 = %u (restart to take effect)\r\n",
           id, (unsigned)dist);
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    tofcalib,
    TofCalibCmd,
    "xtalk calibrate: tofcalib <id> <distance> -> write reg 0x0021"
);

/* ================================================================
 * 贴边校准：TOF 测墙距 → 修正全局坐标
 * ================================================================ */

int CalibCmd(int argc, char *argv[])
{
    if (argc >= 4) {
        /* 显式传入位姿（调试几何用）：calib <x> <y> <yaw>，yaw 单位弧度 */
        float x = atof(argv[1]);
        float y = atof(argv[2]);
        float yaw = atof(argv[3]);
        ChassCalibrate(x, y, yaw);
    } else {
        /* 无参数：读当前位姿校准 */
        ChassCalibrateStart();
    }
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    calib,
    CalibCmd,
    "TOF wall calibration: calib [x y yaw(rad)] ; no args = use current pose"
);

int CalibLeftYCmd(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    ChassCalibrateLeftY();
    return 0;
}

int CalibTailXCmd(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    ChassCalibrateTailX();
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    caliby,
    CalibLeftYCmd,
    "calibrate Y via left TOF (face +x, yaw=0)"
);

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    calibx,
    CalibTailXCmd,
    "calibrate X via tail TOF (face +x, yaw=0)"
);

int CalibRightYCmd(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    ChassCalibrateRightY();
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    calibry,
    CalibRightYCmd,
    "calibrate Y via tail TOF (face right, yaw=-PI/2)"
);

int CalibStartAreaCmd(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    ChassCalibrateStartArea();
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    calibstart,
    CalibStartAreaCmd,
    "start-area locate: X=TAIL_OFFENCE (tail against wall), Y via left TOF"
);

int DebugStepCmd(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    DebugStepSignal();
    printf("step -> next\r\n");
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    step,
    DebugStepCmd,
    "advance one debug step (only works when _DEBUG_STEP_=1)"
);

/* ================================================================
 * C区导航链表 / 路径规划调试
 * ================================================================ */

int NavListCmd(int argc, char *argv[])
{
    (void)argc;
    (void)argv;

    struct NavListItem *head = NavGetHead();
    struct NavListItem *cur  = NavGetCurrent();
    struct NavListItem *qr   = NavGetQRPoint();

    if (head == NULL || head->next == NULL || head->next == head) {
        printf("nav list empty (NavSimpefyInit not run?)\r\n");
        return -1;
    }

    printf("C区导航链表:\r\n");
    int idx = 0;
    struct NavListItem *p = head->next;
    while (p != head) {
        printf("  [%2d] x=%.3f y=%.3f yaw=%.2f", idx, p->x, p->y, p->yaw);
        if (p == cur) printf("  <-- current");
        if (p == qr)  printf("  <-- QR");
        printf("\r\n");
        p = p->next;
        idx++;
    }
    printf("total %d nodes\r\n", idx);
    return 0;
}

int NavPathCmd(int argc, char *argv[])
{
    if (argc < 2) {
        printf("Usage: navpath <fruit_id 1-12>\r\n");
        return -1;
    }

    uint8_t fruit_id = (uint8_t)atoi(argv[1]);
    if (fruit_id < 1 || fruit_id > 12) {
        printf("fruit_id must be 1-12\r\n");
        return -1;
    }

    struct NavListItem *w = FuritSelectNearest(fruit_id);
    if (w == NULL) {
        printf("no waypoint for fruit %d\r\n", fruit_id);
        return -1;
    }

    printf("fruit %d -> waypoint x=%.3f y=%.3f\r\n", fruit_id, w->x, w->y);

    struct NavListItem *start = NavGetCurrent();
    if (start == NULL) {
        printf("current node is NULL\r\n");
        return -1;
    }

    int n = NavPlanPath(NavGetHead(), start, w);
    printf("planned %d waypoints:\r\n", n);

    NavWaypoint_t wp;
    int i = 0;
    while (NavPathQueuePop(&wp)) {
        printf("  [%2d] x=%.3f y=%.3f yaw=%.2f\r\n", i++, wp.x, wp.y, wp.yaw);
    }
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    navlist,
    NavListCmd,
    "print C区 navigation linked list"
);

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    navpath,
    NavPathCmd,
    "plan & print path to fruit: navpath <fruit_id 1-12>"
);

/* ================================================================
 * C区种类匹配抓取（need_decision=1）
 * ================================================================ */

int SetGrabAimDecision(int argc, char *argv[])
{
    if (argc < 4) {
        printf("Usage: grab_c <x> <y> <type 11-16>\r\n");
        return -1;
    }

    float x = atof(argv[1]);
    float y = atof(argv[2]);
    uint8_t type = (uint8_t)atoi(argv[3]);
    struct GrabReq_t req = {x, y, 1, type};   /* need_decision=1：走 C区种类匹配 */
    if (xQueueSend(grab_ac_req, &req, pdMS_TO_TICKS(1)) != pdTRUE) {
        printf("grab ac queue full\r\n");
        return -1;
    }
    printf("send C区 decision grab req (%.2f, %.2f) type=%d\r\n", x, y, type);
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    grab_c,
    SetGrabAimDecision,
    "send C区 decision grab: grab_c <x> <y> <type 11-16> (need_decision=1)"
);

int GrabTestCmd(int argc, char *argv[])
{
    if (argc < 4) {
        printf("Usage: grab_t <x> <y> <type> [mature 0/1]\r\n");
        printf("  type: 11-16 或 apple/pear/nangua/lajiao/tomato/onion\r\n");
        printf("  mature: 1=只抓成熟(ripe), 0=成熟+坏果都抓(默认)\r\n");
        return -1;
    }

    float x = atof(argv[1]);
    float y = atof(argv[2]);

    /* 种类：支持数字(11-16)或字符串(与 voice 水果名一致) */
    uint8_t type;
    if (argv[3][0] >= '0' && argv[3][0] <= '9') {
        type = (uint8_t)atoi(argv[3]);
    } else {
        type = FruitNameToCode(argv[3]);
    }

    if (type < FRUIT_APPLE || type > FRUIT_ONION) {
        printf("invalid type: %s (expect 11-16 or apple/pear/nangua/lajiao/tomato/onion)\r\n",
               argv[3]);
        return -1;
    }

    uint8_t mature = (argc >= 5) ? (uint8_t)atoi(argv[4]) : 0;

    struct GrabReq_t req = {x, y, 1, type, mature};   /* need_decision=1：走 C区种类匹配 */
    if (xQueueSend(grab_ac_req, &req, pdMS_TO_TICKS(1)) != pdTRUE) {
        printf("grab ac queue full\r\n");
        return -1;
    }

    printf("grab_t: (%.2f, %.2f) type=%u mature=%u\r\n", x, y, type, mature);
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    grab_t,
    GrabTestCmd,
    "test grab with type string & mature flag: grab_t <x> <y> <type> [mature 0/1]"
);

/* ================================================================
 * 调试辅助：在 shell 直接触发一次 GrabAC 抓取，并阻塞等待完成
 * ================================================================ */
int GrabACCmd(int argc, char *argv[])
{
    if (argc < 3) {
        printf("Usage: grabac <x> <y> [dec 0/1] [type 11-16] [mature 0/1]\r\n");
        printf("  dec:    0=A区直接抓(默认)  1=C区种类匹配\r\n");
        printf("  type:   期望水果种类 11-16，仅 dec=1 时有效\r\n");
        printf("  mature: 1=只抓成熟  0=成熟+坏果(默认)\r\n");
        return -1;
    }

    float x = atof(argv[1]);
    float y = atof(argv[2]);
    uint8_t dec    = (argc >= 4) ? (uint8_t)atoi(argv[3]) : 0;
    uint8_t type   = (argc >= 5) ? (uint8_t)atoi(argv[4]) : 0;
    uint8_t mature = (argc >= 6) ? (uint8_t)atoi(argv[5]) : 0;

    struct GrabReq_t req = {x, y, dec, type, mature};

    /* 清掉可能残留的完成信号，避免把上次的完成当成这次的 */
    GrabResetNotify();

    if (xQueueSend(grab_ac_req, &req, pdMS_TO_TICKS(1)) != pdTRUE) {
        printf("grabac: grab_ac queue full (GrabAC busy?)\r\n");
        return -1;
    }
    printf("grabac: (%.2f, %.2f) dec=%u type=%u mature=%u -> waiting...\r\n",
           x, y, dec, type, mature);

    /* 阻塞等抓取完成，超时 30s（与 AppC 的 GRAB_TIMEOUT_MS 一致） */
    if (GrabNotifyWait(30000)) {
        printf("grabac: done\r\n");
        return 0;
    }
    printf("grabac: timeout\r\n");
    return -1;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    grabac,
    GrabACCmd,
    "debug: trigger one GrabAC grab and block until done: grabac <x> <y> [dec] [type] [mature]"
);

/* ================================================================
 * 调试辅助：查看/修改抓取半径 dy 修正增益（半径 = g_l_xy + gain*dy）
 * ================================================================ */
int RadiusGainCmd(int argc, char *argv[])
{
    if (argc < 2) {
        printf("radius_gain = %.5f m/px\r\n", (double)g_radius_dy_gain);
        printf("Usage: radius_gain <value>   (C区 dy→半径斜率, 默认约 0.00103)\r\n");
        return 0;
    }
    g_radius_dy_gain = (float)atof(argv[1]);
    printf("radius_gain set to %.5f m/px\r\n", (double)g_radius_dy_gain);
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    radius_gain,
    RadiusGainCmd,
    "debug: get/set C-zone dy->radius slope (m/px), radius = 0.45 - gain*(dy+1)"
);

/* ================================================================
 * 调试辅助：强制本次抓取按坏果处理（走移除流程）
 * ================================================================ */
int ForceBadCmd(int argc, char *argv[])
{
    if (argc < 2) {
        printf("force_bad = %u\r\n", g_force_bad);
        printf("Usage: force_bad <0|1>   (1=强制本次抓取走坏果移除流程)\r\n");
        return 0;
    }
    g_force_bad = (uint8_t)atoi(argv[1]);
    printf("force_bad set to %u\r\n", g_force_bad);
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    force_bad,
    ForceBadCmd,
    "debug: force next grab to be treated as bad fruit (removal flow)"
);

/* ================================================================
 * 调试辅助：在 shell 直接触发一次 GrabB 抓取，并阻塞等待完成
 * ================================================================ */
int GrabBCmd(int argc, char *argv[])
{
    if (argc < 2) {
        printf("Usage: grabb <dir> [recog]   (dir: 1/-1，recog: 1=只识别+播报不抓取，默认 0 抓取)\r\n");
        return -1;
    }

    int8_t dir = (atoi(argv[1]) >= 0) ? 1 : -1;
    uint8_t recog_only = (argc >= 3) ? (uint8_t)atoi(argv[2]) : 0;
    struct GrabBReq_t req = {.dir = dir, .fruit_type = 0, .recog_only = recog_only};

    /* 清掉可能残留的完成信号，避免把上次的完成当成这次的 */
    GrabBResetNotify();

    if (xQueueSend(grab_b_req, &req, pdMS_TO_TICKS(1)) != pdTRUE) {
        printf("grabb: grab_b queue full (GrabB busy?)\r\n");
        return -1;
    }
    printf("grabb: dir=%d recog_only=%u -> waiting...\r\n", dir, recog_only);

    /* 阻塞等抓取完成，超时 30s */
    if (GrabBNotifyWait(30000)) {
        printf("grabb: done\r\n");
        return 0;
    }
    printf("grabb: timeout\r\n");
    return -1;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    grabb,
    GrabBCmd,
    "debug: trigger one GrabB cycle (observe+decide+[grab+place] or 只识别+播报), block until done"
);

/* ================================================================
 * 调试辅助：查看/修改 B 区抓取半径/高度/姿态（现场标定用）
 * ================================================================ */
int BGrabParamCmd(int argc, char *argv[])
{
    if (argc < 2) {
        printf("b_grab: radius=%.3f high=%.3f low=%.3f pitch=%.3f areagain=%.3f\r\n",
               (double)g_b_grab_radius, (double)g_b_layer_high,
               (double)g_b_layer_low, (double)g_b_grab_pitch,
               (double)g_b_radius_area_gain);
        printf("Usage: b_grab <radius|high|low|pitch|areagain> <value>\r\n");
        return 0;
    }

    if (argc < 3) {
        printf("Usage: b_grab <radius|high|low|pitch|areagain> <value>\r\n");
        return -1;
    }

    float v = (float)atof(argv[2]);
    if (strcmp(argv[1], "radius") == 0)      { g_b_grab_radius = v; }
    else if (strcmp(argv[1], "high") == 0)   { g_b_layer_high = v; }
    else if (strcmp(argv[1], "low") == 0)    { g_b_layer_low = v; }
    else if (strcmp(argv[1], "pitch") == 0)  { g_b_grab_pitch = v; }
    else if (strcmp(argv[1], "areagain") == 0) { g_b_radius_area_gain = v; }
    else {
        printf("b_grab: unknown key '%s'\r\n", argv[1]);
        return -1;
    }
    printf("b_grab: %s set to %.3f\r\n", argv[1], (double)v);
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    b_grab,
    BGrabParamCmd,
    "debug: get/set B-zone grab params (radius/high/low/pitch)"
);

/* ================================================================
 * 调试辅助：底盘同侧两轮滑移检测的阈值与状态（现场标定用）
 * ================================================================ */
int ChassSlipCmd(int argc, char *argv[])
{
    if (argc < 2) {
        printf("slip: thresh=%d left=%d right=%d\r\n",
               (int)g_chass_slip_thresh, (int)g_chass_left_slip, (int)g_chass_right_slip);
        printf("Usage: slip <thresh_pulse> | slip reset\r\n");
        return 0;
    }

    if (strcmp(argv[1], "reset") == 0) {
        g_chass_left_slip  = 0;
        g_chass_right_slip = 0;
        printf("slip: flags cleared\r\n");
        return 0;
    }

    g_chass_slip_thresh = (int32_t)atoi(argv[1]);
    printf("slip: thresh set to %d\r\n", (int)g_chass_slip_thresh);
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    slip,
    ChassSlipCmd,
    "debug: get/set chassis slip detect threshold, or reset slip flags"
);

int MotSyncCmd(int argc, char *argv[])
{
    /* 无参数：打印用法 */
    if (argc < 2) {
        printf("usage:\r\n");
        printf("  motsync set <left_rpm> <right_rpm> [acc]   stage sync speed\r\n");
        printf("  motsync trigger                            fire sync trigger\r\n");
        printf("  motsync <left_rpm> <right_rpm> [acc]       stage + trigger\r\n");
        return -1;
    }

    /* 触发：立即执行上一次暂存的速度 */
    if (strcmp(argv[1], "trigger") == 0) {
        Chass_SyncTrigger();
        printf("motsync: trigger\r\n");
        return 0;
    }

    /* 仅设定（暂存，不触发） */
    if (strcmp(argv[1], "set") == 0) {
        if (argc < 4) {
            printf("motsync set <left_rpm> <right_rpm> [acc]\r\n");
            return -1;
        }
        int32_t left  = (int32_t)atoi(argv[2]);
        int32_t right = (int32_t)atoi(argv[3]);
        uint8_t acc   = (argc >= 5) ? (uint8_t)atoi(argv[4]) : 200;
        Chass_SetSpeedSync(left, right, acc);
        printf("motsync: staged left=%d right=%d acc=%u\r\n", (int)left, (int)right, (unsigned)acc);
        return 0;
    }

    /* 默认：设定并立即触发 */
    if (argc < 3) {
        printf("motsync <left_rpm> <right_rpm> [acc]\r\n");
        return -1;
    }
    int32_t left  = (int32_t)atoi(argv[1]);
    int32_t right = (int32_t)atoi(argv[2]);
    uint8_t acc   = (argc >= 4) ? (uint8_t)atoi(argv[3]) : 200;
    Chass_SetSpeedSync(left, right, acc);
    Chass_SyncTrigger();
    printf("motsync: left=%d right=%d acc=%u triggered\r\n", (int)left, (int)right, (unsigned)acc);
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    motsync,
    MotSyncCmd,
    "sync motor test: motsync set <L_rpm> <R_rpm> [acc] | trigger | <L_rpm> <R_rpm> [acc]"
);

int MotorCmd(int argc, char *argv[])
{
    /* 用法：motor <hcan> <id> <speed_rpm> [acc] */
    if (argc < 4) {
        printf("usage: motor <hcan 1/2> <id> <speed_rpm> [acc]\r\n");
        return -1;
    }

    CAN_HandleTypeDef *hcan = NULL;
    int hcan_no = atoi(argv[1]);
    if (hcan_no == 1) {
        hcan = &hcan1;
    } else if (hcan_no == 2) {
        hcan = &hcan2;
    } else {
        printf("motor: invalid hcan=%d (only 1/2)\r\n", hcan_no);
        return -1;
    }

    uint8_t id  = (uint8_t)atoi(argv[2]);
    int32_t rpm = (int32_t)atoi(argv[3]);
    uint8_t acc = (argc >= 5) ? (uint8_t)atoi(argv[4]) : 200;

    /* 正值顺时针，负值逆时针；速度取绝对值 */
    uint8_t  dir = (rpm > 0) ? MOTOR_DIR_CW : MOTOR_DIR_CCW;
    uint16_t abs = (rpm >= 0) ? (uint16_t)rpm : (uint16_t)(-rpm);

    /* 临时对象只用到 hcan/id，直接驱动单个电机 */
    Emm42_Motor_t motor;
    motor.hcan = hcan;
    motor.id   = id;

    if (Emm42_Motor_ControlSpeed(&motor, dir, abs, acc) != 0) {
        printf("motor: send fail\r\n");
        return -1;
    }

    printf("motor: hcan=%d id=%u rpm=%d dir=%s acc=%u\r\n",
           hcan_no, id, (int)rpm, (dir == MOTOR_DIR_CW) ? "CW" : "CCW", (unsigned)acc);
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    motor,
    MotorCmd,
    "single motor speed: motor <hcan 1/2> <id> <speed_rpm> [acc]"
);

int MotorSynCmd(int argc, char *argv[])
{
    /* 用法：motorsyn <id> <speed_rpm> [acc]，固定 hcan1，同步生效（暂存等待触发） */
    if (argc < 3) {
        printf("usage: motorsyn <id> <speed_rpm> [acc]\r\n");
        return -1;
    }

    uint8_t id  = (uint8_t)atoi(argv[1]);
    int32_t rpm = (int32_t)atoi(argv[2]);
    uint8_t acc = (argc >= 4) ? (uint8_t)atoi(argv[3]) : 200;

    uint8_t  dir = (rpm > 0) ? MOTOR_DIR_CW : MOTOR_DIR_CCW;
    uint16_t abs = (rpm >= 0) ? (uint16_t)rpm : (uint16_t)(-rpm);

    /* 固定 hcan1，同步生效：只暂存，等 motsync trigger 统一触发 */
    Emm42_Motor_t motor;
    motor.hcan = &hcan1;
    motor.id   = id;

    if (Emm42_Motor_ControlSpeedSy(&motor, dir, abs, acc) != 0) {
        printf("motorsyn: send fail\r\n");
        return -1;
    }

    printf("motorsyn: id=%u rpm=%d dir=%s acc=%u staged (wait trigger)\r\n",
           id, (int)rpm, (dir == MOTOR_DIR_CW) ? "CW" : "CCW", (unsigned)acc);
    return 0;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    motorsyn,
    MotorSynCmd,
    "sync single motor: motorsyn <id> <speed_rpm> [acc] on hcan1, wait trigger"
);

/* ================================================================
 * 坐标修正调试：在 shell 直接触发一次 LeftGroup[0] 坐标修正
 * ================================================================ */
int NavCorrectCmd(int argc, char *argv[])
{
    (void)argc;
    (void)argv;

    /* 清掉可能残留的完成信号，避免把上次的完成当成这次的 */
    NavCorrectResetNotify();

    if (NavCorrectTrigger() != 0) {
        printf("correct: task busy or not created\r\n");
        return -1;
    }
    printf("correct: triggered, waiting...\r\n");

    if (NavCorrectNotifyWait(30000)) {
        printf("correct: done\r\n");
        return 0;
    }
    printf("correct: timeout\r\n");
    return -1;
}

SHELL_EXPORT_CMD(
    SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
    correct,
    NavCorrectCmd,
    "debug: run LeftGroup[0] coordinate correction (camera align + laser)"
);
