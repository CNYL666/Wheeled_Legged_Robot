/**
  * @file    Terminal_StringParse.h
  * @brief   Terminal 字符串命令解析器 + 默认命令集（无 HAL / 无 RTOS 依赖）
  *--------------------------------------------------------------------------
  * 帧格式：字段以空白分隔，命令必须以独立的 'E' 结束；
  *         命令名后跟 0~2 个数字参数：
  *   无参数 : MoveTo E          -> 参数1=0、参数2=0
  *   单参数 : MoveTo 1.0 E      -> 参数1=1.0、参数2=0
  *   双参数 : MoveTo 1.0 2.0 E  -> 参数1=1.0、参数2=2.0
  *
  * 对外提供两个入口：
  *   - FeedByte：逐字节喂入（ISR 常用），内部维护行缓冲、'E' 判定、溢出丢弃；
  *   - Line    ：一次性交付整行（任务上下文可选），与 FeedByte 共用一个核心。
  * 解析器内部无全局状态，可在 ISR 上下文安全运行。
  */
#ifndef __TERMINAL_STRINGPARSE_H__
#define __TERMINAL_STRINGPARSE_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define TERM_SP_MAX_PARAM        2U
#define TERM_SP_LINE_BUF_SIZE    128U   /*!< 解析器内部行缓冲大小 */

typedef enum {
    TERM_SP_OK        = 0,
    TERM_SP_NO_TERM   = 1,
    TERM_SP_UNKNOWN   = 2,
    TERM_SP_BAD_PARAM = 3
} Terminal_SP_Status_t;

typedef struct Terminal_StringParse Terminal_StringParse_t;

typedef void (*Terminal_SP_CmdDispatch_t)(Terminal_StringParse_t *sp,
                                          uint8_t id, float param1, float param2);

struct Terminal_StringParse
{
    const char *const *names;
    uint8_t            cmd_num;

    /* 行缓冲与状态：FeedByte 内部维护，外部只读 */
    uint8_t            line_buf[TERM_SP_LINE_BUF_SIZE];
    uint16_t           line_idx;
    uint32_t           line_overflow_cnt;   /*!< 行溢出丢弃计数 */
    uint32_t           parse_fail_cnt;      /*!< 解析非法计数 */

    uint16_t           rx_len;              /*!< 最近一次交付的行字节数 */
    float              param;
    float              param2;
    uint8_t            status;

    Terminal_SP_CmdDispatch_t dispatch;
    void              *user;
};

void Terminal_StringParse_Init(Terminal_StringParse_t *sp,
                               const char *const *names, uint8_t cmd_num,
                               Terminal_SP_CmdDispatch_t dispatch, void *user);

/* 逐字节喂入：内部处理 'E' 结束、行缓冲、溢出 */
void Terminal_StringParse_FeedByte(Terminal_StringParse_t *sp, uint8_t b);

/* 一次性交付整行（可选，任务上下文用） */
void Terminal_StringParse_Line(Terminal_StringParse_t *sp,
                               const char *line, uint16_t len);

/* 复位行缓冲（错误恢复时清掉半个行） */
void Terminal_StringParse_Reset(Terminal_StringParse_t *sp);

/*==================== UART1 默认调试命令集 ====================*/
enum {
    TERM_CMD_CHASSISENABLE = 0,
    TERM_CMD_GIMBALENABLE,
    TERM_CMD_MOVETO,
    TERM_CMD_TURNDEG,
    TERM_CMD_PRINTFCODE,
    TERM_CMD_NUM
};

extern const char *const g_term_cmd_names[TERM_CMD_NUM];

extern float ChassisEnable_Param1;
extern float ChassisEnable_Param2;
extern float GimbalEnable_Param1;
extern float GimbalEnable_Param2;
extern float MoveTo_Param1;
extern float MoveTo_Param2;
extern float TurnDeg_Param1;
extern float PrintfCode_Param1;
extern float PrintfCode_Param2;
extern volatile uint32_t MoveTo_Seq;
extern volatile uint32_t TurnDeg_Seq;

/* 默认分发：仅变量赋值，ISR 安全，禁止在此调用任何阻塞 API */
void Terminal_DefaultCmdDispatch(Terminal_StringParse_t *sp,
                                 uint8_t id, float param, float param2);

#ifdef __cplusplus
}
#endif

#endif /* __TERMINAL_STRINGPARSE_H__ */