/**
  * @file    Terminal_StringParse.c
  * @brief   Terminal 字符串命令解析器实现 + UART1 默认命令集
  *--------------------------------------------------------------------------
  * 行缓冲、'E' 结束判定、溢出丢弃全部在本模块内部完成；
  * 上层只需逐字节 FeedByte，或在任务上下文一次性交付整行 Line。
  */
#include "terminal_string_parse.h"
#include <string.h>

/*============================================================================
 * UART1 默认调试命令集
 *============================================================================*/
float ChassisEnable_Param1 = 0.0f;
float ChassisEnable_Param2 = 0.0f;
float GimbalEnable_Param1  = 0.0f;
float GimbalEnable_Param2  = 0.0f;
float MoveTo_Param1 = 0.0f;
float MoveTo_Param2 = 0.0f;
float TurnDeg_Param1 = 0.0f;
float PrintfCode_Param1 = 0.0f;
float PrintfCode_Param2 = 0.0f;

volatile uint32_t MoveTo_Seq  = 0U;
volatile uint32_t TurnDeg_Seq = 0U;

const char *const g_term_cmd_names[TERM_CMD_NUM] = {
    "ChassisEnable",
    "GimbalEnable",
    "MoveTo",
    "TurnDeg",
    "PrintfCode",
};

void Terminal_DefaultCmdDispatch(Terminal_StringParse_t *sp,
                                 uint8_t id, float param, float param2)
{
    (void)sp;
    switch (id)
    {
    case TERM_CMD_CHASSISENABLE:
        ChassisEnable_Param1 = param;
        ChassisEnable_Param2 = param2;
        break;
    case TERM_CMD_GIMBALENABLE:
        GimbalEnable_Param1 = param;
        GimbalEnable_Param2 = param2;
        break;
    case TERM_CMD_MOVETO:
        MoveTo_Param1 = param;
        MoveTo_Param2 = param2;
        MoveTo_Seq++;
        break;
    case TERM_CMD_TURNDEG:
        TurnDeg_Param1 = param;
        TurnDeg_Seq++;
        break;
    case TERM_CMD_PRINTFCODE:
        PrintfCode_Param1 = param;
        PrintfCode_Param2 = param2;
        break;
    default:
        break;
    }
}

/*============================================================================
 * 内部工具
 *============================================================================*/
static uint8_t term_sp_is_sep(char c)
{
    return (c == ' ') || (c == '\t') || (c == '\r') || (c == '\n');
}

static uint8_t term_sp_str_to_float(const char *s, uint16_t len, float *out)
{
    float    value = 0.0f, frac = 1.0f;
    uint8_t  has_digit = 0U, has_dot = 0U;
    uint16_t i = 0U;
    int8_t   sign = 1;

    if (len == 0U) return 0U;
    if (s[0] == '-') { sign = -1; i = 1U; }
    else if (s[0] == '+') { i = 1U; }

    for (; i < len; i++)
    {
        if ((s[i] >= '0') && (s[i] <= '9'))
        {
            if (has_dot) { frac *= 10.0f; value += (float)(s[i] - '0') / frac; }
            else         { value = value * 10.0f + (float)(s[i] - '0'); }
            has_digit = 1U;
        }
        else if ((s[i] == '.') && !has_dot)
        {
            has_dot = 1U;
        }
        else
        {
            return 0U;
        }
    }
    if (!has_digit) return 0U;
    *out = (float)sign * value;
    return 1U;
}

static uint8_t term_sp_find_id(const Terminal_StringParse_t *sp,
                               const char *name, uint16_t len)
{
    uint8_t i;
    for (i = 0U; i < sp->cmd_num; i++)
    {
        if ((sp->names[i] != NULL) &&
            (strlen(sp->names[i]) == (size_t)len) &&
            (memcmp(sp->names[i], name, len) == 0))
        {
            return i;
        }
    }
    return sp->cmd_num;
}

/*============================================================================
 * 公开接口
 *============================================================================*/
void Terminal_StringParse_Init(Terminal_StringParse_t *sp,
                               const char *const *names, uint8_t cmd_num,
                               Terminal_SP_CmdDispatch_t dispatch, void *user)
{
    if (sp == NULL) return;
    (void)memset(sp, 0, sizeof(*sp));
    sp->names    = names;
    sp->cmd_num  = cmd_num;
    sp->status   = (uint8_t)TERM_SP_OK;
    sp->dispatch = dispatch;
    sp->user     = user;
}

void Terminal_StringParse_Reset(Terminal_StringParse_t *sp)
{
    if (sp == NULL) return;
    sp->line_idx = 0U;
    sp->line_buf[0] = (uint8_t)'\0';
}

/*
 * 逐字节喂入（ISR 安全）：
 *   - 遇 'E'：把 'E' 入尾、'\0' 收尾、交付 Line、清行；
 *   - 其他字节：追加到行缓冲；
 *   - 行满：清行（丢弃整条），等待下一个 'E' 重新对齐。
 */
void Terminal_StringParse_FeedByte(Terminal_StringParse_t *sp, uint8_t b)
{
    if (sp == NULL) return;

    if (b == (uint8_t)'E')
    {
        if (sp->line_idx < (TERM_SP_LINE_BUF_SIZE - 1U))
        {
            sp->line_buf[sp->line_idx++] = b;
        }
        sp->line_buf[sp->line_idx] = (uint8_t)'\0';
        Terminal_StringParse_Line(sp, (const char *)sp->line_buf, sp->line_idx);
        sp->line_idx = 0U;
        return;
    }

    if (sp->line_idx < (TERM_SP_LINE_BUF_SIZE - 1U))
    {
        sp->line_buf[sp->line_idx++] = b;
    }
    else
    {
        sp->line_idx = 0U;
        sp->line_overflow_cnt++;
    }
}

void Terminal_StringParse_Line(Terminal_StringParse_t *sp,
                               const char *line, uint16_t len)
{
    int      pos = 0, t_start, t_end;
    float    v;
    uint8_t  id;
    uint8_t  have_name = 0U;
    uint8_t  name_id   = 0U;
    uint8_t  nparam    = 0U;
    float    p1 = 0.0f;
    float    p2 = 0.0f;

    if ((sp == NULL) || (line == NULL)) return;

    sp->rx_len = len;
    sp->status = (uint8_t)TERM_SP_OK;
    if (len == 0U) return;

    while (pos < (int)len)
    {
        while ((pos < (int)len) && term_sp_is_sep(line[pos])) pos++;
        if (pos >= (int)len) break;

        t_start = pos;
        while ((pos < (int)len) && !term_sp_is_sep(line[pos])) pos++;
        t_end = pos;

        if (((t_end - t_start) == 1) && (line[t_start] == 'E'))
        {
            if (have_name)
            {
                if (nparam <= TERM_SP_MAX_PARAM)
                {
                    sp->param  = p1;
                    sp->param2 = p2;
                    if (sp->dispatch != NULL)
                    {
                        sp->dispatch(sp, name_id, p1, p2);
                    }
                }
                else
                {
                    sp->status = (uint8_t)TERM_SP_BAD_PARAM;
                }
            }
            have_name = 0U;
            nparam    = 0U;
            p1 = 0.0f;
            p2 = 0.0f;
            continue;
        }

        if (term_sp_str_to_float(line + t_start, (uint16_t)(t_end - t_start), &v))
        {
            if (have_name == 0U)         sp->status = (uint8_t)TERM_SP_BAD_PARAM;
            else if (nparam == 0U)       { p1 = v; nparam = 1U; }
            else if (nparam == 1U)       { p2 = v; nparam = 2U; }
            else                         nparam = 3U;
            continue;
        }

        if (have_name) sp->status = (uint8_t)TERM_SP_NO_TERM;
        id = term_sp_find_id(sp, line + t_start, (uint16_t)(t_end - t_start));
        if (id >= sp->cmd_num)
        {
            sp->status = (uint8_t)TERM_SP_UNKNOWN;
            have_name = 0U;
            nparam    = 0U;
            continue;
        }
        have_name = 1U;
        name_id   = id;
        nparam    = 0U;
        p1 = 0.0f;
        p2 = 0.0f;
    }

    if (have_name) sp->status = (uint8_t)TERM_SP_NO_TERM;

    if (sp->status != (uint8_t)TERM_SP_OK)
    {
        sp->parse_fail_cnt++;
    }
}