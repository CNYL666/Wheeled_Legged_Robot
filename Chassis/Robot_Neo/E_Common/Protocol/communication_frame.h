#ifndef __COMMUNICATION_FRAME_H
#define __COMMUNICATION_FRAME_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>

/* ============================================================
 *  0. packed / 静态断言 / 字节序
 * ============================================================ */
#if defined(_MSC_VER)
  #define CF_PACKED_BEGIN  __pragma(pack(push, 1))
  #define CF_PACKED_END    __pragma(pack(pop))
  #define CF_PACKED
#elif defined(__GNUC__) || defined(__clang__)
  #define CF_PACKED_BEGIN
  #define CF_PACKED_END
  #define CF_PACKED        __attribute__((packed))
#else
  #error "Define CF_PACKED_BEGIN/END for your toolchain"
#endif

#if defined(__cplusplus)
  #define CF_STATIC_ASSERT(c, m) static_assert(c, m)
#else
  #define CF_STATIC_ASSERT(c, m) _Static_assert(c, m)
#endif

#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
  #error "Communication frame requires little-endian platform"
#endif

/* ============================================================
 *  1. 协议常量
 * ============================================================ */
#define CF_PROTOCOL_VERSION            0x05u
#define CHASSIS_CONTROL_FRAME_LEN      64u
#define CHASSIS_FEEDBACK_FRAME_LEN     64u
#define SUPERCAP_CONTROL_BLOCK_LEN     8u

typedef uint8_t Gimbal_Relative_Dir_t;
#define Dir_F   ((Gimbal_Relative_Dir_t)0)
#define Dir_B   ((Gimbal_Relative_Dir_t)1)
#define Dir_L   ((Gimbal_Relative_Dir_t)2)
#define Dir_R   ((Gimbal_Relative_Dir_t)3)
#define Dir_FR  ((Gimbal_Relative_Dir_t)4)
#define Dir_FL  ((Gimbal_Relative_Dir_t)5)
#define Dir_BL  ((Gimbal_Relative_Dir_t)6)
#define Dir_BR  ((Gimbal_Relative_Dir_t)7)


#define CHASSIS_DISABLE_MODE ((uint8_t)0)
#define CHASSIS_IDLE_MODE ((uint8_t)1)
#define CHASSIS_NORMAL_MOVING_MODE ((uint8_t)2)
#define CHASSIS_ROTATING_MODE ((uint8_t)3)







/* ============================================================
 *  2. 超级电容控制块：8 字节
 * ============================================================ */
CF_PACKED_BEGIN
typedef struct CF_PACKED {
    uint8_t  battery_level;               /* 0~100 %，能量值 */
    uint8_t  _reserved_cap_1_;
    uint8_t  _reserved_cap_2_;
    uint8_t  _reserved_cap_3_;
    uint8_t  _reserved_cap_4_;
    uint8_t  _reserved_cap_5_;
    uint8_t  _reserved_cap_6_;
    uint8_t  _reserved_cap_7_;
} supercapacitor_control_t;
CF_PACKED_END

CF_STATIC_ASSERT(sizeof(supercapacitor_control_t) == SUPERCAP_CONTROL_BLOCK_LEN,
                 "cap block must be 8B");

/* ============================================================
 *  3. 底盘控制帧：64 字节（业务字段全上移）
 *
 *  布局：
 *    @0 ~ 8   业务区 A：6×u8 状态 + 3×i8 比例（9B）
 *    @9       对齐洞（1B，让 int16 偶数对齐）
 *    @10~11   业务区 B：gimbal_front_6020_angle（int16）
 *    @12~19   业务区 C：supercapacitor_control_t（8B）
 *    @20~23   锚点 _anchor_ctrl_pad_begin_
 *    @24~59   普通填充 9×u32
 *    @60~63   锚点 _anchor_ctrl_pad_end_
 *
 *  命名约定：
 *    _anchor_*     锚点：可业务化，改名字/宽度/位置后【须同步断言区】
 *    _padding_*    普通填充：可转正，断言区零改动
 *    _pad_align_*  结构性对齐洞：永久保留，不改名、不转正
 *    _reserved_*   嵌套块预留：块内扩展专用
 * ============================================================ */
CF_PACKED_BEGIN
typedef struct CF_PACKED {
    /* ---- 业务区 A1：状态（6B，@0~5）---- */
    uint8_t  Chassis_Mode;
    uint8_t  Gimbal_Relative_Move_Dir;
    uint8_t  Park_Flag;
    uint8_t  Auto_Jump_Start_Flag;
    uint8_t  Auto_Cap_Control_Flag;
    uint8_t  Auto_Park_Flag;

    /* ---- 业务区 A2：比例（3B，@6~8）---- */
    int8_t   Move_Speed_Ratio;            /* -100~100 */
    int8_t   Rotate_Speed_Ratio;          /* -100~100 */
    int8_t   Body_Ground_Height_Ratio;    /* -100~100 */

    /* ---- 结构性对齐洞（1B，@9）：永久填 0，不改名/不转正 ----
     * 作用：让后续 int16 从偶数偏移 @10 开始 */
    uint8_t  _pad_align_ctrl_01_;

    /* ---- 业务区 B：云台角（2B，@10~11，偶数偏移）---- */
    int16_t  gimbal_front_6020_angle;     /* 1000 = 1rad, 0~6283 */

    /* ---- 业务区 C：超容块（8B，@12~19）---- */
    supercapacitor_control_t Supercapacitor_Control;

    /* ---- 锚点：padding 区起点（4B，@20）----
     * 可业务化；改名/改宽/挪位后须同步断言区 */
    uint32_t _anchor_ctrl_pad_begin_;

    /* ---- 普通填充（36B，@24~59）：可转正，不参与断言 ---- */
    uint32_t Manual_Jump_Start_Flag;       /* @24 */
    uint32_t _padding_ctrl_u32_02_;       /* @28 */
    uint32_t _padding_ctrl_u32_03_;       /* @32 */
    uint32_t _padding_ctrl_u32_04_;       /* @36 */
    uint32_t _padding_ctrl_u32_05_;       /* @40 */
    uint32_t _padding_ctrl_u32_06_;       /* @44 */
    uint32_t _padding_ctrl_u32_07_;       /* @48 */
    uint32_t _padding_ctrl_u32_08_;       /* @52 */
    uint32_t _padding_ctrl_u32_09_;       /* @56 */

    /* ---- 锚点：padding 区终点（4B，@60）----
     * 可业务化；改名/改宽/挪位后须同步断言区 */
    uint32_t _anchor_ctrl_pad_end_;

} Chassis_Control_Frame_t;
CF_PACKED_END

/* 控制帧契约（只引用锚点 + sizeof） */
CF_STATIC_ASSERT(sizeof(Chassis_Control_Frame_t) == CHASSIS_CONTROL_FRAME_LEN,
                 "control frame must be 64B");
CF_STATIC_ASSERT(offsetof(Chassis_Control_Frame_t, _anchor_ctrl_pad_begin_) == 20,
                 "ctrl anchor begin @20");
CF_STATIC_ASSERT(offsetof(Chassis_Control_Frame_t, _anchor_ctrl_pad_end_)   == 60,
                 "ctrl anchor end @60");

/* ============================================================
 *  4. 底盘反馈帧：64 字节（业务字段全上移）
 *
 *  布局：
 *    @0 ~ 5   业务区 A：6×u8 状态
 *    @6 ~ 7   锚点 _anchor_fb_align_head_（u16，锁定 int16 组 @8）
 *    @8 ~19   业务区 B：6×int16（Move/Rotate/Body/Pitch/Roll/Yaw）
 *    @20~21   业务区 C：2×u8 Stability
 *    @22~29   业务区 D：4×int16（Move/Rotate/Body_Max/Min）
 *    @30~31   对齐洞（2B，让 cap @32）
 *    @32~39   业务区 E：supercapacitor_control_t（8B）
 *    @40~43   锚点 _anchor_fb_pad_begin_
 *    @44~59   普通填充 4×u32
 *    @60~63   锚点 _anchor_fb_pad_end_
 * ============================================================ */
CF_PACKED_BEGIN
typedef struct CF_PACKED {
    /* ---- 业务区 A：状态（6B，@0~5）---- */
    uint8_t  Current_Chassis_Mode;
    uint8_t  Chassis_Error_Code;
    Gimbal_Relative_Dir_t Current_Gimbal_Relative_Move_Dir;
    uint8_t  Auto_Jump_Trigger_Flag;
    uint8_t  Max_Hip_Motor_Temp;          /* 摄氏度 */
    uint8_t  Current_Park_Flag;

    /* ---- 锚点：int16 组起始（2B，@6~7）----
     * 锁定 int16 组起始偏移 @8（保证全偶数偏移）；
     * 可业务化；改名字/宽度/位置后须同步断言区；
     * 改宽度会导致后续所有偏移漂移，需重排布局并同步全部断言 */
    uint16_t _anchor_fb_align_head_;

    /* ---- 业务区 B：6×int16（12B，@8~19，全偶数偏移）---- */
    int16_t  Current_Move_Speed;          /* 100 = 1 m/s   */
    int16_t  Current_Rotate_Speed;        /* 100 = 1 rad/s */
    int16_t  Current_Body_Ground_Height;  /* 100 = 1 m     */
    int16_t  Chassis_Pitch;               /* 100 = 1 rad   */
    int16_t  Chassis_Roll;
    int16_t  Chassis_Yaw;

    /* ---- 业务区 C：稳定性（2B，@20~21）---- */
    uint8_t  Stability_Level;             /* 0~100，角度/角速度权衡 */
    uint8_t  Stability_threshold;         /* 0~100，低于则短暂制动重启 */

    /* ---- 业务区 D：4×int16（8B，@22~29，全偶数偏移）---- */
    int16_t  Move_Speed_Max;
    int16_t  Rotate_Speed_Max;
    int16_t  Body_Ground_Height_Max;
    int16_t  Body_Ground_Height_Min;

    /* ---- 结构性对齐洞（2B，@30~31）：永久填 0，不改名/不转正 ----
     * 作用：让 cap 块从 4 倍数偏移 @32 开始 */
    uint8_t  _pad_align_fb_01_;
    uint8_t  _pad_align_fb_02_;

    /* ---- 业务区 E：超容块（8B，@32~39）---- */
    supercapacitor_control_t Current_Supercapacitor_Control;

    /* ---- 锚点：padding 区起点（4B，@40）----
     * 可业务化；改名/改宽/挪位后须同步断言区 */
    uint32_t _anchor_fb_pad_begin_;

    /* ---- 普通填充（16B，@44~59）：可转正，不参与断言 ---- */
    uint32_t _padding_fb_u32_01_;         /* @44 */
    uint32_t _padding_fb_u32_02_;         /* @48 */
    uint32_t _padding_fb_u32_03_;         /* @52 */
    uint32_t _padding_fb_u32_04_;         /* @56 */

    /* ---- 锚点：padding 区终点（4B，@60）----
     * 可业务化；改名/改宽/挪位后须同步断言区 */
    uint32_t _anchor_fb_pad_end_;

} Chassis_Feedback_Frame_t;
CF_PACKED_END

/* 反馈帧契约（只引用锚点 + sizeof） */
CF_STATIC_ASSERT(sizeof(Chassis_Feedback_Frame_t) == CHASSIS_FEEDBACK_FRAME_LEN,
                 "feedback frame must be 64B");
CF_STATIC_ASSERT(offsetof(Chassis_Feedback_Frame_t, _anchor_fb_align_head_) == 6,
                 "fb align anchor @6 (locks int16 group start @8)");
CF_STATIC_ASSERT(offsetof(Chassis_Feedback_Frame_t, _anchor_fb_pad_begin_)  == 40,
                 "fb anchor begin @40");
CF_STATIC_ASSERT(offsetof(Chassis_Feedback_Frame_t, _anchor_fb_pad_end_)    == 60,
                 "fb anchor end @60");

/* ============================================================
 *  5. 使用契约
 *
 *  A. 两帧恒 64 字节，memcpy 直传；小端；大端 #error
 *  B. 发送：memset 0 → 赋值 → memcpy(payload,&f,64)
 *    接收：memcpy(&f,payload,64)
 *
 *  C. 字段命名约定：
 *       _anchor_*     锚点字段：
 *                     - 保留锚点语义时：用作布局哨兵，业务代码不读写
 *                     - 需要业务化时：可直接改名/复用为真实字段
 *                     - 【重要】改名字/宽度/位置后，必须同步断言区
 *                     - 改宽/挪位导致后续字段漂移，需一并调整后续布局
 *       _padding_*    普通填充：可转正成真实字段，断言区零改动
 *       _pad_align_*  结构性对齐洞：永久保留，不改名、不转正
 *                     （改了会破坏 int16/u32 对齐，后续锚点断言会炸）
 *       _reserved_*   超容块预留：超容扩展专用
 *
 *  D. 断言区只引用 _anchor_* + sizeof，业务字段零参与。
 *     业务字段被"间接锁定"：
 *       - 业务字段字节数变化 → 后续 _anchor_* 偏移漂移 → offsetof 炸
 *       - 总大小变化 → sizeof 炸
 *     因此普通业务字段可自由改名、转正、拆 int16/float，
 *     只要不改变业务区总字节数，断言区零改动、编译直过。
 *
 *  E. 三类修改对应的断言处理：
 *       ① 转正普通 _padding_* / 改普通业务字段名
 *          → 断言区【零改动】，编译直过
 *       ② 把 _anchor_* 改名成业务字段（保持宽度与位置不变）
 *          → 断言区【只改字段名】，offsetof 数值不变
 *       ③ 改 _anchor_* 宽度 / 挪位置 / 删除
 *          → 后续字段偏移漂移，需同步：
 *            · 调整后续布局（保持总 64 字节）
 *            · 更新断言区【所有受影响 offsetof】
 *            · 若总大小变化，须 bump CF_PROTOCOL_VERSION
 *
 *  F. 接收端建议：可用"锚点区是否全 0"做版本一致性判断。
 *     若锚点已业务化，此校验失效，改用 CF_PROTOCOL_VERSION 协商。
 *
 *  G. gimbal_front_6020_angle：1000=1rad，0~6283，两端同缩放
 * ============================================================ */

#ifdef __cplusplus
}
#endif

#endif /* __COMMUNICATION_FRAME_H */