#ifndef ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_EVENT_H
#define ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_EVENT_H

#include "osal_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 事件标志不透明句柄 */
typedef struct osal_event_obj *osal_event_t;

/** 事件标志位宽（32 位） */
typedef uint32_t osal_event_flags_t;

/** 等待模式 */
typedef enum {
    OSAL_EVENT_WAIT_ANY = 0,
    OSAL_EVENT_WAIT_ALL = 1
} osal_event_wait_mode_e;

osal_status_e Osal_Event_Create(osal_event_t *out_event);

osal_status_e Osal_Event_Delete(osal_event_t event);

osal_status_e Osal_Event_Set(osal_event_t event, osal_event_flags_t flags);

osal_status_e Osal_Event_Clear(osal_event_t event, osal_event_flags_t flags);

osal_status_e Osal_Event_Wait(osal_event_t event,
                              osal_event_flags_t flags,
                              osal_event_wait_mode_e mode,
                              uint32_t timeout_ms,
                              osal_event_flags_t *out_flags);

/** 中断上下文安全置位 */
osal_status_e Osal_Event_SetFromIsr(osal_event_t event,
                                    osal_event_flags_t flags);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_EVENT_H */
