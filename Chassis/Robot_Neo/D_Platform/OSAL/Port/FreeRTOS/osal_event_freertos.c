/**
  * @file    osal_event_freertos.c
  * @brief   OSAL 事件标志接口的 FreeRTOS/CMSIS-RTOS2 适配实现
  */

#include "osal_freertos_port.h"
#include "osal_event.h"

static osal_status_e Osal_Event_MapCmsisError(uint32_t result)
{
    switch (result) {
        case osFlagsErrorTimeout:
            return OSAL_TIMEOUT;
        case osFlagsErrorResource:
            return OSAL_BUSY;
        case osFlagsErrorParameter:
            return OSAL_INVALID_PARAM;
        case osFlagsErrorISR:
            return OSAL_INVALID_CONTEXT;
        case osFlagsErrorUnknown:
        default:
            return OSAL_ERROR;
    }
}

osal_status_e Osal_Event_Create(osal_event_t *out_event)
{
    osEventFlagsId_t event_id;

    if (out_event == NULL) {
        return OSAL_INVALID_PARAM;
    }

    event_id = osEventFlagsNew(NULL);
    if (event_id == NULL) {
        return OSAL_NO_MEMORY;
    }

    *out_event = (osal_event_t)event_id;
    return OSAL_OK;
}

osal_status_e Osal_Event_Delete(osal_event_t event)
{
    if (event == NULL) {
        return OSAL_INVALID_PARAM;
    }
    return Osal_Port_StatusFromCmsis(
        osEventFlagsDelete((osEventFlagsId_t)event));
}

osal_status_e Osal_Event_Set(osal_event_t event, osal_event_flags_t flags)
{
    uint32_t result;

    if (event == NULL) {
        return OSAL_INVALID_PARAM;
    }

    result = osEventFlagsSet((osEventFlagsId_t)event, flags);
    if ((result & osFlagsError) != 0u) {
        return Osal_Event_MapCmsisError(result);
    }
    return OSAL_OK;
}

osal_status_e Osal_Event_Clear(osal_event_t event, osal_event_flags_t flags)
{
    uint32_t result;

    if (event == NULL) {
        return OSAL_INVALID_PARAM;
    }

    result = osEventFlagsClear((osEventFlagsId_t)event, flags);
    if ((result & osFlagsError) != 0u) {
        return Osal_Event_MapCmsisError(result);
    }
    return OSAL_OK;
}

osal_status_e Osal_Event_Wait(osal_event_t event,
                              osal_event_flags_t flags,
                              osal_event_wait_mode_e mode,
                              uint32_t timeout_ms,
                              osal_event_flags_t *out_flags)
{
    uint32_t options;
    uint32_t result;
    uint32_t ticks;

    if ((event == NULL) || (out_flags == NULL) || (flags == 0u)) {
        return OSAL_INVALID_PARAM;
    }

    options = (mode == OSAL_EVENT_WAIT_ALL) ? osFlagsWaitAll : osFlagsWaitAny;
    ticks = Osal_Port_TimeoutToTicks(timeout_ms);

    result = osEventFlagsWait((osEventFlagsId_t)event, flags, options, ticks);
    if ((result & osFlagsError) != 0u) {
        return Osal_Event_MapCmsisError(result);
    }

    *out_flags = result;
    return OSAL_OK;
}

osal_status_e Osal_Event_SetFromIsr(osal_event_t event,
                                    osal_event_flags_t flags)
{
    uint32_t result;

    if (event == NULL) {
        return OSAL_INVALID_PARAM;
    }

    result = osEventFlagsSet((osEventFlagsId_t)event, flags);
    if ((result & osFlagsError) != 0u) {
        return Osal_Event_MapCmsisError(result);
    }
    return OSAL_OK;
}
