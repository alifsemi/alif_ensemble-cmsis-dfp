/* Copyright (C) 2022 Alif Semiconductor - All Rights Reserved.
 * Use, distribution and modification of this code is permitted under the
 * terms stated in the Alif Semiconductor Software License Agreement
 *
 * You should have received a copy of the Alif Semiconductor Software
 * License Agreement with this file. If not, please write to:
 * contact@alifsemi.com, or visit: https://alifsemi.com/license
 *
 */

/*******************************************************************************
 * @file     Driver_DMA.c
 * @author   Sudhir Sreedharan
 * @email    sudhir@alifsemi.com
 * @version  V1.0.0
 * @date     04-Nov-2020
 * @brief    CMSIS-Driver for DMA.
 * @bug      None.
 * @Note     None
 ******************************************************************************/
/* Includes ------------------------------------------------------------------*/
#include "Driver_DMA_Private.h"
#include <evtrtr.h>
#include <dma_op.h>
#include <string.h>
#include "sys_utils.h"

#if defined(RTE_Drivers_DMA)

#if ((RTE_DMA1) || (RTE_DMA2))
#define RTE_DMALOCAL 1
#endif

#if !((RTE_DMA0) || (RTE_DMALOCAL))
#error "DMA is not enabled in the RTE_Device.h"
#endif

#define ARM_DMA_DRV_VERSION ARM_DRIVER_VERSION_MAJOR_MINOR(2, 2) /*!< DMA Driver Version */
#define DMA_EVENT_MAP_FREE      0xFFU
#define DMA_EVENT_MAP_RESERVED  0xFEU
#define DMA_INVALID_CHANNEL_NUM 0xFFU
#define DMA_EVENT_NUM_BITS      5U
#define DMA_EVENT_NUM_MASK      ((1U << DMA_EVENT_NUM_BITS) - 1U)

static const ARM_DRIVER_VERSION DriverVersion = {ARM_DMA_API_VERSION, ARM_DMA_DRV_VERSION};

/* ----------  Local DMA Driver Access Struct Alias & RTE alias  ---------- */
#if defined(RTSS_HP)
#define Driver_DMALOCAL                   Driver_DMA1

#define RTE_DMALOCAL_APB_INTERFACE        RTE_DMA1_APB_INTERFACE
#define RTE_DMALOCAL_ABORT_IRQ_PRI        RTE_DMA1_ABORT_IRQ_PRI
#define RTE_DMALOCAL_BOOT_IRQ_NS_STATE    RTE_DMA1_BOOT_IRQ_NS_STATE
#define RTE_DMALOCAL_BOOT_PERIPH_NS_STATE RTE_DMA1_BOOT_PERIPH_NS_STATE

#elif defined(RTSS_HE)
#define Driver_DMALOCAL                   Driver_DMA2

#define RTE_DMALOCAL_APB_INTERFACE        RTE_DMA2_APB_INTERFACE
#define RTE_DMALOCAL_ABORT_IRQ_PRI        RTE_DMA2_ABORT_IRQ_PRI
#define RTE_DMALOCAL_BOOT_IRQ_NS_STATE    RTE_DMA2_BOOT_IRQ_NS_STATE
#define RTE_DMALOCAL_BOOT_PERIPH_NS_STATE RTE_DMA2_BOOT_PERIPH_NS_STATE

#else
#error device not specified!
#endif

/* Driver Capabilities */
static const ARM_DMA_CAPABILITIES DriverCapabilities = {
    1, /* supports memory to memory operation */
    1, /* supports memory to peripheral operation */
    1, /* supports peripheral to memory operation */
    0, /* supports Scatter Gather */
    1, /* supports Secure/Non-Secure mode operation */
    0  /* reserved (must be zero) */
};

#if (RTE_DMA0)
static DMA_RESOURCES DMA0 = {
    .regs               = NULL,
    .state              = {0},
    .irq_start          = DMA0_IRQ0_IRQn,
    .abort_irq_priority = RTE_DMA0_ABORT_IRQ_PRI,
    .instance           = DMA_INSTANCE_0,
};
#endif

#if (RTE_DMALOCAL)
static DMA_RESOURCES DMALOCAL = {
    .regs               = NULL,
    .state              = {0},
    .irq_start          = DMALOCAL_IRQ0_IRQn,
    .abort_irq_priority = RTE_DMALOCAL_ABORT_IRQ_PRI,
    .instance           = DMA_INSTANCE_LOCAL,
};
#endif

/**
 * \fn          void DMA_HandleStateInit(DMA_RESOURCES *DMA)
 * \brief       Initialize DMA handle state table
 * \param[in]   DMA  Pointer to DMA resources
 * \return      None
 */
static void DMA_HandleStateInit(DMA_RESOURCES *DMA)
{
    uint8_t count;

    for (count = 0; count < DMA_MAX_EVENTS; count++) {
        DMA->handle_state[count].in_use          = 0U;
        DMA->handle_state[count].handle_epoch    = 0U;
        DMA->handle_state[count].active          = 0U;
        DMA->handle_state[count].channel_num     = DMA_INVALID_CHANNEL_NUM;
        DMA->handle_state[count].swap_size       = 0U;
        DMA->handle_state[count].swap_size_valid = 0U;
        DMA->handle_state[count].snapshot_valid  = 0U;
        DMA->handle_state[count].channel_flags   = 0U;
        DMA->handle_state[count].snapshot_count  = 0U;
        DMA->handle_state[count].snapshot_status = ARM_DRIVER_OK;
        DMA->handle_state[count].user_mcode      = (void *) 0;
    }
}

/**
 * \fn          int32_t DMA_GetHandleEventIndex(DMA_Handle_Type handle,
 *                                              DMA_RESOURCES  *DMA,
 *                                              uint8_t        *event_index)
 * \brief       Decode and validate handle, and return event index
 * \param[in]   handle       DMA handle
 * \param[in]   DMA          Pointer to DMA resources
 * \param[out]  event_index  Pointer to decoded DMA event index
 * \return      \ref execution_status
 */
static int32_t DMA_GetHandleEventIndex(DMA_Handle_Type handle,
                                    DMA_RESOURCES *DMA, uint8_t *event_index)
{
    DMA_HANDLE_STATE *state;
    uint8_t           handle_epoch;
    uint8_t           idx;
    uint32_t          handle_epoch_raw;
    uint32_t          handle_u32;

    if (handle < 0) {
        return ARM_DMA_ERROR_HANDLE;
    }

    handle_u32   = (uint32_t) handle;
    idx          = (uint8_t) (handle_u32 & DMA_EVENT_NUM_MASK);
    handle_epoch_raw = (handle_u32 >> DMA_EVENT_NUM_BITS);

    if (handle_epoch_raw > 0xFFU) {
        return ARM_DMA_ERROR_HANDLE;
    }

    handle_epoch = (uint8_t) handle_epoch_raw;

    if ((idx >= DMA_MAX_EVENTS) || (handle_epoch == 0U)) {
        return ARM_DMA_ERROR_HANDLE;
    }

    state = &DMA->handle_state[idx];
    if ((!state->in_use) || (state->handle_epoch != handle_epoch)) {
        return ARM_DMA_ERROR_HANDLE;
    }

    *event_index = idx;
    return ARM_DRIVER_OK;
}

/**
 * \fn          void DMA_HandleStateMarkAllocate(DMA_RESOURCES *DMA,
 *                                               uint8_t        event_index)
 * \brief       Mark handle state on allocate
 * \param[in]   DMA         Pointer to DMA resources
 * \param[in]   event_index DMA event index
 * \return      None
 */
static void DMA_HandleStateMarkAllocate(DMA_RESOURCES *DMA, uint8_t event_index)
{
    DMA_HANDLE_STATE *state = &DMA->handle_state[event_index];

    state->in_use        = 1U;
    state->active        = 0U;
    state->channel_num   = DMA_INVALID_CHANNEL_NUM;
    state->snapshot_valid = 0U;
    state->snapshot_count = 0U;
    state->snapshot_status = ARM_DRIVER_OK;
    state->handle_epoch++;
    if (state->handle_epoch == 0U) {
        state->handle_epoch = 1U;
    }
}

/**
 * \fn          void DMA_HandleStateMarkDeAllocate(DMA_RESOURCES *DMA,
 *                                                 uint8_t        event_index)
 * \brief       Mark handle state on deallocate
 * \param[in]   DMA         Pointer to DMA resources
 * \param[in]   event_index DMA event index
 * \return      None
 */
static void DMA_HandleStateMarkDeAllocate(DMA_RESOURCES *DMA, uint8_t event_index)
{
    DMA_HANDLE_STATE *state = &DMA->handle_state[event_index];

    state->in_use           = 0U;
    state->active           = 0U;
    state->channel_num      = DMA_INVALID_CHANNEL_NUM;
    state->swap_size        = 0U;
    state->swap_size_valid  = 0U;
    state->snapshot_valid   = 0U;
    state->channel_flags    = 0U;
    state->snapshot_count   = 0U;
    state->snapshot_status  = ARM_DRIVER_OK;
    state->user_mcode       = (void *) 0;
    state->handle_epoch++;
    if (state->handle_epoch == 0U) {
        state->handle_epoch = 1U;
    }
}

/**
 * \fn          uint32_t DMA_CriticalSectionEnter(void)
 * \brief       Save PRIMASK and enter critical section
 * \return      Saved PRIMASK value
 */
static uint32_t DMA_CriticalSectionEnter(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

/**
 * \fn          void DMA_CriticalSectionExit(uint32_t primask)
 * \brief       Exit critical section and restore PRIMASK
 * \param[in]   primask  Saved PRIMASK value
 * \return      None
 */
static void DMA_CriticalSectionExit(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/**
 * \fn          int8_t DMA_ReserveEventSlot(dma_config_info_t *dma_cfg)
 * \brief       Reserve a free DMA event slot
 * \param[in]   dma_cfg  Pointer to DMA configuration
 * \return      Reserved event index, -1 if unavailable
 */
static int8_t DMA_ReserveEventSlot(dma_config_info_t *dma_cfg)
{
    uint8_t event_index;

    for (event_index = 0; event_index < DMA_MAX_EVENTS; event_index++) {
        if (dma_cfg->event_map[event_index] == DMA_EVENT_MAP_FREE) {
            dma_cfg->event_map[event_index] = DMA_EVENT_MAP_RESERVED;
            return (int8_t) event_index;
        }
    }

    return -1;
}

/**
 * \fn          void DMA_ReleaseEventSlot(dma_config_info_t *dma_cfg,
 *                                        uint8_t            event_index)
 * \brief       Release a DMA event slot
 * \param[in]   dma_cfg      Pointer to DMA configuration
 * \param[in]   event_index  DMA event index
 * \return      None
 */
static void DMA_ReleaseEventSlot(dma_config_info_t *dma_cfg, uint8_t event_index)
{
    dma_cfg->event_map[event_index] = DMA_EVENT_MAP_FREE;
}

/**
 * \fn          void DMA_BindEventToChannel(dma_config_info_t *dma_cfg,
 *                                          uint8_t            event_index,
 *                                          uint8_t            channel_num)
 * \brief       Bind DMA event slot to channel
 * \param[in]   dma_cfg      Pointer to DMA configuration
 * \param[in]   event_index  DMA event index
 * \param[in]   channel_num  DMA channel
 * \return      None
 */
static void DMA_BindEventToChannel(dma_config_info_t *dma_cfg,
                                    uint8_t event_index, uint8_t channel_num)
{
    dma_cfg->event_map[event_index] = channel_num;
    dma_cfg->channel_thread[channel_num].channel_info.event_index = event_index;
}

/**
 * \fn          void DMA_UnbindEventFromChannel(dma_config_info_t *dma_cfg,
 *                                              uint8_t            event_index,
 *                                              uint8_t            channel_num)
 * \brief       Unbind DMA event slot from channel
 * \param[in]   dma_cfg      Pointer to DMA configuration
 * \param[in]   event_index  DMA event index
 * \param[in]   channel_num  DMA channel
 * \return      None
 */
static void DMA_UnbindEventFromChannel(dma_config_info_t *dma_cfg,
                                    uint8_t event_index, uint8_t channel_num)
{
    if (dma_cfg->event_map[event_index] == channel_num) {
        dma_cfg->event_map[event_index] = DMA_EVENT_MAP_RESERVED;
    }

    dma_cfg->channel_thread[channel_num].channel_info.event_index = DMA_EVENT_MAP_FREE;
}

/**
  \fn          ARM_DRIVER_VERSION DMA_GetVersion(void)
  \brief       Get DMA driver version.
  \return      \ref ARM_DRIVER_VERSION
*/
static ARM_DRIVER_VERSION DMA_GetVersion(void)
{
    return DriverVersion;
}

/**
  \fn          ARM_DMA_CAPABILITIES DMA_GetCapabilities(void)
  \brief       Get DMA driver capabilities
  \return      \ref ARM_DMA_CAPABILITIES
*/
static ARM_DMA_CAPABILITIES DMA_GetCapabilities(void)
{
    return DriverCapabilities;
}

/**
  \fn          DMA_SECURE_STATE DMA_GetSecureState(uint8_t value)
  \brief       Get the Secure State from RTE
  \param[in]   value   Input value from RTE configuration
  \return      DMA_SECURE_STATE  \ref DMA_SECURE_STATE
*/
static DMA_SECURE_STATE DMA_GetSecureState(uint8_t value)
{
    DMA_SECURE_STATE sec_state;

    switch (value) {
    case 0:
        sec_state = DMA_STATE_SECURE;
        break;
    default:
        sec_state = DMA_STATE_NON_SECURE;
        break;
    }

    return sec_state;
}

/**
  \fn          void DMA_InitDescDefaults(uint8_t channel_num, DMA_RESOURCES *DMA)
  \brief       Set the descriptor defaults
  \param[in]   channel_num  DMA channel
  \param[in]   DMA  Pointer to DMA resources
  \return      None
*/
static void DMA_InitDescDefaults(uint8_t channel_num, DMA_RESOURCES *DMA)
{
    DMA_SECURE_STATE   sec_state;
    dma_config_info_t *dma_cfg = &DMA->cfg;

    sec_state                  = DMA_GetSecureState(dma_manager_is_nonsecure(DMA->regs));
    dma_set_secure_state(dma_cfg, channel_num, sec_state);

    dma_set_cache_ctrl(dma_cfg, channel_num, DMA_SRC_CACHE_CTRL, DMA_DEST_CACHE_CTRL);

    dma_set_prot_ctrl(dma_cfg, channel_num, DMA_SRC_PROT_CTRL, DMA_DEST_PROT_CTRL);

    dma_set_endian_swap_size(dma_cfg, channel_num, DMA_SWAP_NONE);
}

/**
 * \fn          uint32_t DMA_GetTransferredCount(DMA_RESOURCES *DMA,
 *                                               uint8_t         channel_num,
 *                                               dma_desc_info_t *desc)
 * \brief       Get transferred byte count for an active DMA channel
 * \param[in]   DMA         Pointer to DMA resources
 * \param[in]   channel_num DMA channel
 * \param[in]   desc        Pointer to DMA descriptor information
 * \return      Number of bytes transferred
 */
static uint32_t DMA_GetTransferredCount(DMA_RESOURCES *DMA,
                                    uint8_t channel_num, dma_desc_info_t *desc)
{
    uint32_t curr_addr = 0U;

    if ((desc->direction == DMA_TRANSFER_MEM_TO_DEV) ||
        (desc->direction == DMA_TRANSFER_MEM_TO_MEM)) {
        curr_addr = dma_get_channel_src_addr(DMA->regs, channel_num);
        return (curr_addr - desc->src_addr);
    }

    if (desc->direction == DMA_TRANSFER_DEV_TO_MEM) {
        curr_addr = dma_get_channel_dest_addr(DMA->regs, channel_num);
        return (curr_addr - desc->dst_addr);
    }

    return 0U;
}

/**
  \fn          int32_t DMA_GetEndianSwapSize(ARM_DMA_ESS_Type swap_size,
                                             uint8_t *ess)
  \brief       Get the endian swap size value
  \param[in]   swap_size  User provided swap size
  \param[out]  Endian Swap size value
  \return      /ref execution_status
*/
static int32_t DMA_GetEndianSwapSize(ARM_DMA_ESS_Type swap_size, uint8_t *ess)
{
    uint8_t val = 0;

    switch (swap_size) {
    case ESS_SWAP_NONE:
        val = 0;
        break;
    case ESS_SWAP_16BIT:
        val = 1;
        break;
    case ESS_SWAP_32BIT:
        val = 2;
        break;
    case ESS_SWAP_64BIT:
        val = 3;
        break;
    default:
        return ARM_DRIVER_ERROR_PARAMETER;
    }

    *ess = val;

    return ARM_DRIVER_OK;
}

/**
  \fn          int32_t DMA_CopyDesc(uint8_t         channel_num,
                                    ARM_DMA_PARAMS *params,
                                    DMA_RESOURCES  *DMA)
  \brief       Copy the descriptor information
  \param[in]   channel_num  DMA channel
  \param[in]   params  Descriptor information
  \param[in]   DMA  Pointer to DMA resources
  \return      \ref execution_status
*/
static int32_t DMA_CopyDesc(uint8_t channel_num, ARM_DMA_PARAMS *params, DMA_RESOURCES *DMA)
{
    dma_config_info_t *dma_cfg = &DMA->cfg;
    dma_desc_info_t    dma_desc;

    if (((1 << params->burst_size) > DMA_MAX_BURST_SIZE) ||
        (params->burst_len > DMA_MAX_BURST_LEN) || (!params->burst_len) || (!params->cb_event) ||
        (!params->num_bytes)) {
        return ARM_DRIVER_ERROR_PARAMETER;
    }

    if (params->dir == ARM_DMA_MEM_TO_MEM) {
        dma_desc.direction = DMA_TRANSFER_MEM_TO_MEM;
    } else if (params->dir == ARM_DMA_MEM_TO_DEV) {
        dma_desc.direction = DMA_TRANSFER_MEM_TO_DEV;
    } else if (params->dir == ARM_DMA_DEV_TO_MEM) {
        dma_desc.direction = DMA_TRANSFER_DEV_TO_MEM;
    } else {
        return ARM_DRIVER_ERROR_PARAMETER;
    }

    if ((dma_desc.direction == DMA_TRANSFER_DEV_TO_MEM) ||
        (dma_desc.direction == DMA_TRANSFER_MEM_TO_DEV)) {
        if (params->peri_reqno >= DMA_MAX_PERIPH_REQ) {
            return ARM_DRIVER_ERROR_PARAMETER;
        }
    }

    dma_desc.periph_num = (uint8_t) params->peri_reqno;
    dma_desc.dst_addr   = LocalToGlobal(params->dst_addr);
    dma_desc.src_addr   = LocalToGlobal(params->src_addr);
    dma_desc.dst_blen   = params->burst_len;
    dma_desc.src_blen   = params->burst_len;
    dma_desc.total_len  = params->num_bytes;

    dma_desc.dst_bsize  = params->burst_size;

    if (params->dir == ARM_DMA_MEM_TO_MEM) {
        while ((dma_desc.dst_addr | dma_desc.src_addr | dma_desc.total_len) &
               ((1 << dma_desc.dst_bsize) - 1))
        {
            dma_desc.dst_bsize = dma_desc.dst_bsize - 1;
        }
    } else {
        if ((dma_desc.dst_addr | dma_desc.src_addr | dma_desc.total_len) &
            ((1 << dma_desc.dst_bsize) - 1))
        {
            return ARM_DMA_ERROR_UNALIGNED;
        }
    }

    dma_desc.src_bsize = dma_desc.dst_bsize;

    dma_copy_desc_info(dma_cfg, channel_num, &dma_desc);

    return ARM_DRIVER_OK;
}

/**
  \fn          void DMA_InvalidateDCache(dma_desc_info_t *desc_info)
  \brief       Invalidate the Dcache based on direction
  \param[in]   desc_info  DMA descriptor info
  \return      None
*/
__STATIC_INLINE void DMA_InvalidateDCache(dma_desc_info_t *desc_info)
{
    if ((desc_info->direction == DMA_TRANSFER_MEM_TO_MEM) ||
        (desc_info->direction == DMA_TRANSFER_DEV_TO_MEM))
    {
        RTSS_InvalidateDCache_by_Addr(GlobalToLocal(desc_info->dst_addr),
                                      (int32_t) desc_info->total_len);
    }
}

/**
  \fn          int32_t DMA_CleanDCache(dma_desc_info_t *desc_info)
  \brief       Clean the Dcache based on direction
  \param[in]   desc_info  DMA descriptor info
  \return      None
*/
__STATIC_INLINE void DMA_CleanDCache(dma_desc_info_t *desc_info)
{
    if ((desc_info->direction == DMA_TRANSFER_MEM_TO_MEM) ||
        (desc_info->direction == DMA_TRANSFER_MEM_TO_DEV))
    {
        RTSS_CleanDCache_by_Addr(GlobalToLocal(desc_info->src_addr),
                                 (int32_t) desc_info->total_len);
    }
}

/**
  \fn          int32_t DMA_DeAllocate(DMA_Handle_Type *handle,
                                      DMA_RESOURCES   *DMA)
  \brief       DeAllocate DMA handle
  \param[in]   handle  Pointer to DMA handle
  \param[in]   DMA  Pointer to DMA resources
  \return      \ref execution_status
*/
__STATIC_INLINE int32_t DMA_DeAllocate(DMA_Handle_Type *handle, DMA_RESOURCES *DMA)
{
    dma_config_info_t *dma_cfg = &DMA->cfg;
    DMA_HANDLE_STATE  *state;
    uint32_t           primask;
    uint8_t            event_index;
    int32_t            ret;

    if (!DMA->state.powered) {
        return ARM_DRIVER_ERROR;
    }

    if (!handle) {
        return ARM_DRIVER_ERROR_PARAMETER;
    }

    primask = DMA_CriticalSectionEnter();

    ret = DMA_GetHandleEventIndex(*handle, DMA, &event_index);
    if (ret) {
        DMA_CriticalSectionExit(primask);
        return ret;
    }
    state = &DMA->handle_state[event_index];

    if (state->active) {
        DMA_CriticalSectionExit(primask);
        return ARM_DRIVER_ERROR_BUSY;
    }

    NVIC_DisableIRQ((IRQn_Type) (DMA->irq_start + event_index));

    DMA->cb_event[event_index] = (void *) 0;

    DMA_ReleaseEventSlot(dma_cfg, event_index);
    DMA_HandleStateMarkDeAllocate(DMA, event_index);

    *handle = -1;
    DMA_CriticalSectionExit(primask);

    return ARM_DRIVER_OK;
}

/**
  \fn          int32_t DMA_GetStatus(DMA_Handle_Type *handle,
                                     uint32_t        *count,
                                     DMA_RESOURCES   *DMA)
  \brief       Status of a DMA handle
  \param[in]   handle  Pointer to DMA handle
  \param[in]   count  Pointer to number of bytes
  \param[in]   DMA  Pointer to DMA resources
  \return      \ref execution_status
*/
static int32_t DMA_GetStatus(DMA_Handle_Type *handle, uint32_t *count, DMA_RESOURCES *DMA)
{
    dma_config_info_t *dma_cfg = &DMA->cfg;
    DMA_HANDLE_STATE  *state;
    dma_desc_info_t   *desc;
    uint32_t           primask;
    uint8_t            event_index;
    uint8_t            channel_num;
    DMA_THREAD_STATUS  thread_status;
    int32_t            ret;

    if (!DMA->state.powered) {
        return ARM_DRIVER_ERROR;
    }

    if (!handle || !count) {
        return ARM_DRIVER_ERROR_PARAMETER;
    }

    primask = DMA_CriticalSectionEnter();

    ret = DMA_GetHandleEventIndex(*handle, DMA, &event_index);
    if (ret) {
        DMA_CriticalSectionExit(primask);
        return ret;
    }

    state = &DMA->handle_state[event_index];
    if (!state->active) {
        *count = state->snapshot_count;
        ret    = state->snapshot_valid ? state->snapshot_status : ARM_DRIVER_OK;
        DMA_CriticalSectionExit(primask);
        return ret;
    }

    channel_num = state->channel_num;

    desc        = dma_get_desc_info(dma_cfg, channel_num);
    *count      = DMA_GetTransferredCount(DMA, channel_num, desc);

    thread_status = dma_get_channel_status(DMA->regs, channel_num);
    if ((thread_status == DMA_THREAD_STATUS_FAULTING_COMPLETING) ||
        (thread_status == DMA_THREAD_STATUS_FAULTING))
    {
        state->snapshot_count  = *count;
        state->snapshot_status = ARM_DMA_ERROR_FAULT;
        state->snapshot_valid  = 1U;
        DMA_CriticalSectionExit(primask);
        return ARM_DMA_ERROR_FAULT;
    }

    state->snapshot_count  = *count;
    state->snapshot_status = ARM_DRIVER_OK;
    state->snapshot_valid  = 1U;

    DMA_CriticalSectionExit(primask);
    return ARM_DRIVER_OK;
}

/**
  \fn          int32_t DMA_Stop(DMA_Handle_Type *handle, DMA_RESOURCES *DMA)
  \brief       Stop a DMA channel
  \param[in]   handle  Pointer to DMA handle
  \param[in]   DMA  Pointer to DMA resources
  \return      \ref execution_status
*/
static int32_t DMA_Stop(DMA_Handle_Type *handle, DMA_RESOURCES *DMA)
{
    dma_config_info_t *dma_cfg = &DMA->cfg;
    DMA_HANDLE_STATE  *state;
    dma_dbginst0_t     dma_dbginst0;
    dma_desc_info_t   *desc_info;
    uint8_t            kill_opcode_buf = {0};
    uint8_t            event_index;
    uint8_t            channel_num;
    DMA_THREAD_STATUS  thread_status;
    uint32_t           primask;
    uint32_t           transferred_count;
    int32_t            ret;
    dma_opcode_buf kill_opcode = {.buf = &kill_opcode_buf, .buf_size = DMA_OP_1BYTE_LEN, .off = 0};

    if (!DMA->state.powered) {
        return ARM_DRIVER_ERROR;
    }

    if (!handle) {
        return ARM_DRIVER_ERROR_PARAMETER;
    }

    primask = DMA_CriticalSectionEnter();

    ret = DMA_GetHandleEventIndex(*handle, DMA, &event_index);
    if (ret) {
        DMA_CriticalSectionExit(primask);
        return ret;
    }

    state = &DMA->handle_state[event_index];
    if (!state->active) {
        DMA_CriticalSectionExit(primask);
        return ARM_DRIVER_OK;
    }

    channel_num = state->channel_num;

    thread_status = dma_get_channel_status(DMA->regs, channel_num);
    if (thread_status == DMA_THREAD_STATUS_STOPPED) {
        desc_info = dma_get_desc_info(dma_cfg, channel_num);
        transferred_count = DMA_GetTransferredCount(DMA, channel_num, desc_info);
        dma_disable_interrupt(DMA->regs, event_index);
        dma_clear_interrupt(DMA->regs, event_index);
        NVIC_DisableIRQ((IRQn_Type) (DMA->irq_start + event_index));
        DMA_UnbindEventFromChannel(dma_cfg, event_index, channel_num);
        dma_release_channel(dma_cfg, channel_num);
        state->active          = 0U;
        state->channel_num     = DMA_INVALID_CHANNEL_NUM;
        state->snapshot_valid  = 1U;
        state->snapshot_count  = transferred_count;
        state->snapshot_status = ARM_DRIVER_OK;
        DMA_CriticalSectionExit(primask);
        return ARM_DRIVER_OK;
    }

    if (dma_debug_is_busy(DMA->regs)) {
        DMA_CriticalSectionExit(primask);
        return ARM_DRIVER_ERROR_BUSY;
    }

    dma_construct_kill(&kill_opcode);

    dma_dbginst0.dbginst0             = 0;
    dma_dbginst0.dbginst0_b.ins_byte0 = kill_opcode_buf;
    dma_dbginst0.dbginst0_b.chn_num   = channel_num;
    dma_dbginst0.dbginst0_b.dbg_thrd  = true;

    dma_execute(DMA->regs, dma_dbginst0.dbginst0, 0);

    /* Wait for the Channel to be in the STOP state */
    while (1) {
        thread_status = dma_get_channel_status(DMA->regs, channel_num);
        if (thread_status == DMA_THREAD_STATUS_STOPPED) {
            break;
        }
    }

    dma_disable_interrupt(DMA->regs, event_index);
    dma_clear_interrupt(DMA->regs, event_index);

    NVIC_DisableIRQ((IRQn_Type) (DMA->irq_start + event_index));

    /* Invalidate the data from cache */
    desc_info = dma_get_desc_info(dma_cfg, channel_num);
    DMA_InvalidateDCache(desc_info);
    transferred_count = DMA_GetTransferredCount(DMA, channel_num, desc_info);

    DMA_UnbindEventFromChannel(dma_cfg, event_index, channel_num);
    dma_release_channel(dma_cfg, channel_num);
    state->active          = 0U;
    state->channel_num     = DMA_INVALID_CHANNEL_NUM;
    state->snapshot_valid  = 1U;
    state->snapshot_count  = transferred_count;
    state->snapshot_status = ARM_DRIVER_OK;

    DMA_CriticalSectionExit(primask);

    return ARM_DRIVER_OK;
}

/**
 * \fn          int8_t DMA_AllocateStoppedChannel(DMA_RESOURCES *DMA)
 * \brief       Allocate first channel whose thread state is STOPPED
 * \param[in]   DMA  Pointer to DMA resources
 * \return      int8_t selected channel number or -1 if unavailable
 */
static int8_t DMA_AllocateStoppedChannel(DMA_RESOURCES *DMA)
{
    dma_config_info_t *dma_cfg = &DMA->cfg;
    uint8_t            skipped_channels[DMA_MAX_CHANNELS];
    uint8_t            skipped_count = 0U;
    uint8_t            alloc_count;
    uint8_t            channel_num;
    int8_t             ch_ret = -1;

    for (alloc_count = 0U; alloc_count < DMA_MAX_CHANNELS; alloc_count++) {
        ch_ret = dma_allocate_channel(dma_cfg);
        if (ch_ret < 0) {
            break;
        }

        channel_num = (uint8_t) ch_ret;
        if (dma_get_channel_status(DMA->regs, channel_num) == DMA_THREAD_STATUS_STOPPED) {
            break;
        }

        skipped_channels[skipped_count] = channel_num;
        skipped_count++;
        ch_ret = -1;
    }

    while (skipped_count > 0U) {
        skipped_count--;
        dma_release_channel(dma_cfg, skipped_channels[skipped_count]);
    }

    return ch_ret;
}

/**
  \fn          int32_t DMA_Start(DMA_Handle_Type *handle,
                                 ARM_DMA_PARAMS  *params,
                                 DMA_RESOURCES   *DMA)
  \brief       Start a DMA channel
  \param[in]   handle  Pointer to DMA handle
  \param[in]   params  Pointer to DMA desc parameters
  \param[in]   DMA  Pointer to DMA resources
  \return      \ref execution_status
*/
static int32_t DMA_Start(DMA_Handle_Type *handle, ARM_DMA_PARAMS *params, DMA_RESOURCES *DMA)
{
    dma_config_info_t *dma_cfg = &DMA->cfg;
    DMA_HANDLE_STATE  *state;
    dma_dbginst0_t     dma_dbginst0;
    dma_dbginst1_t     dma_dbginst1;
    dma_desc_info_t    desc_info;
    dma_desc_info_t   *channel_desc_info;
    uint8_t            go_opcode_buf[DMA_OP_6BYTE_LEN] = {0};
    uint8_t           *opcode_buf;
    uint32_t           primask;
    uint8_t            event_index;
    uint8_t            channel_num;
    int32_t            ret       = 0;
    int8_t             ch_ret;
    dma_opcode_buf     go_opcode = {.buf = go_opcode_buf, .buf_size = DMA_OP_6BYTE_LEN, .off = 0};

    if (!DMA->state.powered) {
        return ARM_DRIVER_ERROR;
    }

    if (!handle || !params) {
        return ARM_DRIVER_ERROR_PARAMETER;
    }

    primask = DMA_CriticalSectionEnter();

    ret = DMA_GetHandleEventIndex(*handle, DMA, &event_index);
    if (ret) {
        DMA_CriticalSectionExit(primask);
        return ret;
    }

    state = &DMA->handle_state[event_index];
    if (state->active) {
        DMA_CriticalSectionExit(primask);
        return ARM_DRIVER_ERROR_BUSY;
    }

    ch_ret = DMA_AllocateStoppedChannel(DMA);
    if (ch_ret < 0) {
        DMA_CriticalSectionExit(primask);
        return ARM_DRIVER_ERROR_BUSY;
    }
    channel_num = (uint8_t) ch_ret;

    DMA_BindEventToChannel(dma_cfg, event_index, channel_num);
    DMA_InitDescDefaults(channel_num, DMA);

    if (state->channel_flags & DMA_CHANNEL_FLAG_USE_USER_MCODE) {
        dma_assign_user_opcode(dma_cfg, channel_num, state->user_mcode);
    }
    if (state->channel_flags & DMA_CHANNEL_FLAG_I2S_MONO_MODE) {
        dma_set_i2s_mono_mode(dma_cfg, channel_num);
    }
    if (state->channel_flags & DMA_CHANNEL_FLAG_CRC_MODE) {
        dma_set_crc_mode(dma_cfg, channel_num);
    }
    if (state->swap_size_valid) {
        dma_set_swap_size(dma_cfg, channel_num, state->swap_size);
    }
    state->active      = 1U;
    state->channel_num = channel_num;

    if (dma_debug_is_busy(DMA->regs)) {
        DMA_UnbindEventFromChannel(dma_cfg, event_index, channel_num);
        dma_release_channel(dma_cfg, channel_num);
        state->active      = 0U;
        state->channel_num = DMA_INVALID_CHANNEL_NUM;
        DMA_CriticalSectionExit(primask);
        return ARM_DRIVER_ERROR_BUSY;
    }

    memset((void *) &desc_info, 0, sizeof(desc_info));

    /* Check for user provided microcode */
    if (dma_get_channel_flags(dma_cfg, channel_num) & DMA_CHANNEL_FLAG_USE_USER_MCODE) {
        opcode_buf = dma_get_opcode_buf(dma_cfg, channel_num);

        if (params->dir == ARM_DMA_MEM_TO_MEM) {
            desc_info.direction = DMA_TRANSFER_MEM_TO_MEM;
        } else if (params->dir == ARM_DMA_MEM_TO_DEV) {
            desc_info.direction = DMA_TRANSFER_MEM_TO_DEV;
        } else if (params->dir == ARM_DMA_DEV_TO_MEM) {
            desc_info.direction = DMA_TRANSFER_DEV_TO_MEM;
        } else {
            DMA_UnbindEventFromChannel(dma_cfg, event_index, channel_num);
            dma_release_channel(dma_cfg, channel_num);
            state->active      = 0U;
            state->channel_num = DMA_INVALID_CHANNEL_NUM;
            DMA_CriticalSectionExit(primask);
            return ARM_DRIVER_ERROR_PARAMETER;
        }

        if ((desc_info.direction == DMA_TRANSFER_DEV_TO_MEM) ||
            (desc_info.direction == DMA_TRANSFER_MEM_TO_DEV))
        {
            if (params->peri_reqno >= DMA_MAX_PERIPH_REQ) {
                DMA_UnbindEventFromChannel(dma_cfg, event_index, channel_num);
                dma_release_channel(dma_cfg, channel_num);
                state->active      = 0U;
                state->channel_num = DMA_INVALID_CHANNEL_NUM;
                DMA_CriticalSectionExit(primask);
                return ARM_DRIVER_ERROR_PARAMETER;
            }
        }

        desc_info.src_addr   = LocalToGlobal(params->src_addr);
        desc_info.dst_addr   = LocalToGlobal(params->dst_addr);
        desc_info.total_len  = params->num_bytes;
        desc_info.periph_num = (uint8_t) params->peri_reqno;

        dma_copy_desc_info(dma_cfg, channel_num, &desc_info);
    } else {
        ret = DMA_CopyDesc(channel_num, params, DMA);
        if (ret < 0) {
            DMA_UnbindEventFromChannel(dma_cfg, event_index, channel_num);
            dma_release_channel(dma_cfg, channel_num);
            state->active      = 0U;
            state->channel_num = DMA_INVALID_CHANNEL_NUM;
            DMA_CriticalSectionExit(primask);
            return ret;
        }

        ret = dma_generate_opcode(dma_cfg, channel_num);
        if (!ret) {
            DMA_UnbindEventFromChannel(dma_cfg, event_index, channel_num);
            dma_release_channel(dma_cfg, channel_num);
            state->active      = 0U;
            state->channel_num = DMA_INVALID_CHANNEL_NUM;
            DMA_CriticalSectionExit(primask);
            return ARM_DMA_ERROR_BUFFER;
        }

        /* Flush the Cache now */
        opcode_buf = dma_get_opcode_buf(dma_cfg, channel_num);
        RTSS_CleanDCache_by_Addr(opcode_buf, DMA_MICROCODE_SIZE);
    }

    /* Assign the callback against the allocated event_index */
    DMA->cb_event[event_index] = params->cb_event;
    state->snapshot_valid      = 0U;

    channel_desc_info          = dma_get_desc_info(dma_cfg, channel_num);
    /* Src: Clean the data from the cache */
    DMA_CleanDCache(channel_desc_info);

    /* Dst: Invalidate the data from cache */
    DMA_InvalidateDCache(channel_desc_info);

    dma_construct_go(channel_desc_info->sec_state,
                     channel_num,
                     LocalToGlobal(opcode_buf),
                     &go_opcode);

    dma_clear_interrupt(DMA->regs, event_index);
    dma_enable_interrupt(DMA->regs, event_index);

    /* Disable it first */
    NVIC_DisableIRQ((IRQn_Type) (DMA->irq_start + event_index));
    /* Clear Any Pending IRQ */
    NVIC_ClearPendingIRQ((IRQn_Type) (DMA->irq_start + event_index));
    /* Set the priority of this particular IRQ */
    NVIC_SetPriority((IRQn_Type) (DMA->irq_start + event_index), params->irq_priority);
    /* Enable the IRQ */
    NVIC_EnableIRQ((IRQn_Type) (DMA->irq_start + event_index));

    dma_dbginst0.dbginst0             = 0;
    dma_dbginst0.dbginst0_b.ins_byte0 = go_opcode_buf[0];
    dma_dbginst0.dbginst0_b.ins_byte1 = go_opcode_buf[1];
    dma_dbginst0.dbginst0_b.chn_num   = channel_num;
    dma_dbginst0.dbginst0_b.dbg_thrd  = DMA_THREAD_MANAGER;

    dma_dbginst1.dbginst1_b.ins_byte2 = go_opcode_buf[2];
    dma_dbginst1.dbginst1_b.ins_byte3 = go_opcode_buf[3];
    dma_dbginst1.dbginst1_b.ins_byte4 = go_opcode_buf[4];
    dma_dbginst1.dbginst1_b.ins_byte5 = go_opcode_buf[5];

    dma_execute(DMA->regs, dma_dbginst0.dbginst0, dma_dbginst1.dbginst1);

    DMA_CriticalSectionExit(primask);

    return ARM_DRIVER_OK;
}

/**
  \fn          int32_t DMA_Control(DMA_Handle_Type *handle,
                                   uint32_t         control,
                                   uint32_t         arg,
                                   DMA_RESOURCES   *DMA)
  \brief       Control DMA Interface.
  \param[in]   handle  Pointer to DMA handle
  \param[in]   control Operation
  \param[in]   arg     Argument (optional)
  \param[in]   DMA     Pointer to DMA resources
  \return      \ref execution_status and driver specific \ref dma exec status
*/
static int32_t DMA_Control(DMA_Handle_Type *handle, uint32_t control, uint32_t arg,
                           DMA_RESOURCES *DMA)
{
    dma_config_info_t *dma_cfg = &DMA->cfg;
    DMA_HANDLE_STATE  *state;
    uint32_t           primask;
    uint8_t            event_index;
    uint8_t            channel_num;
    int32_t            ret = ARM_DRIVER_OK;
    uint8_t            ess = 0;

    /* Verify whether the driver is initialized */
    if (!DMA->state.initialized) {
        return ARM_DRIVER_ERROR;
    }

    if (!handle) {
        return ARM_DRIVER_ERROR_PARAMETER;
    }

    primask = DMA_CriticalSectionEnter();

    ret = DMA_GetHandleEventIndex(*handle, DMA, &event_index);
    if (ret) {
        DMA_CriticalSectionExit(primask);
        return ret;
    }

    state      = &DMA->handle_state[event_index];
    channel_num = state->channel_num;

    /* Handle Control Codes */
    switch (control & ARM_DMA_CONTROL_Msk) {
    case ARM_DMA_USER_PROVIDED_MCODE:
        if (!arg) {
            DMA_CriticalSectionExit(primask);
            return ARM_DRIVER_ERROR_PARAMETER;
        }
        state->channel_flags = state->channel_flags | DMA_CHANNEL_FLAG_USE_USER_MCODE;
        state->user_mcode    = (void *) arg;
        if (state->active) {
            dma_assign_user_opcode(dma_cfg, channel_num, (void *) arg);
        }
        break;
    case ARM_DMA_I2S_MONO_MODE:
        state->channel_flags = state->channel_flags | DMA_CHANNEL_FLAG_I2S_MONO_MODE;
        if (state->active) {
            dma_set_i2s_mono_mode(dma_cfg, channel_num);
        }
        break;
    case ARM_DMA_CRC_MODE:
        state->channel_flags = state->channel_flags | DMA_CHANNEL_FLAG_CRC_MODE;
        if (state->active) {
            dma_set_crc_mode(dma_cfg, channel_num);
        }
        break;
    case ARM_DMA_ENDIAN_SWAP_SIZE:
        ret = DMA_GetEndianSwapSize(arg, &ess);
        if (ret) {
            DMA_CriticalSectionExit(primask);
            return ret;
        }

        state->swap_size_valid = 1U;
        state->swap_size       = ess;
        if (state->active) {
            dma_set_swap_size(dma_cfg, channel_num, ess);
        }
        break;
    default:
        DMA_CriticalSectionExit(primask);
        return ARM_DRIVER_ERROR_UNSUPPORTED;
    }

    DMA_CriticalSectionExit(primask);
    return ARM_DRIVER_OK;
}

/**
  \fn          int32_t DMA_Allocate(DMA_Handle_Type *handle, DMA_RESOURCES *DMA)
  \brief       Allocate DMA handle for transfer operation
  \param[in]   handle  Pointer to DMA handle
  \param[in]   DMA  Pointer to DMA resources
  \return      \ref execution_status
*/
static int32_t DMA_Allocate(DMA_Handle_Type *handle, DMA_RESOURCES *DMA)
{
    dma_config_info_t *dma_cfg = &DMA->cfg;
    uint32_t           primask;
    int8_t             event;

    if (!DMA->state.powered) {
        return ARM_DRIVER_ERROR;
    }

    if (!handle) {
        return ARM_DRIVER_ERROR_PARAMETER;
    }

    primask = DMA_CriticalSectionEnter();

    event = DMA_ReserveEventSlot(dma_cfg);
    if (event < 0) {
        DMA_CriticalSectionExit(primask);
        return ARM_DMA_ERROR_EVENT;
    }

    DMA_HandleStateMarkAllocate(DMA, (uint8_t) event);
    *handle = ((DMA_Handle_Type)DMA->handle_state[(uint8_t) event].handle_epoch
               << DMA_EVENT_NUM_BITS) |
              (DMA_Handle_Type) ((uint8_t) event);

    DMA_CriticalSectionExit(primask);

    return ARM_DRIVER_OK;
}

/**
  \fn          int32_t DMA_Initialize(DMA_RESOURCES *DMA)
  \brief       Initialize DMA Interface.
  \param[in]   DMA       Pointer to DMA resources
  \return      \ref execution_status
*/
static int32_t DMA_Initialize(DMA_RESOURCES *DMA)
{
    dma_config_info_t *dma_cfg = &DMA->cfg;
    uint32_t           primask;
    uint8_t            count;

    if (DMA->state.initialized) {
        return ARM_DRIVER_OK;
    }

    primask = DMA_CriticalSectionEnter();

    for (count = 0; count < DMA_MAX_EVENTS; count++) {
        DMA->cb_event[count] = (void *) 0;
    }
    DMA_HandleStateInit(DMA);

    dma_reset_all_events(dma_cfg);
    dma_reset_all_channels(dma_cfg);

    DMA->state.initialized = 1;

    DMA_CriticalSectionExit(primask);

    return ARM_DRIVER_OK;
}

/**
  \fn          int32_t DMA_Uninitialize(DMA_RESOURCES *DMA)
  \brief       De-initialize DMA Interface.
  \param[in]   DMA       Pointer to DMA resources
  \return      \ref execution_status
*/
static int32_t DMA_Uninitialize(DMA_RESOURCES *DMA)
{
    uint32_t primask;
    /*
     * Note: All the consumers who used DMA has to call Uninitialize
     * for the DMA to release all its resources.
     *
     */

    primask = DMA_CriticalSectionEnter();

    if (!DMA->state.powered) {
        DMA->state.initialized = 0;
    }

    DMA_CriticalSectionExit(primask);

    return ARM_DRIVER_OK;
}

/**
  \fn          int32_t DMA_PowerControl(ARM_POWER_STATE state, DMA_RESOURCES *DMA)
  \brief       Control DMA Interface Power.
  \param[in]   state  Power state
  \param[in]   DMA    Pointer to DMA resources
  \return      \ref execution_status
*/
static int32_t DMA_PowerControl(ARM_POWER_STATE state, DMA_RESOURCES *DMA)
{
    uint32_t primask;

    if (!DMA->state.initialized) {
        return ARM_DRIVER_ERROR;
    }

    switch (state) {
    case ARM_POWER_OFF:
        primask = DMA_CriticalSectionEnter();

        if (!DMA->state.powered) {
            DMA_CriticalSectionExit(primask);
            return ARM_DRIVER_OK;
        }

        /* Decrement the consumer count */
        DMA->consumer_cnt--;
        if (DMA->consumer_cnt) {
            DMA_CriticalSectionExit(primask);
            return ARM_DRIVER_OK;
        }

        NVIC_DisableIRQ((IRQn_Type) (DMA->irq_start + DMA_IRQ_ABORT_OFFSET));

        switch (DMA->instance) {
#if (RTE_DMA0)
        case DMA_INSTANCE_0:
            evtrtr0_disable_dma_req();
            dma0_disable_periph_clk();

            DMA->state.powered = 0;

            break;
#endif
#if (RTE_DMALOCAL)
        case DMA_INSTANCE_LOCAL:
            evtrtrlocal_disable_dma_req();
            dmalocal_disable_periph_clk();

            DMA->state.powered = 0;

            break;
#endif
        default:
            break;
        }

        DMA_CriticalSectionExit(primask);

        break;
    case ARM_POWER_FULL:
        primask = DMA_CriticalSectionEnter();

        /* Increment the consumer count */
        DMA->consumer_cnt++;

        if (DMA->state.powered) {
            DMA_CriticalSectionExit(primask);
            return ARM_DRIVER_OK;
        }

        switch (DMA->instance) {
#if (RTE_DMA0)
        case DMA_INSTANCE_0:
            dma0_set_glitch_filter(DMA0_GLITCH_FILTER);

#if RTE_LPPDM_SELECT_DMA0
            lppdm_select_dma0();
#endif

#if RTE_LPI2S_SELECT_DMA0
            lpi2s_select_dma0();
#endif
#if RTE_LPSPI_SELECT_DMA0
            lpspi_select_dma0(RTE_LPSPI_SELECT_DMA0_GROUP);
#endif
#if RTE_LPUART_SELECT_DMA0
            lpuart_select_dma0();
#endif

#if RTE_LPI3C_SELECT_DMA0
            lpi3c_select_dma0();
#endif

#if RTE_LPI2C1_SELECT_DMA0
            lpi2c1_select_dma0();
#endif
            dma0_enable_periph_clk();
            evtrtr0_enable_dma_req();

            if (DMA->ns_iface) {
                dma0_set_boot_manager_nonsecure();
            } else {
                dma0_set_boot_manager_secure();
            }

            dma0_set_boot_irq_ns_mask(RTE_DMA0_BOOT_IRQ_NS_STATE);
            dma0_set_boot_periph_ns_mask(RTE_DMA0_BOOT_PERIPH_NS_STATE);

            dma0_reset();

            DMA->state.powered = 1;

            break;
#endif
#if (RTE_DMALOCAL)
        case DMA_INSTANCE_LOCAL:
#if SOC_FEAT_HAS_FLT_ENA_IN_DMA_SEL_REG
            dmalocal_set_glitch_filter(DMALOCAL_GLITCH_FILTER);
#endif
#if SOC_FEAT_DMA2_HAS_FLT_ENA0_REG
            dma2_set_glitch_filter0(DMA2_GLITCH_FILTER0);
#endif
#if SOC_FEAT_DMA2_HAS_FLT_ENA1_REG
            dma2_set_glitch_filter1(DMA2_GLITCH_FILTER1);
#endif
#if RTE_LPSPI_SELECT_DMA2_GROUP
            lpspi_select_dma2_group(RTE_LPSPI_SELECT_DMA2_GROUP);
#endif
            dmalocal_enable_periph_clk();
            evtrtrlocal_enable_dma_req();

            if (DMA->ns_iface) {
                dmalocal_set_boot_manager_nonsecure();
            } else {
                dmalocal_set_boot_manager_secure();
            }

            dmalocal_set_boot_irq_ns_mask(RTE_DMALOCAL_BOOT_IRQ_NS_STATE);
            dmalocal_set_boot_periph_ns_mask(RTE_DMALOCAL_BOOT_PERIPH_NS_STATE);

            dmalocal_reset();

            DMA->state.powered = 1;

            break;
#endif
        default:
            break;
        }

        /* Clear Any Pending IRQ */
        NVIC_ClearPendingIRQ((IRQn_Type) (DMA->irq_start + DMA_IRQ_ABORT_OFFSET));
        /* Set the priority of this particular IRQ */
        NVIC_SetPriority((IRQn_Type) (DMA->irq_start + DMA_IRQ_ABORT_OFFSET),
                         DMA->abort_irq_priority);
        /* Enable the Abort IRQ */
        NVIC_EnableIRQ((IRQn_Type) (DMA->irq_start + DMA_IRQ_ABORT_OFFSET));

        DMA_CriticalSectionExit(primask);

        break;

    case ARM_POWER_LOW:
    default:
        return ARM_DRIVER_ERROR_UNSUPPORTED;
    }
    return ARM_DRIVER_OK;
}

/**
 * \fn          void DMA_KillChannelIfRunning(DMA_RESOURCES *DMA, uint8_t channel_num)
 * \brief       Kill the channel thread when it is not already stopped
 * \param[in]   DMA  Pointer to DMA resources
 * \param[in]   channel_num  DMA channel index
 * \return      None
 */
static void DMA_KillChannelIfRunning(DMA_RESOURCES *DMA, uint8_t channel_num)
{
    dma_dbginst0_t    dma_dbginst0;
    uint8_t           kill_opcode_buf = {0};
    DMA_THREAD_STATUS thread_status;
    uint32_t          primask;
    dma_opcode_buf kill_opcode = {.buf = &kill_opcode_buf, .buf_size = DMA_OP_1BYTE_LEN, .off = 0};

    primask = DMA_CriticalSectionEnter();

    thread_status = dma_get_channel_status(DMA->regs, channel_num);
    if (thread_status == DMA_THREAD_STATUS_STOPPED) {
        DMA_CriticalSectionExit(primask);
        return;
    }

    if (dma_debug_is_busy(DMA->regs)) {
        DMA_CriticalSectionExit(primask);
        return;
    }

    dma_construct_kill(&kill_opcode);

    dma_dbginst0.dbginst0             = 0;
    dma_dbginst0.dbginst0_b.ins_byte0 = kill_opcode_buf;
    dma_dbginst0.dbginst0_b.chn_num   = channel_num;
    dma_dbginst0.dbginst0_b.dbg_thrd  = true;

    dma_execute(DMA->regs, dma_dbginst0.dbginst0, 0);

    while (1) {
        thread_status = dma_get_channel_status(DMA->regs, channel_num);
        if (thread_status == DMA_THREAD_STATUS_STOPPED) {
            break;
        }
    }

    DMA_CriticalSectionExit(primask);
}

/**
  \fn          void DMA_IRQHandler(void)
  \brief       common DMA IRQ handler
  \param[in]   event_idx  Event index
  \param[in]   DMA  DMA resource
  \return      None
*/
static void DMA_IRQHandler(uint8_t event_idx, DMA_RESOURCES *DMA)
{
    dma_config_info_t *dma_cfg = &DMA->cfg;
    DMA_HANDLE_STATE  *state;
    dma_desc_info_t   *desc_info;
    ARM_DMA_SignalEvent_t cb_event = (void *) 0;
    int8_t            peri_num;
    uint32_t          primask;
    uint8_t            channel_num;
    uint8_t            do_callback = 0U;

    if (event_idx >= DMA_MAX_EVENTS) {
        return;
    }

    state = &DMA->handle_state[event_idx];
    if ((!state->in_use) || (!state->active)) {
        dma_clear_interrupt(DMA->regs, event_idx);
        return;
    }

    channel_num = dma_cfg->event_map[event_idx];
    if (channel_num >= DMA_MAX_CHANNELS) {
        dma_clear_interrupt(DMA->regs, event_idx);
        return;
    }

    dma_clear_interrupt(DMA->regs, event_idx);

    desc_info = dma_get_desc_info(dma_cfg, channel_num);
    /* Invalidate the data from cache */
    DMA_InvalidateDCache(desc_info);

    primask = DMA_CriticalSectionEnter();

    state = &DMA->handle_state[event_idx];
    if (state->active && (state->channel_num == channel_num)) {
        dma_disable_interrupt(DMA->regs, event_idx);
        NVIC_DisableIRQ((IRQn_Type) (DMA->irq_start + event_idx));
        DMA_UnbindEventFromChannel(dma_cfg, event_idx, channel_num);
        dma_release_channel(dma_cfg, channel_num);

        state->active          = 0U;
        state->channel_num     = DMA_INVALID_CHANNEL_NUM;
        state->snapshot_valid  = 1U;
        state->snapshot_count  = desc_info->total_len;
        state->snapshot_status = ARM_DRIVER_OK;
        cb_event               = DMA->cb_event[event_idx];
        peri_num               = (int8_t) desc_info->periph_num;
        do_callback            = 1U;
    }

    DMA_CriticalSectionExit(primask);

    if (do_callback && cb_event) {
        cb_event(ARM_DMA_EVENT_COMPLETE, peri_num);
    }
}

/**
  \fn          void DMA_AbortIRQHandler(void)
  \brief       Abort DMA handler
  \param[in]   DMA  DMA resource
  \return      None
*/
static void DMA_AbortIRQHandler(DMA_RESOURCES *DMA)
{
    dma_config_info_t *dma_cfg = &DMA->cfg;
    DMA_HANDLE_STATE  *state;
    dma_desc_info_t   *desc_info;
    ARM_DMA_SignalEvent_t cb_event;
    uint32_t           transferred_count;
    uint32_t           primask;
    int8_t             peri_num;
    uint8_t            channel_num;
    uint8_t            event_idx;
    uint8_t            do_callback;

    /* Get Manager Fault Status */
    if (dma_manager_is_faulting(DMA->regs)) {
        /*
         * It requires software reset to the DMA controller to come out this
         * state and this can be achieved if ARM_POWER_FULL is called (make sure
         * all the consumers did call ARM_POWER_OFF before this)
         */
        for (channel_num = 0; channel_num < DMA_MAX_CHANNELS; channel_num++) {
            desc_info = dma_get_desc_info(dma_cfg, channel_num);
            event_idx = dma_get_event_index(dma_cfg, channel_num);
            if (event_idx >= DMA_MAX_EVENTS) {
                continue;
            }

            /* Invalidate the data from cache */
            DMA_InvalidateDCache(desc_info);
            transferred_count = DMA_GetTransferredCount(DMA, channel_num, desc_info);
            DMA_KillChannelIfRunning(DMA, channel_num);
            cb_event = (void *) 0;
            peri_num = 0;
            do_callback = 0U;

            primask = DMA_CriticalSectionEnter();

            state = &DMA->handle_state[event_idx];
            if (state->active && (state->channel_num == channel_num)) {
                dma_disable_interrupt(DMA->regs, event_idx);
                NVIC_DisableIRQ((IRQn_Type) (DMA->irq_start + event_idx));
                DMA_UnbindEventFromChannel(dma_cfg, event_idx, channel_num);
                dma_release_channel(dma_cfg, channel_num);
                state->active          = 0U;
                state->channel_num     = DMA_INVALID_CHANNEL_NUM;
                state->snapshot_valid  = 1U;
                state->snapshot_count  = transferred_count;
                state->snapshot_status = ARM_DMA_ERROR_FAULT;
                cb_event               = DMA->cb_event[event_idx];
                peri_num               = (int8_t) desc_info->periph_num;
                do_callback            = 1U;
            }

            DMA_CriticalSectionExit(primask);

            if (do_callback && cb_event) {
                cb_event(ARM_DMA_EVENT_ABORT, peri_num);
            }
        }
    }

    for (channel_num = 0; channel_num < DMA_MAX_CHANNELS; channel_num++) {
        if (dma_get_channel_fault_status(DMA->regs, channel_num)) {
            desc_info = dma_get_desc_info(dma_cfg, channel_num);
            event_idx = dma_get_event_index(dma_cfg, channel_num);
            if (event_idx >= DMA_MAX_EVENTS) {
                continue;
            }

            /* Invalidate the data from cache */
            DMA_InvalidateDCache(desc_info);
            transferred_count = DMA_GetTransferredCount(DMA, channel_num, desc_info);
            DMA_KillChannelIfRunning(DMA, channel_num);
            cb_event = (void *) 0;
            peri_num = 0;
            do_callback = 0U;

            primask = DMA_CriticalSectionEnter();

            state = &DMA->handle_state[event_idx];
            if (state->active && (state->channel_num == channel_num)) {
                dma_disable_interrupt(DMA->regs, event_idx);
                dma_clear_interrupt(DMA->regs, event_idx);
                NVIC_DisableIRQ((IRQn_Type) (DMA->irq_start + event_idx));
                DMA_UnbindEventFromChannel(dma_cfg, event_idx, channel_num);
                dma_release_channel(dma_cfg, channel_num);
                state->active          = 0U;
                state->channel_num     = DMA_INVALID_CHANNEL_NUM;
                state->snapshot_valid  = 1U;
                state->snapshot_count  = transferred_count;
                state->snapshot_status = ARM_DMA_ERROR_FAULT;
                cb_event               = DMA->cb_event[event_idx];
                peri_num               = (int8_t) desc_info->periph_num;
                do_callback            = 1U;
            }

            DMA_CriticalSectionExit(primask);

            if (do_callback && cb_event) {
                cb_event(ARM_DMA_EVENT_ABORT, peri_num);
            }
        }
    }
}

#if (RTE_DMA0)

/**
  \fn          int32_t DMA0_Initialize(void)
  \brief       Initialize DMA Interface.
  \return      \ref execution_status
*/
static int32_t DMA0_Initialize(void)
{
    DMA_RESOURCES *DMA = &DMA0;

    /* set the apb interface for accessing registers */
    DMA->ns_iface      = DMA_GetSecureState(RTE_DMA0_APB_INTERFACE);
    if (DMA->ns_iface) {
        DMA->regs = (DMA_Type *) DMA0_NS_BASE;
    } else {
        DMA->regs = (DMA_Type *) DMA0_SEC_BASE;
    }

    return DMA_Initialize(DMA);
}

/**
  \fn          int32_t DMA0_Uninitialize(void)
  \brief       Un-Initialize DMA Interface.
  \return      \ref execution_status
*/
static int32_t DMA0_Uninitialize(void)
{
    return DMA_Uninitialize(&DMA0);
}

/**
  \fn          int32_t DMA0_PowerControl(ARM_POWER_STATE state)
  \brief       Control DMA0 Interface Power.
  \param[in]   state  Power state
  \return      \ref execution_status
*/
static int32_t DMA0_PowerControl(ARM_POWER_STATE state)
{
    return DMA_PowerControl(state, &DMA0);
}

/**
  \fn          int32_t DMA0_Allocate(DMA_Handle_Type *handle)
  \brief       Allocate DMA handle for transfer operation
  \param[in]   handle  Pointer to DMA handle
  \return      \ref execution_status
*/
static int32_t DMA0_Allocate(DMA_Handle_Type *handle)
{
    return DMA_Allocate(handle, &DMA0);
}

/**
  \fn          int32_t DMA0_Control(DMA_Handle_Type *handle,
                                    uint32_t         control,
                                    uint32_t         arg)
  \brief       Control DMA Interface.
  \param[in]   handle  Pointer to DMA handle
  \param[in]   control Operation
  \param[in]   arg     Argument 1 of operation
  \return      \ref execution_status and driver specific \ref dma exec status
*/
static int32_t DMA0_Control(DMA_Handle_Type *handle, uint32_t control, uint32_t arg)
{
    return DMA_Control(handle, control, arg, &DMA0);
}

/**
  \fn          int32_t DMA0_Start(int32_t *handle, ARM_DMA_PARAMS *params)
  \brief       Start DMA
  \param[in]   handle  Pointer to DMA handle
  \param[in]   params  Pointer to DMA desc parameters
  \return      \ref execution_status
*/
static int32_t DMA0_Start(DMA_Handle_Type *handle, ARM_DMA_PARAMS *params)
{
    return DMA_Start(handle, params, &DMA0);
}

/**
  \fn          int32_t DMA_Stop(int32_t *handle)
  \brief       Stop DMA
  \param[in]   handle  Pointer to DMA handle
  \return      \ref execution_status
*/
static int32_t DMA0_Stop(DMA_Handle_Type *handle)
{
    return DMA_Stop(handle, &DMA0);
}

/**
  \fn          DMA0_GetStatus(int32_t *handle, uint32_t *count)
  \brief       Status of a DMA handle
  \param[in]   handle  Pointer to DMA handle
  \param[in]   count  Pointer to pass transferred count
  \return      \ref execution_status
*/
static int32_t DMA0_GetStatus(DMA_Handle_Type *handle, uint32_t *count)
{
    return DMA_GetStatus(handle, count, &DMA0);
}

/**
  \fn          DMA0_DeAllocate(int32_t *handle)
  \brief       De-Allocate a DMA handle
  \param[in]   handle  Pointer to DMA handle
  \return      \ref execution_status
*/
static int32_t DMA0_DeAllocate(DMA_Handle_Type *handle)
{
    return DMA_DeAllocate(handle, &DMA0);
}

/**
  \fn          void  DMA0_IRQ0Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ0
*/
void DMA0_IRQ0Handler(void)
{
    DMA_IRQHandler(0, &DMA0);
}

/**
  \fn          void  DMA0_IRQ1Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ1
*/
void DMA0_IRQ1Handler(void)
{
    DMA_IRQHandler(1, &DMA0);
}

/**
  \fn          void  DMA0_IRQ2Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ2
*/
void DMA0_IRQ2Handler(void)
{
    DMA_IRQHandler(2, &DMA0);
}

/**
  \fn          void  DMA0_IRQ3Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ3
*/
void DMA0_IRQ3Handler(void)
{
    DMA_IRQHandler(3, &DMA0);
}

/**
  \fn          void  DMA0_IRQ4Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ4
*/
void DMA0_IRQ4Handler(void)
{
    DMA_IRQHandler(4, &DMA0);
}

/**
  \fn          void  DMA0_IRQ5Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ5
*/
void DMA0_IRQ5Handler(void)
{
    DMA_IRQHandler(5, &DMA0);
}

/**
  \fn          void  DMA0_IRQ6Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ6
*/
void DMA0_IRQ6Handler(void)
{
    DMA_IRQHandler(6, &DMA0);
}

/**
  \fn          void  DMA0_IRQ7Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ7
*/
void DMA0_IRQ7Handler(void)
{
    DMA_IRQHandler(7, &DMA0);
}

/**
  \fn          void  DMA0_IRQ8Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ8
*/
void DMA0_IRQ8Handler(void)
{
    DMA_IRQHandler(8, &DMA0);
}

/**
  \fn          void  DMA0_IRQ9Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ9
*/
void DMA0_IRQ9Handler(void)
{
    DMA_IRQHandler(9, &DMA0);
}

/**
  \fn          void  DMA0_IRQ10Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ10
*/
void DMA0_IRQ10Handler(void)
{
    DMA_IRQHandler(10, &DMA0);
}

/**
  \fn          void  DMA0_IRQ11Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ11
*/
void DMA0_IRQ11Handler(void)
{
    DMA_IRQHandler(11, &DMA0);
}

/**
  \fn          void  DMA0_IRQ12Handler (void)
  \brief       Run the IRQ Handler for DMA0-IRQ12
*/
void DMA0_IRQ12Handler(void)
{
    DMA_IRQHandler(12, &DMA0);
}

/**
  \fn          void  DMA0_IRQ13Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ13
*/
void DMA0_IRQ13Handler(void)
{
    DMA_IRQHandler(13, &DMA0);
}

/**
  \fn          void  DMA0_IRQ14Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ14
*/
void DMA0_IRQ14Handler(void)
{
    DMA_IRQHandler(14, &DMA0);
}

/**
  \fn          void  DMA0_IRQ15Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ15
*/
void DMA0_IRQ15Handler(void)
{
    DMA_IRQHandler(15, &DMA0);
}

/**
  \fn          void  DMA0_IRQ16Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ16
*/
void DMA0_IRQ16Handler(void)
{
    DMA_IRQHandler(16, &DMA0);
}

/**
  \fn          void  DMA0_IRQ17Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ17
*/
void DMA0_IRQ17Handler(void)
{
    DMA_IRQHandler(17, &DMA0);
}

/**
  \fn          void  DMA0_IRQ18Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ18
*/
void DMA0_IRQ18Handler(void)
{
    DMA_IRQHandler(18, &DMA0);
}

/**
  \fn          void  DMA0_IRQ19Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ19
*/
void DMA0_IRQ19Handler(void)
{
    DMA_IRQHandler(19, &DMA0);
}

/**
  \fn          void  DMA0_IRQ20Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ20
*/
void DMA0_IRQ20Handler(void)
{
    DMA_IRQHandler(20, &DMA0);
}

/**
  \fn          void  DMA0_IRQ21Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ21
*/
void DMA0_IRQ21Handler(void)
{
    DMA_IRQHandler(21, &DMA0);
}

/**
  \fn          void  DMA0_IRQ22Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ22
*/
void DMA0_IRQ22Handler(void)
{
    DMA_IRQHandler(22, &DMA0);
}

/**
  \fn          void  DMA0_IRQ23Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ23
*/
void DMA0_IRQ23Handler(void)
{
    DMA_IRQHandler(23, &DMA0);
}

/**
  \fn          void  DMA0_IRQ24Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ24
*/
void DMA0_IRQ24Handler(void)
{
    DMA_IRQHandler(24, &DMA0);
}

/**
  \fn          void  DMA0_IRQ25Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ25
*/
void DMA0_IRQ25Handler(void)
{
    DMA_IRQHandler(25, &DMA0);
}

/**
  \fn          void  DMA0_IRQ26Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ26
*/
void DMA0_IRQ26Handler(void)
{
    DMA_IRQHandler(26, &DMA0);
}

/**
  \fn          void  DMA0_IRQ27Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ27
*/
void DMA0_IRQ27Handler(void)
{
    DMA_IRQHandler(27, &DMA0);
}

/**
  \fn          void  DMA0_IRQ28Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ28
*/
void DMA0_IRQ28Handler(void)
{
    DMA_IRQHandler(28, &DMA0);
}

/**
  \fn          void  DMA0_IRQ29Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ29
*/
void DMA0_IRQ29Handler(void)
{
    DMA_IRQHandler(29, &DMA0);
}

/**
  \fn          void  DMA0_IRQ30Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ30
*/
void DMA0_IRQ30Handler(void)
{
    DMA_IRQHandler(30, &DMA0);
}

/**
  \fn          void  DMA0_IRQ31Handler(void)
  \brief       Run the IRQ Handler for DMA0-IRQ31
*/
void DMA0_IRQ31Handler(void)
{
    DMA_IRQHandler(31, &DMA0);
}

/**
  \fn          void  DMA0_IRQ_ABORT_Handler(void)
  \brief       Run the IRQ Handler for DMA0 Abort
*/
void DMA0_IRQ_ABORT_Handler(void)
{
    DMA_AbortIRQHandler(&DMA0);
}
/**
\brief Access structure of the DMA0 Driver.
*/
extern ARM_DRIVER_DMA Driver_DMA0;
ARM_DRIVER_DMA        Driver_DMA0 = {
    DMA_GetVersion,
    DMA_GetCapabilities,
    DMA0_Initialize,
    DMA0_Uninitialize,
    DMA0_PowerControl,
    DMA0_Allocate,
    DMA0_Control,
    DMA0_Start,
    DMA0_Stop,
    DMA0_GetStatus,
    DMA0_DeAllocate
};
#endif

#if (RTE_DMALOCAL)

/**
  \fn          int32_t DMALOCAL_Initialize(void)
  \brief       Initialize Local DMA Interface.
  \return      \ref execution_status
*/
static int32_t DMALOCAL_Initialize(void)
{
    DMA_RESOURCES *DMA = &DMALOCAL;

    /* set the apb interface for accessing registers */
    DMA->ns_iface      = DMA_GetSecureState(RTE_DMALOCAL_APB_INTERFACE);
    if (DMA->ns_iface) {
        DMA->regs = (DMA_Type *) DMALOCAL_NS_BASE;
    } else {
        DMA->regs = (DMA_Type *) DMALOCAL_SEC_BASE;
    }

    return DMA_Initialize(DMA);
}

/**
  \fn          int32_t DMALOCAL_Uninitialize(void)
  \brief       Un-Initialize Local DMA Interface.
  \return      \ref execution_status
*/
static int32_t DMALOCAL_Uninitialize(void)
{
    return DMA_Uninitialize(&DMALOCAL);
}

/**
  \fn          int32_t DMALOCAL_PowerControl(ARM_POWER_STATE state)
  \brief       Control Local DMA Interface Power.
  \param[in]   state  Power state
  \return      \ref execution_status
*/
static int32_t DMALOCAL_PowerControl(ARM_POWER_STATE state)
{
    return DMA_PowerControl(state, &DMALOCAL);
}

/**
  \fn          int32_t DMALOCAL_Allocate(DMA_Handle_Type *handle)
  \brief       Allocate DMA handle for transfer operation
  \param[in]   handle  Pointer to DMA Handle
  \return      \ref execution_status
*/
static int32_t DMALOCAL_Allocate(DMA_Handle_Type *handle)
{
    return DMA_Allocate(handle, &DMALOCAL);
}

/**
  \fn          int32_t DMALOCAL_Control (DMA_Handle_Type *handle,
                                         uint32_t         control,
                                         uint32_t         arg)
  \brief       Control Local DMA Interface.
  \param[in]   handle  Pointer to DMA Handle
  \param[in]   control Operation
  \param[in]   arg     Argument 1 of operation
  \return      \ref execution_status and driver specific \ref dma exec status
*/
static int32_t DMALOCAL_Control(DMA_Handle_Type *handle, uint32_t control, uint32_t arg)
{
    return DMA_Control(handle, control, arg, &DMALOCAL);
}

/**
  \fn          int32_t DMALOCAL_Start(int32_t *handle, ARM_DMA_PARAMS *params)
  \brief       Start a DMA channel
  \param[in]   handle  Pointer to DMA Handle
  \param[in]   params  Pointer to DMA desc parameters
  \return      \ref execution_status
*/
static int32_t DMALOCAL_Start(DMA_Handle_Type *handle, ARM_DMA_PARAMS *params)
{
    return DMA_Start(handle, params, &DMALOCAL);
}

/**
  \fn          int32_t DMA_Stop(int32_t *handle)
  \brief       Stop a DMA channel
  \param[in]   handle  Pointer to DMA Handle
  \return      \ref execution_status
*/
static int32_t DMALOCAL_Stop(DMA_Handle_Type *handle)
{
    return DMA_Stop(handle, &DMALOCAL);
}

/**
  \fn          DMALOCAL_GetStatus(int32_t *handle, uint32_t *count)
  \brief       Status of a DMA handle
  \param[in]   handle  Pointer to DMA Handle
  \param[in]   count  Pointer to pass transferred count
  \return      \ref execution_status
*/
static int32_t DMALOCAL_GetStatus(DMA_Handle_Type *handle, uint32_t *count)
{
    return DMA_GetStatus(handle, count, &DMALOCAL);
}

/**
  \fn          DMALOCAL_DeAllocate(int32_t *handle)
  \brief       De-Allocate a DMA channel
  \param[in]   handle  Pointer to Handle
  \return      \ref execution_status
*/
static int32_t DMALOCAL_DeAllocate(DMA_Handle_Type *handle)
{
    return DMA_DeAllocate(handle, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ0Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ0
*/
void DMALOCAL_IRQ0Handler(void)
{
    DMA_IRQHandler(0, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ1Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ1
*/
void DMALOCAL_IRQ1Handler(void)
{
    DMA_IRQHandler(1, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ2Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ2
*/
void DMALOCAL_IRQ2Handler(void)
{
    DMA_IRQHandler(2, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ3Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ3
*/
void DMALOCAL_IRQ3Handler(void)
{
    DMA_IRQHandler(3, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ4Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ4
*/
void DMALOCAL_IRQ4Handler(void)
{
    DMA_IRQHandler(4, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ5Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ5
*/
void DMALOCAL_IRQ5Handler(void)
{
    DMA_IRQHandler(5, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ6Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ6
*/
void DMALOCAL_IRQ6Handler(void)
{
    DMA_IRQHandler(6, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ7Handler (void)
  \brief       Run the IRQ Handler for Local DMA-IRQ7
*/
void DMALOCAL_IRQ7Handler(void)
{
    DMA_IRQHandler(7, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ8Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ8
*/
void DMALOCAL_IRQ8Handler(void)
{
    DMA_IRQHandler(8, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ9Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ9
*/
void DMALOCAL_IRQ9Handler(void)
{
    DMA_IRQHandler(9, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ10Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ10
*/
void DMALOCAL_IRQ10Handler(void)
{
    DMA_IRQHandler(10, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ11Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ11
*/
void DMALOCAL_IRQ11Handler(void)
{
    DMA_IRQHandler(11, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ12Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ12
*/
void DMALOCAL_IRQ12Handler(void)
{
    DMA_IRQHandler(12, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ13Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ13
*/
void DMALOCAL_IRQ13Handler(void)
{
    DMA_IRQHandler(13, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ14Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ14
*/
void DMALOCAL_IRQ14Handler(void)
{
    DMA_IRQHandler(14, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ15Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ15
*/
void DMALOCAL_IRQ15Handler(void)
{
    DMA_IRQHandler(15, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ16Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ16
*/
void DMALOCAL_IRQ16Handler(void)
{
    DMA_IRQHandler(16, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ17Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ17
*/
void DMALOCAL_IRQ17Handler(void)
{
    DMA_IRQHandler(17, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ18Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ18
*/
void DMALOCAL_IRQ18Handler(void)
{
    DMA_IRQHandler(18, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ19Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ19
*/
void DMALOCAL_IRQ19Handler(void)
{
    DMA_IRQHandler(19, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ20Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ20
*/
void DMALOCAL_IRQ20Handler(void)
{
    DMA_IRQHandler(20, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ21Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ21
*/
void DMALOCAL_IRQ21Handler(void)
{
    DMA_IRQHandler(21, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ22Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ22
*/
void DMALOCAL_IRQ22Handler(void)
{
    DMA_IRQHandler(22, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ23Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ23
*/
void DMALOCAL_IRQ23Handler(void)
{
    DMA_IRQHandler(23, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ24Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ24
*/
void DMALOCAL_IRQ24Handler(void)
{
    DMA_IRQHandler(24, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ25Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ25
*/
void DMALOCAL_IRQ25Handler(void)
{
    DMA_IRQHandler(25, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ26Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ26
*/
void DMALOCAL_IRQ26Handler(void)
{
    DMA_IRQHandler(26, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ27Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ27
*/
void DMALOCAL_IRQ27Handler(void)
{
    DMA_IRQHandler(27, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ28Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ28
*/
void DMALOCAL_IRQ28Handler(void)
{
    DMA_IRQHandler(28, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ29Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ29
*/
void DMALOCAL_IRQ29Handler(void)
{
    DMA_IRQHandler(29, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ30Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ30
*/
void DMALOCAL_IRQ30Handler(void)
{
    DMA_IRQHandler(30, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ31Handler(void)
  \brief       Run the IRQ Handler for Local DMA-IRQ31
*/
void DMALOCAL_IRQ31Handler(void)
{
    DMA_IRQHandler(31, &DMALOCAL);
}

/**
  \fn          void  DMALOCAL_IRQ_ABORT_Handler(void)
  \brief       Run the IRQ Handler for Local DMA Abort
*/
void DMALOCAL_IRQ_ABORT_Handler(void)
{
    DMA_AbortIRQHandler(&DMALOCAL);
}
/**
\brief Access structure of the LOCAL DMA Driver.
*/
extern ARM_DRIVER_DMA Driver_DMALOCAL;
ARM_DRIVER_DMA        Driver_DMALOCAL = {
    DMA_GetVersion,
    DMA_GetCapabilities,
    DMALOCAL_Initialize,
    DMALOCAL_Uninitialize,
    DMALOCAL_PowerControl,
    DMALOCAL_Allocate,
    DMALOCAL_Control,
    DMALOCAL_Start,
    DMALOCAL_Stop,
    DMALOCAL_GetStatus,
    DMALOCAL_DeAllocate
};
#endif

#endif /* defined(RTE_Drivers_DMA) */
