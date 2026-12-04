/**
 * @file services_host_application.c
 *
 * @brief Application service source file
 * @ingroup host_services
 * @par
 *
 * Copyright (C) 2022 Alif Semiconductor - All Rights Reserved.
 * Use, distribution and modification of this code is permitted under the
 * terms stated in the Alif Semiconductor Software License Agreement
 *
 * You should have received a copy of the Alif Semiconductor Software
 * License Agreement with this file. If not, please write to:
 * contact@alifsemi.com, or visit: https://alifsemi.com/license
 *
 */

/******************************************************************************
 *  I N C L U D E   F I L E S
 *****************************************************************************/
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "services_lib_api.h"
#include "services_lib_protocol.h"
#include "services_lib_ids.h"

/**
 * @ingroup services
 */

/*******************************************************************************
 *  M A C R O   D E F I N E S
 ******************************************************************************/

/*******************************************************************************
 *  T Y P E D E F S
 ******************************************************************************/

/*******************************************************************************
 *  G L O B A L   V A R I A B L E S
 ******************************************************************************/

/*******************************************************************************
 *  C O D E
 ******************************************************************************/

/**
 * @fn    uint32_t SERVICES_uart_write(uint32_t services_handle,
 *                                     const uint8_t *uart_data)
 * @brief write to UART
 * @param services_handle
 * @param uart_data
 * @return
 */
uint32_t SERVICES_uart_write(uint32_t services_handle, size_t buffer_size, const uint8_t *uart_data)
{
    uart_write_svc_t *p_svc =
        (uart_write_svc_t *) SERVICES_prepare_packet_buffer(sizeof(uart_write_svc_t));

    /**
     * check there is something to send
     */
    if (uart_data == NULL) {
        return SERVICES_REQ_SUCCESS;
    }

    /**
     * check we are not sending more than we can handle
     */
    if ((buffer_size > sizeof(p_svc->send_string_contents)) || (buffer_size == 0)) {
        return SERVICES_REQ_SUCCESS;
    }

    memcpy((void *) p_svc->send_string_contents, uart_data, buffer_size);
    p_svc->send_string_length = buffer_size;

    return SERVICES_send_request(services_handle,
                                 SERVICE_APPLICATION_UART_WRITE_ID,
                                 DEFAULT_TIMEOUT);
}

/**
 * @brief Get the Seccure Enclave Firmware version
 * @param services_handle
 * @param revision_data
 * @param error_code
 * @return
 * @ingroup services-host-system
 */
uint32_t SERVICES_get_se_revision(uint32_t services_handle, uint8_t *revision_data,
                                  uint32_t *error_code)
{
    get_se_revision_t *p_svc =
        (get_se_revision_t *) SERVICES_prepare_packet_buffer(sizeof(get_se_revision_t));

    uint32_t ret = SERVICES_send_request(services_handle,
                                         SERVICE_APPLICATION_FIRMWARE_VERSION_ID,
                                         DEFAULT_TIMEOUT);

    memcpy((void *) revision_data,
           (const void *) p_svc->resp_se_revision,
           p_svc->resp_se_revision_length);
    *error_code = p_svc->resp_error_code;

    return ret;
}

/**
 * @brief Write an OSPI decryption key
 * @param services_handle
 * @param command
 * @param key
 * @param error_code
 * @return
 */
uint32_t SERVICES_application_ospi_write_key(uint32_t services_handle, uint32_t command,
                                             uint8_t *key, uint32_t *error_code)
{
    ospi_write_key_svc_t *p_svc =
        (ospi_write_key_svc_t *) SERVICES_prepare_packet_buffer(sizeof(ospi_write_key_svc_t));

    p_svc->send_command = command;
    memcpy((void *) p_svc->send_key, key, OSPI_KEY_LENGTH_BYTES);

    uint32_t ret = SERVICES_send_request(services_handle,
                                         SERVICE_APPLICATION_OSPI_WRITE_KEY_ID,
                                         DEFAULT_TIMEOUT);

    *error_code  = p_svc->resp_error_code;

    return ret;
}

/**
 * @brief Verify an image signed by an Arm certificate cgain
 * @param services_handle
 * @param image address
 * @param certificate chain address
 * @param error_code
 * @return
 */
uint32_t SERVICES_application_verify_image(uint32_t services_handle, uint32_t image_address,
                                           uint32_t cert_chain_address, uint32_t *error_code)
{
    verify_image_svc_t *p_svc =
        (verify_image_svc_t *) SERVICES_prepare_packet_buffer(sizeof(verify_image_svc_t));

    p_svc->send_image_addr = image_address;
    p_svc->send_cert_addr  = cert_chain_address;

    uint32_t ret           = SERVICES_send_request(services_handle,
                                         SERVICE_APPLICATION_VERIFY_IMAGE_ID,
                                         DEFAULT_TIMEOUT);
*error_code = p_svc->resp_error_code;
return ret;
}

/**
 * @brief Run DMPU on an APPASSET V1 or V2 package at the given address
 *
 * Maps to SERVICE_APPLICATION_DMPU_ID → cc_run_dmpu(). V2 packages (OSPI OTP,
 * alt-boot, Secure Storage) are measured on the SE; the host does not pass a size.
 *
 * @param services_handle
 * @param assets address
 * @param error_code
 * @return
 */
uint32_t SERVICES_application_dmpu(uint32_t services_handle,
                                   uint32_t assets_address,
                                   uint32_t *error_code)
{
    dmpu_svc_t *p_svc =
        (dmpu_svc_t *)SERVICES_prepare_packet_buffer(sizeof(dmpu_svc_t));

    p_svc->send_assets_addr = assets_address;

    uint32_t ret = SERVICES_send_request(services_handle,
                                         SERVICE_APPLICATION_DMPU_ID,
                                         DEFAULT_TIMEOUT);
    *error_code            = p_svc->resp_error_code;
    return ret;
}

/**
 * @brief Run DMPU with an explicit package size and automatic V1/V2 detection
 * @param services_handle
 * @param assets_address
 * @param assets_size
 * @param error_code
 * @return request status
 */
uint32_t SERVICES_application_dmpu_sized(uint32_t services_handle,
               uint32_t assets_address,
               uint32_t assets_size,
               uint32_t *error_code)
{
  dmpu_sized_svc_t *p_svc = (dmpu_sized_svc_t *)
      SERVICES_prepare_packet_buffer(sizeof(dmpu_sized_svc_t));

  p_svc->send_assets_addr = assets_address;
  p_svc->send_assets_size = assets_size;

  uint32_t ret = SERVICES_send_request(services_handle,
                                       SERVICE_APPLICATION_DMPU_SIZED_ID,
                                       DEFAULT_TIMEOUT);

  *error_code = p_svc->resp_error_code;
  return ret;
}

uint32_t SERVICES_application_configure_lpcmp(uint32_t services_handle,
                                              uint8_t lpcmp_hyst, uint8_t lpcmp_in_m_sel,
                                              uint8_t lpcmp_in_p_sel, uint8_t lpcmp_en,
                                              uint8_t lpcmp_clk_sel, uint8_t lpcmp_clk32_en,
                                              uint32_t *error_code)
{
  lp_cmp_configure_svc_t * p_svc = (lp_cmp_configure_svc_t *)
      SERVICES_prepare_packet_buffer(sizeof(lp_cmp_configure_svc_t));

  p_svc->comp_lp0_hyst = lpcmp_hyst;
  p_svc->comp_lp0_in_m_sel = lpcmp_in_m_sel;
  p_svc->comp_lp0_in_p_sel = lpcmp_in_p_sel;
  p_svc->comp_lp_en = lpcmp_en;
  p_svc->lpcomp_clk_sel = lpcmp_clk_sel;
  p_svc->lpcomp_clk32k_en = lpcmp_clk32_en;

  uint32_t ret = SERVICES_send_request(services_handle,
                                       SERVICE_APPLICATION_LPCMP_CONFIGURE_ID,
                                       DEFAULT_TIMEOUT);

  *error_code = p_svc->resp_error_code;
  return ret;
}
