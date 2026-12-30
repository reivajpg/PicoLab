/**
 * @file flash_prog.h
 * @brief SPI NOR Flash Programmer backend for Pico.Lab
 */

#ifndef PICOLAB_FLASH_PROG_H
#define PICOLAB_FLASH_PROG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "lwip/err.h"
#include "lwip/pbuf.h"

#define FLASH_PROG_MAX_CHUNK 4096u
#define FLASH_PROG_NUM_CHANNELS 4u

/**
 * Optional board callback used when the user selects a managed digital pin
 * (D1..D8 -> pin_index 0..7) as CS so external direction buffers are driven OUT.
 */
typedef void (*flash_cs_dir_cb_t)(int pin_index, bool output_enabled);

/**
 * Initialize module state and register optional managed-pin direction callback.
 */
void flash_prog_init(flash_cs_dir_cb_t cs_dir_cb);

/**
 * HTTP CGI handler for /flash?action=...
 * Populates the dynamic HTTP response buffer and returns "/flash_res".
 */
const char *flash_prog_cgi_handler(int iIndex, int iNumParams, char *pcParam[], char *pcValue[]);

/**
 * HTTP POST hooks for binary /flash_write and /flash_verify endpoints.
 * Returns true if the URI belongs to the flash programmer (setting *out_err).
 */
bool flash_prog_post_begin(void *connection, const char *uri,
                           const char *http_request, uint16_t http_request_len,
                           int content_len, char *response_uri, size_t response_uri_len,
                           err_t *out_err);
bool flash_prog_post_receive_data(void *connection, struct pbuf *p, err_t *out_err);
bool flash_prog_post_finished(void *connection, char *response_uri, size_t response_uri_len);

/**
 * Returns pointer & byte length of the prepared HTTP response (headers + body)
 * served by lwIP's fs_open_custom() for "/flash_res".
 */
const char *flash_prog_get_http_response(size_t *out_len);

/**
 * USB CDC CLI subcommand handler: `flash <id|status|setup|read|erase|unlock>`
 */
typedef void (*flash_cli_print_fn_t)(const char *text);
void flash_prog_cli_cmd(int argc, char *argv[], flash_cli_print_fn_t print_fn);

#endif /* PICOLAB_FLASH_PROG_H */
