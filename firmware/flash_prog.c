/**
 * @file flash_prog.c
 * @brief SPI NOR Flash Programmer backend for Pico.Lab
 *
 * Implements single-channel hardware SPI NOR flash identification (JEDEC ID,
 * REMS, Unique ID, SFDP), status register access (SR1/SR2/SR3), 3-byte & 4-byte
 * addressing read/program/erase, on-device blank check & CRC-32, raw SPI debug
 * transfer, dynamic HTTP responses (/flash_res), binary HTTP POST programming
 * (/flash_write, /flash_verify), and USB CDC CLI commands.
 *
 * Memory footprint: ~4.4 KB static RAM, <300 B peak stack (safe on RP2040).
 */

#include "flash_prog.h"
#include "board_config.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hardware/gpio.h"
#include "hardware/spi.h"
#include "hardware/timer.h"
#include "pico/stdlib.h"

/* Standard SPI NOR Flash Opcodes */
#define CMD_WRSR1           0x01u
#define CMD_PAGE_PROG       0x02u
#define CMD_READ_DATA       0x03u
#define CMD_WRDI            0x04u
#define CMD_RDSR1           0x05u
#define CMD_WREN            0x06u
#define CMD_FAST_READ       0x0Bu
#define CMD_PAGE_PROG_4B    0x12u
#define CMD_READ_DATA_4B    0x13u
#define CMD_RDSR3           0x15u
#define CMD_WRSR3           0x11u
#define CMD_SECTOR_ERASE_4K 0x20u
#define CMD_SECTOR_ERASE_4B 0x21u
#define CMD_WRSR2           0x31u
#define CMD_RDSR2           0x35u
#define CMD_READ_UID        0x4Bu
#define CMD_VSR_WREN        0x50u
#define CMD_BLOCK_ERASE_32K 0x52u
#define CMD_READ_SFDP       0x5Au
#define CMD_RSTEN           0x66u
#define CMD_REMS            0x90u
#define CMD_GLOBAL_UNLOCK   0x98u
#define CMD_RST             0x99u
#define CMD_JEDEC_ID        0x9Fu
#define CMD_RELEASE_PD      0xABu
#define CMD_CHIP_ERASE      0xC7u
#define CMD_BLOCK_ERASE_64K 0xD8u
#define CMD_BLOCK_ERASE_4B  0xDCu

#define SR1_BUSY_MASK       0x01u
#define SR1_WEL_MASK        0x02u

#define FLASH_HTTP_HDR_RESERVE 192u
#define FLASH_BUF_TOTAL_SIZE   (FLASH_HTTP_HDR_RESERVE + FLASH_PROG_MAX_CHUNK)

#define FLASH_DEFAULT_BAUD_HZ  4000000u
#define FLASH_MIN_BAUD_HZ      100000u
#define FLASH_MAX_BAUD_HZ      24000000u
#define FLASH_PAGE_TIMEOUT_MS  500u

/* Unified static buffer: [0 .. HDR_RESERVE-1] HTTP header space, [HDR_RESERVE ..] payload */
static uint8_t s_http_buf[FLASH_BUF_TOTAL_SIZE];
static const char *s_resp_ptr = NULL;
static size_t s_resp_len = 0;

/* Runtime per-channel SPI configuration (CH0..CH3 sharing SPI0 with independent CS/clock/mode) */
typedef struct {
    uint32_t baud_hz;
    uint32_t actual_baud_hz;
    uint8_t spi_mode;        /* 0 or 3 */
    int8_t cs_managed_idx;   /* -1 = dedicated PICOLAB_SPI_DEFAULT_CS_PIN, 0..7 = D1..D8 */
    bool configured;
} flash_channel_cfg_t;

static flash_channel_cfg_t s_channels[FLASH_PROG_NUM_CHANNELS] = {
    { FLASH_DEFAULT_BAUD_HZ, 0, 0, -1, false }, /* CH0: dedicated SPI CS */
    { FLASH_DEFAULT_BAUD_HZ, 0, 0,  0, false }, /* CH1: D1 */
    { FLASH_DEFAULT_BAUD_HZ, 0, 0,  1, false }, /* CH2: D2 */
    { FLASH_DEFAULT_BAUD_HZ, 0, 0,  2, false }  /* CH3: D3 */
};
static uint8_t s_active_ch = 0;
static flash_cs_dir_cb_t s_cs_dir_cb = NULL;

/* Active binary HTTP POST state */
typedef enum {
    FLASH_POST_NONE = 0,
    FLASH_POST_WRITE,
    FLASH_POST_VERIFY
} flash_post_mode_t;

static void *s_post_conn = NULL;
static flash_post_mode_t s_post_mode = FLASH_POST_NONE;
static uint8_t s_post_ch = 0;
static uint32_t s_post_addr = 0;
static uint16_t s_post_page_size = 256;
static bool s_post_addr4 = false;
static bool s_post_erase = false;
static size_t s_post_expected = 0;
static size_t s_post_received = 0;
static bool s_post_overflow = false;

/* -------------------------------------------------------------------------- */
/* Helpers                                                                    */
/* -------------------------------------------------------------------------- */

static uint8_t flash_clamp_ch(int ch) {
    if (ch < 0 || ch >= (int)FLASH_PROG_NUM_CHANNELS) return s_active_ch;
    return (uint8_t)ch;
}

static uint8_t flash_channel_cs_gpio(uint8_t ch) {
    int8_t idx = s_channels[ch].cs_managed_idx;
    if (idx >= 0 && idx < PICOLAB_NUM_DIGITAL_PINS) {
        return PICOLAB_MANAGED_PINS[idx];
    }
    return PICOLAB_SPI_DEFAULT_CS_PIN;
}

static uint8_t flash_active_cs_gpio(void) {
    return flash_channel_cs_gpio(s_active_ch);
}

static void flash_cs_drive_high_for(uint8_t ch) {
    uint8_t cs = flash_channel_cs_gpio(ch);
    int8_t idx = s_channels[ch].cs_managed_idx;
    gpio_init(cs);
    gpio_set_dir(cs, GPIO_OUT);
    if (idx >= 0 && s_cs_dir_cb != NULL) {
        s_cs_dir_cb(idx, true);
    }
    gpio_put(cs, 1);
}

static void flash_cs_init_high(void) {
    /* Keep all configured channels' CS pins HIGH so idle chips stay tri-stated */
    for (uint8_t i = 0; i < FLASH_PROG_NUM_CHANNELS; i++) {
        if (s_channels[i].configured || i == s_active_ch) {
            flash_cs_drive_high_for(i);
        }
    }
}

static inline void flash_cs_select(void) {
    gpio_put(flash_active_cs_gpio(), 0);
}

static inline void flash_cs_deselect(void) {
    gpio_put(flash_active_cs_gpio(), 1);
}

static void flash_spi_configure(uint8_t ch, uint32_t baud_hz, uint8_t mode, int8_t cs_idx) {
    ch = flash_clamp_ch(ch);
    if (baud_hz < FLASH_MIN_BAUD_HZ) baud_hz = FLASH_MIN_BAUD_HZ;
    if (baud_hz > FLASH_MAX_BAUD_HZ) baud_hz = FLASH_MAX_BAUD_HZ;
    if (mode != 0 && mode != 3) mode = 0;
    if (cs_idx < -1 || cs_idx >= PICOLAB_NUM_DIGITAL_PINS) cs_idx = -1;

    s_active_ch = ch;
    flash_channel_cfg_t *cfg = &s_channels[ch];
    cfg->baud_hz = baud_hz;
    cfg->spi_mode = mode;
    cfg->cs_managed_idx = cs_idx;

    cfg->actual_baud_hz = spi_init(PICOLAB_SPI_ID, cfg->baud_hz);
    spi_cpol_t cpol = (cfg->spi_mode == 3) ? SPI_CPOL_1 : SPI_CPOL_0;
    spi_cpha_t cpha = (cfg->spi_mode == 3) ? SPI_CPHA_1 : SPI_CPHA_0;
    spi_set_format(PICOLAB_SPI_ID, 8, cpol, cpha, SPI_MSB_FIRST);

    gpio_set_function(PICOLAB_SPI_SCK_PIN, GPIO_FUNC_SPI);
    gpio_set_function(PICOLAB_SPI_MOSI_PIN, GPIO_FUNC_SPI);
    gpio_set_function(PICOLAB_SPI_MISO_PIN, GPIO_FUNC_SPI);
    gpio_pull_up(PICOLAB_SPI_MISO_PIN);

    cfg->configured = true;
    flash_cs_init_high();
}

static void flash_ensure_spi(uint8_t ch) {
    s_active_ch = flash_clamp_ch(ch);
    flash_channel_cfg_t *cfg = &s_channels[s_active_ch];
    if (!cfg->configured) {
        flash_spi_configure(s_active_ch, cfg->baud_hz, cfg->spi_mode, cfg->cs_managed_idx);
    } else {
        /* Re-assert SPI format/pins in case SPI Master changed baud or another channel was active */
        cfg->actual_baud_hz = spi_set_baudrate(PICOLAB_SPI_ID, cfg->baud_hz);
        spi_cpol_t cpol = (cfg->spi_mode == 3) ? SPI_CPOL_1 : SPI_CPOL_0;
        spi_cpha_t cpha = (cfg->spi_mode == 3) ? SPI_CPHA_1 : SPI_CPHA_0;
        spi_set_format(PICOLAB_SPI_ID, 8, cpol, cpha, SPI_MSB_FIRST);
        gpio_set_function(PICOLAB_SPI_SCK_PIN, GPIO_FUNC_SPI);
        gpio_set_function(PICOLAB_SPI_MOSI_PIN, GPIO_FUNC_SPI);
        gpio_set_function(PICOLAB_SPI_MISO_PIN, GPIO_FUNC_SPI);
        flash_cs_init_high();
    }
}

static uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
    crc = ~crc;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1u)));
        }
    }
    return ~crc;
}

static int hex_nibble_local(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static bool parse_hex_bytes(const char *hex, uint8_t *out, size_t max_len, size_t *out_len) {
    *out_len = 0;
    if (!hex || !hex[0]) return true;
    while (hex[0]) {
        int hi = hex_nibble_local(hex[0]);
        int lo = hex_nibble_local(hex[1]);
        if (hex[1] == '\0' || hi < 0 || lo < 0 || *out_len >= max_len) return false;
        out[(*out_len)++] = (uint8_t)((hi << 4) | lo);
        hex += 2;
    }
    return true;
}

static size_t bytes_to_hex(const uint8_t *src, size_t len, char *dst, size_t dst_size) {
    static const char lut[] = "0123456789ABCDEF";
    size_t pos = 0;
    for (size_t i = 0; i < len && pos + 2 < dst_size; i++) {
        dst[pos++] = lut[(src[i] >> 4) & 0x0Fu];
        dst[pos++] = lut[src[i] & 0x0Fu];
    }
    if (dst_size > 0) dst[pos] = '\0';
    return pos;
}

/* -------------------------------------------------------------------------- */
/* HTTP Response Builder (zero-copy header prepend into s_http_buf)           */
/* -------------------------------------------------------------------------- */

static void flash_set_response(const char *content_type, size_t body_len) {
    if (body_len > FLASH_PROG_MAX_CHUNK) body_len = FLASH_PROG_MAX_CHUNK;

    char hdr[FLASH_HTTP_HDR_RESERVE];
    int hdr_len = snprintf(
        hdr, sizeof(hdr),
        "HTTP/1.0 200 OK\r\n"
        "Server: PicoLab\r\n"
        "Content-Type: %s\r\n"
        "Content-Length: %u\r\n"
        "Cache-Control: no-store\r\n"
        "Connection: close\r\n\r\n",
        content_type,
        (unsigned int)body_len
    );
    if (hdr_len <= 0 || (size_t)hdr_len > FLASH_HTTP_HDR_RESERVE) {
        s_resp_ptr = NULL;
        s_resp_len = 0;
        return;
    }

    size_t start = FLASH_HTTP_HDR_RESERVE - (size_t)hdr_len;
    memcpy(s_http_buf + start, hdr, (size_t)hdr_len);
    s_resp_ptr = (const char *)(s_http_buf + start);
    s_resp_len = (size_t)hdr_len + body_len;
}

static void flash_set_json(const char *fmt, ...) {
    char *body = (char *)(s_http_buf + FLASH_HTTP_HDR_RESERVE);
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(body, FLASH_PROG_MAX_CHUNK, fmt, args);
    va_end(args);

    if (n < 0) n = 0;
    if ((size_t)n >= FLASH_PROG_MAX_CHUNK) n = (int)(FLASH_PROG_MAX_CHUNK - 1u);
    flash_set_response("application/json", (size_t)n);
}

/* -------------------------------------------------------------------------- */
/* Low-Level SPI NOR Flash Primitives                                         */
/* -------------------------------------------------------------------------- */

static void flash_send_cmd_only(uint8_t cmd) {
    flash_cs_select();
    spi_write_blocking(PICOLAB_SPI_ID, &cmd, 1);
    flash_cs_deselect();
}

static uint8_t flash_read_sr(uint8_t cmd) {
    uint8_t rx = 0xFF;
    flash_cs_select();
    spi_write_blocking(PICOLAB_SPI_ID, &cmd, 1);
    spi_read_blocking(PICOLAB_SPI_ID, 0x00, &rx, 1);
    flash_cs_deselect();
    return rx;
}

static bool flash_wait_ready(uint32_t timeout_ms) {
    uint32_t start_ms = to_ms_since_boot(get_absolute_time());
    while (true) {
        uint8_t sr1 = flash_read_sr(CMD_RDSR1);
        if ((sr1 & SR1_BUSY_MASK) == 0) {
            return true;
        }
        if ((to_ms_since_boot(get_absolute_time()) - start_ms) >= timeout_ms) {
            return false;
        }
        busy_wait_us_32(100);
    }
}

static void flash_write_enable(bool volatile_sr) {
    flash_send_cmd_only(volatile_sr ? CMD_VSR_WREN : CMD_WREN);
}

static size_t flash_build_addr_cmd(uint8_t *dst, uint8_t cmd, uint32_t addr, bool addr4) {
    dst[0] = cmd;
    if (addr4) {
        dst[1] = (uint8_t)((addr >> 24) & 0xFFu);
        dst[2] = (uint8_t)((addr >> 16) & 0xFFu);
        dst[3] = (uint8_t)((addr >> 8) & 0xFFu);
        dst[4] = (uint8_t)(addr & 0xFFu);
        return 5u;
    }
    dst[1] = (uint8_t)((addr >> 16) & 0xFFu);
    dst[2] = (uint8_t)((addr >> 8) & 0xFFu);
    dst[3] = (uint8_t)(addr & 0xFFu);
    return 4u;
}

static void flash_read_bytes(uint32_t addr, uint8_t *dst, size_t len, bool addr4) {
    uint8_t hdr[5];
    size_t hdr_len = flash_build_addr_cmd(hdr, addr4 ? CMD_READ_DATA_4B : CMD_READ_DATA, addr, addr4);
    flash_cs_select();
    spi_write_blocking(PICOLAB_SPI_ID, hdr, hdr_len);
    spi_read_blocking(PICOLAB_SPI_ID, 0x00, dst, len);
    flash_cs_deselect();
}

static bool flash_program_range(uint32_t addr, const uint8_t *data, size_t len,
                                uint16_t page_size, bool addr4, uint32_t *out_pages) {
    if (page_size == 0 || page_size > 1024) page_size = 256;

    size_t offset = 0;
    uint32_t pages_programmed = 0;

    while (offset < len) {
        uint32_t cur_addr = addr + (uint32_t)offset;
        uint32_t page_off = cur_addr % page_size;
        size_t chunk = page_size - page_off;
        if (chunk > (len - offset)) chunk = len - offset;

        /* Skip pages that are completely 0xFF (no-op on erased NOR flash) */
        bool all_ff = true;
        for (size_t i = 0; i < chunk; i++) {
            if (data[offset + i] != 0xFFu) {
                all_ff = false;
                break;
            }
        }
        if (all_ff) {
            offset += chunk;
            continue;
        }

        if (!flash_wait_ready(FLASH_PAGE_TIMEOUT_MS)) return false;
        flash_write_enable(false);

        uint8_t hdr[5];
        size_t hdr_len = flash_build_addr_cmd(hdr, addr4 ? CMD_PAGE_PROG_4B : CMD_PAGE_PROG, cur_addr, addr4);
        flash_cs_select();
        spi_write_blocking(PICOLAB_SPI_ID, hdr, hdr_len);
        spi_write_blocking(PICOLAB_SPI_ID, data + offset, chunk);
        flash_cs_deselect();

        if (!flash_wait_ready(FLASH_PAGE_TIMEOUT_MS)) return false;
        pages_programmed++;
        offset += chunk;
    }

    if (out_pages) *out_pages = pages_programmed;
    return true;
}

static bool flash_start_erase(const char *type, uint32_t addr, bool addr4) {
    if (!flash_wait_ready(200)) return false;

    if (strcmp(type, "chip") == 0) {
        flash_write_enable(false);
        flash_send_cmd_only(CMD_CHIP_ERASE);
        return true;
    }

    uint8_t cmd = CMD_SECTOR_ERASE_4K;
    bool use_4b = addr4;
    if (strcmp(type, "sector") == 0 || strcmp(type, "4k") == 0) {
        cmd = addr4 ? CMD_SECTOR_ERASE_4B : CMD_SECTOR_ERASE_4K;
    } else if (strcmp(type, "block32") == 0 || strcmp(type, "32k") == 0) {
        if (addr >= 0x1000000u) return false;
        cmd = CMD_BLOCK_ERASE_32K;
        use_4b = false;
    } else if (strcmp(type, "block64") == 0 || strcmp(type, "64k") == 0) {
        cmd = addr4 ? CMD_BLOCK_ERASE_4B : CMD_BLOCK_ERASE_64K;
    } else {
        return false;
    }

    flash_write_enable(false);
    uint8_t hdr[5];
    size_t hdr_len = flash_build_addr_cmd(hdr, cmd, addr, use_4b);
    flash_cs_select();
    spi_write_blocking(PICOLAB_SPI_ID, hdr, hdr_len);
    flash_cs_deselect();
    return true;
}

/* -------------------------------------------------------------------------- */
/* Query String Parsing Helpers                                               */
/* -------------------------------------------------------------------------- */

static const char *cgi_param(int n, char *keys[], char *vals[], const char *target) {
    for (int i = 0; i < n; i++) {
        if (strcmp(keys[i], target) == 0) return vals[i];
    }
    return NULL;
}

static uint32_t parse_u32(const char *s, uint32_t fallback) {
    if (!s || !s[0]) return fallback;
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 0);
    if (end == s) return fallback;
    return (uint32_t)v;
}

static int parse_int(const char *s, int fallback) {
    if (!s || !s[0]) return fallback;
    char *end = NULL;
    long v = strtol(s, &end, 0);
    if (end == s) return fallback;
    return (int)v;
}

static bool query_str_param(const char *q, const char *q_end, const char *key,
                            char *out, size_t out_size) {
    if (!q || !key || !out || out_size == 0) return false;
    size_t klen = strlen(key);
    while (q < q_end && *q) {
        const char *seg_end = q;
        while (seg_end < q_end && *seg_end && *seg_end != '&' &&
               *seg_end != ' ' && *seg_end != '\r' && *seg_end != '\n') {
            seg_end++;
        }
        size_t seg_len = (size_t)(seg_end - q);
        if (seg_len > klen && strncmp(q, key, klen) == 0 && q[klen] == '=') {
            size_t vlen = seg_len - klen - 1u;
            if (vlen >= out_size) vlen = out_size - 1u;
            memcpy(out, q + klen + 1u, vlen);
            out[vlen] = '\0';
            return true;
        }
        if (seg_end >= q_end || *seg_end != '&') break;
        q = seg_end + 1;
    }
    return false;
}

static uint32_t post_query_u32(const char *uri, const char *http_req, uint16_t req_len,
                               const char *key, uint32_t fallback) {
    char tmp[32];
    if (uri) {
        const char *q = strchr(uri, '?');
        if (q && query_str_param(q + 1, uri + strlen(uri), key, tmp, sizeof(tmp))) {
            return parse_u32(tmp, fallback);
        }
    }
    /* Fallback: parse query string from the raw HTTP request line if lwIP stripped uri */
    if (http_req && req_len > 0) {
        const char *line_end = (const char *)memchr(http_req, '\n', req_len);
        const char *end = line_end ? line_end : (http_req + req_len);
        const char *q = (const char *)memchr(http_req, '?', (size_t)(end - http_req));
        if (q && query_str_param(q + 1, end, key, tmp, sizeof(tmp))) {
            return parse_u32(tmp, fallback);
        }
    }
    return fallback;
}

/* -------------------------------------------------------------------------- */
/* Public Initialization & Custom FS Accessor                                 */
/* -------------------------------------------------------------------------- */

void flash_prog_init(flash_cs_dir_cb_t cs_dir_cb) {
    s_cs_dir_cb = cs_dir_cb;
    s_resp_ptr = NULL;
    s_resp_len = 0;
    s_post_conn = NULL;
    s_post_mode = FLASH_POST_NONE;
}

const char *flash_prog_get_http_response(size_t *out_len) {
    if (out_len) *out_len = s_resp_len;
    return s_resp_ptr;
}

/* -------------------------------------------------------------------------- */
/* HTTP CGI Handler (/flash?action=...)                                       */
/* -------------------------------------------------------------------------- */

const char *flash_prog_cgi_handler(int iIndex, int iNumParams, char *pcParam[], char *pcValue[]) {
    (void)iIndex;
    const char *action = cgi_param(iNumParams, pcParam, pcValue, "action");
    if (!action) {
        flash_set_json("{\"ok\":false,\"err\":\"missing action\"}");
        return "/flash_res";
    }

    uint8_t ch = flash_clamp_ch(parse_int(cgi_param(iNumParams, pcParam, pcValue, "ch"), s_active_ch));

    if (strcmp(action, "info") == 0) {
        char *body = (char *)(s_http_buf + FLASH_HTTP_HDR_RESERVE);
        int pos = snprintf(
            body, FLASH_PROG_MAX_CHUNK,
            "{\"ok\":true,\"sck\":%u,\"mosi\":%u,\"miso\":%u,\"default_cs\":%u,"
            "\"active_ch\":%u,\"num_ch\":%u,\"max_chunk\":%u,\"channels\":[",
            (unsigned)PICOLAB_SPI_SCK_PIN,
            (unsigned)PICOLAB_SPI_MOSI_PIN,
            (unsigned)PICOLAB_SPI_MISO_PIN,
            (unsigned)PICOLAB_SPI_DEFAULT_CS_PIN,
            (unsigned)s_active_ch,
            (unsigned)FLASH_PROG_NUM_CHANNELS,
            (unsigned)FLASH_PROG_MAX_CHUNK
        );
        for (uint8_t i = 0; i < FLASH_PROG_NUM_CHANNELS && pos > 0 && (size_t)pos < FLASH_PROG_MAX_CHUNK - 96u; i++) {
            pos += snprintf(
                body + pos, FLASH_PROG_MAX_CHUNK - (size_t)pos,
                "%s{\"ch\":%u,\"cs_idx\":%d,\"cs_gpio\":%u,\"baud\":%lu,\"mode\":%u}",
                (i > 0) ? "," : "",
                (unsigned)i,
                (int)s_channels[i].cs_managed_idx,
                (unsigned)flash_channel_cs_gpio(i),
                (unsigned long)s_channels[i].baud_hz,
                (unsigned)s_channels[i].spi_mode
            );
        }
        pos += snprintf(body + pos, FLASH_PROG_MAX_CHUNK - (size_t)pos, "]}");
        flash_set_response("application/json", (size_t)pos);
        return "/flash_res";
    }

    if (strcmp(action, "setup") == 0) {
        flash_channel_cfg_t *cfg = &s_channels[ch];
        uint32_t baud = parse_u32(cgi_param(iNumParams, pcParam, pcValue, "baud"), cfg->baud_hz);
        int mode = parse_int(cgi_param(iNumParams, pcParam, pcValue, "mode"), cfg->spi_mode);
        int cs_idx = parse_int(cgi_param(iNumParams, pcParam, pcValue, "cs"), cfg->cs_managed_idx);
        flash_spi_configure(ch, baud, (uint8_t)mode, (int8_t)cs_idx);
        flash_set_json(
            "{\"ok\":true,\"ch\":%u,\"baud\":%lu,\"actual_baud\":%lu,\"mode\":%u,\"cs_idx\":%d,\"cs_gpio\":%u}",
            (unsigned)ch,
            (unsigned long)cfg->baud_hz,
            (unsigned long)cfg->actual_baud_hz,
            (unsigned)cfg->spi_mode,
            (int)cfg->cs_managed_idx,
            (unsigned)flash_active_cs_gpio()
        );
        return "/flash_res";
    }

    flash_ensure_spi(ch);

    if (strcmp(action, "id") == 0) {
        /* Wake chip from deep power-down (ABh + 3 dummy -> 1 electronic signature byte) */
        uint8_t ab_cmd[4] = {CMD_RELEASE_PD, 0, 0, 0};
        uint8_t esig = 0xFF;
        flash_cs_select();
        spi_write_blocking(PICOLAB_SPI_ID, ab_cmd, sizeof(ab_cmd));
        spi_read_blocking(PICOLAB_SPI_ID, 0x00, &esig, 1);
        flash_cs_deselect();
        busy_wait_us_32(50);

        /* JEDEC ID (9Fh -> 6 bytes; standard uses first 3) */
        uint8_t jedec[6] = {0};
        uint8_t cmd = CMD_JEDEC_ID;
        flash_cs_select();
        spi_write_blocking(PICOLAB_SPI_ID, &cmd, 1);
        spi_read_blocking(PICOLAB_SPI_ID, 0x00, jedec, sizeof(jedec));
        flash_cs_deselect();

        /* REMS (90h + 00 00 00 -> 2 bytes: MFR, DEV) */
        uint8_t rems_cmd[4] = {CMD_REMS, 0, 0, 0};
        uint8_t rems[2] = {0};
        flash_cs_select();
        spi_write_blocking(PICOLAB_SPI_ID, rems_cmd, sizeof(rems_cmd));
        spi_read_blocking(PICOLAB_SPI_ID, 0x00, rems, sizeof(rems));
        flash_cs_deselect();

        /* Unique ID (4Bh + 4 dummy -> 8 bytes) */
        uint8_t uid_cmd[5] = {CMD_READ_UID, 0, 0, 0, 0};
        uint8_t uid[8] = {0};
        flash_cs_select();
        spi_write_blocking(PICOLAB_SPI_ID, uid_cmd, sizeof(uid_cmd));
        spi_read_blocking(PICOLAB_SPI_ID, 0x00, uid, sizeof(uid));
        flash_cs_deselect();

        uint8_t sr1 = flash_read_sr(CMD_RDSR1);
        uint8_t sr2 = flash_read_sr(CMD_RDSR2);
        uint8_t sr3 = flash_read_sr(CMD_RDSR3);

        char jedec_hex[16], uid_hex[20], rems_hex[8];
        bytes_to_hex(jedec, 6, jedec_hex, sizeof(jedec_hex));
        bytes_to_hex(uid, 8, uid_hex, sizeof(uid_hex));
        bytes_to_hex(rems, 2, rems_hex, sizeof(rems_hex));

        bool valid = !((jedec[0] == 0x00 && jedec[1] == 0x00 && jedec[2] == 0x00) ||
                       (jedec[0] == 0xFF && jedec[1] == 0xFF && jedec[2] == 0xFF));

        flash_set_json(
            "{\"ok\":true,\"ch\":%u,\"detected\":%s,\"mfr\":%u,\"type\":%u,\"cap\":%u,"
            "\"jedec\":\"%s\",\"rems\":\"%s\",\"esig\":%u,\"uid\":\"%s\","
            "\"sr1\":%u,\"sr2\":%u,\"sr3\":%u,\"baud\":%lu,\"cs_gpio\":%u}",
            (unsigned)s_active_ch,
            valid ? "true" : "false",
            (unsigned)jedec[0], (unsigned)jedec[1], (unsigned)jedec[2],
            jedec_hex, rems_hex, (unsigned)esig, uid_hex,
            (unsigned)sr1, (unsigned)sr2, (unsigned)sr3,
            (unsigned long)s_channels[s_active_ch].actual_baud_hz,
            (unsigned)flash_active_cs_gpio()
        );
        return "/flash_res";
    }

    if (strcmp(action, "sfdp") == 0) {
        uint32_t addr = parse_u32(cgi_param(iNumParams, pcParam, pcValue, "addr"), 0);
        uint32_t len = parse_u32(cgi_param(iNumParams, pcParam, pcValue, "len"), 256);
        if (len == 0) len = 16;
        if (len > 512) len = 512;

        /* Store raw SFDP bytes at tail of static buffer to avoid large stack arrays */
        uint8_t *raw = s_http_buf + FLASH_BUF_TOTAL_SIZE - len;
        uint8_t sfdp_cmd[5] = {
            CMD_READ_SFDP,
            (uint8_t)((addr >> 16) & 0xFFu),
            (uint8_t)((addr >> 8) & 0xFFu),
            (uint8_t)(addr & 0xFFu),
            0x00 /* 1 dummy byte per JESD216 */
        };
        flash_cs_select();
        spi_write_blocking(PICOLAB_SPI_ID, sfdp_cmd, sizeof(sfdp_cmd));
        spi_read_blocking(PICOLAB_SPI_ID, 0x00, raw, len);
        flash_cs_deselect();

        bool has_magic = (addr == 0 && len >= 4 &&
                          raw[0] == 'S' && raw[1] == 'F' && raw[2] == 'D' && raw[3] == 'P');

        char *body = (char *)(s_http_buf + FLASH_HTTP_HDR_RESERVE);
        size_t max_body = (size_t)((uint8_t *)raw - (uint8_t *)body);
        int pos = snprintf(body, max_body,
                           "{\"ok\":true,\"valid\":%s,\"addr\":%lu,\"len\":%lu,\"data\":\"",
                           has_magic ? "true" : "false",
                           (unsigned long)addr, (unsigned long)len);
        if (pos > 0 && (size_t)pos + (len * 2u) + 4u < max_body) {
            pos += (int)bytes_to_hex(raw, len, body + pos, max_body - (size_t)pos);
            pos += snprintf(body + pos, max_body - (size_t)pos, "\"}");
            flash_set_response("application/json", (size_t)pos);
        } else {
            flash_set_json("{\"ok\":false,\"err\":\"sfdp buffer overflow\"}");
        }
        return "/flash_res";
    }

    if (strcmp(action, "sr") == 0) {
        uint8_t sr1 = flash_read_sr(CMD_RDSR1);
        uint8_t sr2 = flash_read_sr(CMD_RDSR2);
        uint8_t sr3 = flash_read_sr(CMD_RDSR3);
        flash_set_json("{\"ok\":true,\"sr1\":%u,\"sr2\":%u,\"sr3\":%u,\"busy\":%s,\"wel\":%s}",
                       (unsigned)sr1, (unsigned)sr2, (unsigned)sr3,
                       (sr1 & SR1_BUSY_MASK) ? "true" : "false",
                       (sr1 & SR1_WEL_MASK) ? "true" : "false");
        return "/flash_res";
    }

    if (strcmp(action, "sr_write") == 0) {
        int reg = parse_int(cgi_param(iNumParams, pcParam, pcValue, "reg"), 1);
        int val = parse_int(cgi_param(iNumParams, pcParam, pcValue, "val"), -1);
        bool vol = parse_int(cgi_param(iNumParams, pcParam, pcValue, "volatile"), 0) != 0;

        if (val < 0 || val > 255 || reg < 1 || reg > 3) {
            flash_set_json("{\"ok\":false,\"err\":\"invalid reg (1-3) or val (0-255)\"}");
            return "/flash_res";
        }
        if (!flash_wait_ready(200)) {
            flash_set_json("{\"ok\":false,\"err\":\"flash busy timeout\"}");
            return "/flash_res";
        }

        uint8_t wr_cmd = (reg == 1) ? CMD_WRSR1 : (reg == 2) ? CMD_WRSR2 : CMD_WRSR3;
        uint8_t tx[2] = {wr_cmd, (uint8_t)val};
        flash_write_enable(vol);
        flash_cs_select();
        spi_write_blocking(PICOLAB_SPI_ID, tx, sizeof(tx));
        flash_cs_deselect();

        bool ready = flash_wait_ready(200);
        uint8_t sr1 = flash_read_sr(CMD_RDSR1);
        uint8_t sr2 = flash_read_sr(CMD_RDSR2);
        uint8_t sr3 = flash_read_sr(CMD_RDSR3);
        flash_set_json("{\"ok\":%s,\"sr1\":%u,\"sr2\":%u,\"sr3\":%u}",
                       ready ? "true" : "false",
                       (unsigned)sr1, (unsigned)sr2, (unsigned)sr3);
        return "/flash_res";
    }

    if (strcmp(action, "unlock") == 0) {
        if (!flash_wait_ready(200)) {
            flash_set_json("{\"ok\":false,\"err\":\"flash busy timeout\"}");
            return "/flash_res";
        }
        /* Global block unlock (98h) + clear BP/TB/SEC bits in SR1 */
        flash_write_enable(false);
        flash_send_cmd_only(CMD_GLOBAL_UNLOCK);
        busy_wait_us_32(100);

        uint8_t tx[2] = {CMD_WRSR1, 0x00};
        flash_write_enable(false);
        flash_cs_select();
        spi_write_blocking(PICOLAB_SPI_ID, tx, sizeof(tx));
        flash_cs_deselect();

        bool ready = flash_wait_ready(200);
        uint8_t sr1 = flash_read_sr(CMD_RDSR1);
        uint8_t sr2 = flash_read_sr(CMD_RDSR2);
        uint8_t sr3 = flash_read_sr(CMD_RDSR3);
        flash_set_json("{\"ok\":%s,\"sr1\":%u,\"sr2\":%u,\"sr3\":%u}",
                       ready ? "true" : "false",
                       (unsigned)sr1, (unsigned)sr2, (unsigned)sr3);
        return "/flash_res";
    }

    if (strcmp(action, "reset") == 0) {
        flash_send_cmd_only(CMD_RSTEN);
        busy_wait_us_32(5);
        flash_send_cmd_only(CMD_RST);
        busy_wait_us_32(100);
        flash_set_json("{\"ok\":true,\"msg\":\"software reset sent (66h + 99h)\"}");
        return "/flash_res";
    }

    if (strcmp(action, "read") == 0) {
        uint32_t addr = parse_u32(cgi_param(iNumParams, pcParam, pcValue, "addr"), 0);
        uint32_t len = parse_u32(cgi_param(iNumParams, pcParam, pcValue, "len"), 256);
        bool addr4 = parse_int(cgi_param(iNumParams, pcParam, pcValue, "addr4"), 0) != 0;
        if (len == 0) len = 1;
        if (len > FLASH_PROG_MAX_CHUNK) len = FLASH_PROG_MAX_CHUNK;

        uint8_t *payload = s_http_buf + FLASH_HTTP_HDR_RESERVE;
        flash_read_bytes(addr, payload, len, addr4);
        flash_set_response("application/octet-stream", len);
        return "/flash_res";
    }

    if (strcmp(action, "erase") == 0) {
        const char *type = cgi_param(iNumParams, pcParam, pcValue, "type");
        if (!type) type = "sector";
        uint32_t addr = parse_u32(cgi_param(iNumParams, pcParam, pcValue, "addr"), 0);
        bool addr4 = parse_int(cgi_param(iNumParams, pcParam, pcValue, "addr4"), 0) != 0;

        bool started = flash_start_erase(type, addr, addr4);
        if (!started) {
            flash_set_json("{\"ok\":false,\"err\":\"erase failed to start (busy or invalid type)\"}");
            return "/flash_res";
        }
        uint8_t sr1 = flash_read_sr(CMD_RDSR1);
        flash_set_json("{\"ok\":true,\"started\":true,\"type\":\"%s\",\"addr\":%lu,\"busy\":%s}",
                       type, (unsigned long)addr, (sr1 & SR1_BUSY_MASK) ? "true" : "false");
        return "/flash_res";
    }

    if (strcmp(action, "blank") == 0) {
        /* Scan up to 64 KB per request so Core 0 stays responsive (~20-50 ms) */
        uint32_t addr = parse_u32(cgi_param(iNumParams, pcParam, pcValue, "addr"), 0);
        uint32_t len = parse_u32(cgi_param(iNumParams, pcParam, pcValue, "len"), 65536);
        bool addr4 = parse_int(cgi_param(iNumParams, pcParam, pcValue, "addr4"), 0) != 0;
        if (len == 0) len = 4096;
        if (len > 65536) len = 65536;

        uint8_t hdr[5];
        size_t hdr_len = flash_build_addr_cmd(hdr, addr4 ? CMD_READ_DATA_4B : CMD_READ_DATA, addr, addr4);
        uint8_t *scratch = s_http_buf + FLASH_HTTP_HDR_RESERVE;

        bool blank = true;
        uint32_t first_addr = 0;
        uint8_t first_val = 0xFF;
        uint32_t done = 0;

        flash_cs_select();
        spi_write_blocking(PICOLAB_SPI_ID, hdr, hdr_len);
        while (done < len) {
            size_t chunk = len - done;
            if (chunk > 1024u) chunk = 1024u;
            spi_read_blocking(PICOLAB_SPI_ID, 0x00, scratch, chunk);
            for (size_t i = 0; i < chunk; i++) {
                if (scratch[i] != 0xFFu) {
                    blank = false;
                    first_addr = addr + done + (uint32_t)i;
                    first_val = scratch[i];
                    break;
                }
            }
            done += (uint32_t)chunk;
            if (!blank) break;
        }
        flash_cs_deselect();

        flash_set_json("{\"ok\":true,\"blank\":%s,\"scanned\":%lu,\"first_addr\":%lu,\"value\":%u}",
                       blank ? "true" : "false",
                       (unsigned long)done,
                       (unsigned long)first_addr,
                       (unsigned)first_val);
        return "/flash_res";
    }

    if (strcmp(action, "crc32") == 0) {
        uint32_t addr = parse_u32(cgi_param(iNumParams, pcParam, pcValue, "addr"), 0);
        uint32_t len = parse_u32(cgi_param(iNumParams, pcParam, pcValue, "len"), 65536);
        bool addr4 = parse_int(cgi_param(iNumParams, pcParam, pcValue, "addr4"), 0) != 0;
        if (len == 0) len = 4096;
        if (len > 65536) len = 65536;

        uint8_t hdr[5];
        size_t hdr_len = flash_build_addr_cmd(hdr, addr4 ? CMD_READ_DATA_4B : CMD_READ_DATA, addr, addr4);
        uint8_t *scratch = s_http_buf + FLASH_HTTP_HDR_RESERVE;

        uint32_t crc = 0;
        uint32_t done = 0;
        flash_cs_select();
        spi_write_blocking(PICOLAB_SPI_ID, hdr, hdr_len);
        while (done < len) {
            size_t chunk = len - done;
            if (chunk > 1024u) chunk = 1024u;
            spi_read_blocking(PICOLAB_SPI_ID, 0x00, scratch, chunk);
            crc = crc32_update(crc, scratch, chunk);
            done += (uint32_t)chunk;
        }
        flash_cs_deselect();

        flash_set_json("{\"ok\":true,\"addr\":%lu,\"len\":%lu,\"crc32\":\"%08lX\"}",
                       (unsigned long)addr, (unsigned long)len, (unsigned long)crc);
        return "/flash_res";
    }

    if (strcmp(action, "xfer") == 0) {
        const char *tx_hex = cgi_param(iNumParams, pcParam, pcValue, "tx");
        uint32_t rlen = parse_u32(cgi_param(iNumParams, pcParam, pcValue, "rlen"), 0);
        uint8_t tx_buf[128];
        size_t tx_len = 0;
        if (!parse_hex_bytes(tx_hex, tx_buf, sizeof(tx_buf), &tx_len)) {
            flash_set_json("{\"ok\":false,\"err\":\"invalid hex TX payload\"}");
            return "/flash_res";
        }
        if (rlen > 256) rlen = 256;

        /* Use tail of s_http_buf for RX bytes to keep stack usage minimal */
        uint8_t *rx_buf = s_http_buf + FLASH_BUF_TOTAL_SIZE - 256u;
        flash_cs_select();
        if (tx_len > 0) spi_write_blocking(PICOLAB_SPI_ID, tx_buf, tx_len);
        if (rlen > 0) spi_read_blocking(PICOLAB_SPI_ID, 0x00, rx_buf, rlen);
        flash_cs_deselect();

        char *body = (char *)(s_http_buf + FLASH_HTTP_HDR_RESERVE);
        size_t max_body = (size_t)(rx_buf - (uint8_t *)body);
        int pos = snprintf(body, max_body,
                           "{\"ok\":true,\"tx_len\":%u,\"rx_len\":%lu,\"rx\":\"",
                           (unsigned)tx_len, (unsigned long)rlen);
        if (pos > 0 && (size_t)pos + (rlen * 2u) + 4u < max_body) {
            pos += (int)bytes_to_hex(rx_buf, rlen, body + pos, max_body - (size_t)pos);
            pos += snprintf(body + pos, max_body - (size_t)pos, "\"}");
            flash_set_response("application/json", (size_t)pos);
        } else {
            flash_set_json("{\"ok\":false,\"err\":\"xfer buffer overflow\"}");
        }
        return "/flash_res";
    }

    flash_set_json("{\"ok\":false,\"err\":\"unknown action\"}");
    return "/flash_res";
}

/* -------------------------------------------------------------------------- */
/* Binary HTTP POST Handlers (/flash_write, /flash_verify)                    */
/* -------------------------------------------------------------------------- */

bool flash_prog_post_begin(void *connection, const char *uri,
                           const char *http_request, uint16_t http_request_len,
                           int content_len, char *response_uri, size_t response_uri_len,
                           err_t *out_err) {
    if (!uri) return false;

    flash_post_mode_t mode = FLASH_POST_NONE;
    if (strncmp(uri, "/flash_write", 12) == 0 && (uri[12] == '\0' || uri[12] == '?')) {
        mode = FLASH_POST_WRITE;
    } else if (strncmp(uri, "/flash_verify", 13) == 0 && (uri[13] == '\0' || uri[13] == '?')) {
        mode = FLASH_POST_VERIFY;
    } else {
        return false;
    }

    s_post_conn = connection;
    s_post_mode = mode;
    s_post_ch = flash_clamp_ch((int)post_query_u32(uri, http_request, http_request_len, "ch", s_active_ch));
    s_post_addr = post_query_u32(uri, http_request, http_request_len, "addr", 0);
    s_post_page_size = (uint16_t)post_query_u32(uri, http_request, http_request_len, "page", 256);
    s_post_addr4 = post_query_u32(uri, http_request, http_request_len, "addr4", 0) != 0;
    s_post_erase = post_query_u32(uri, http_request, http_request_len, "erase", 0) != 0;
    s_post_expected = (content_len > 0) ? (size_t)content_len : 0;
    s_post_received = 0;
    s_post_overflow = (content_len <= 0 || (size_t)content_len > FLASH_PROG_MAX_CHUNK);

    snprintf(response_uri, response_uri_len, "/flash_res");
    if (out_err) *out_err = ERR_OK;
    return true;
}

bool flash_prog_post_receive_data(void *connection, struct pbuf *p, err_t *out_err) {
    if (connection != s_post_conn || s_post_mode == FLASH_POST_NONE) {
        return false;
    }

    if (p != NULL) {
        uint8_t *dst = s_http_buf + FLASH_HTTP_HDR_RESERVE;
        for (struct pbuf *q = p; q != NULL; q = q->next) {
            if (!s_post_overflow) {
                if (s_post_received + q->len <= FLASH_PROG_MAX_CHUNK) {
                    memcpy(dst + s_post_received, q->payload, q->len);
                    s_post_received += q->len;
                } else {
                    s_post_overflow = true;
                }
            }
        }
        pbuf_free(p);
    }

    if (out_err) *out_err = ERR_OK;
    return true;
}

bool flash_prog_post_finished(void *connection, char *response_uri, size_t response_uri_len) {
    if (connection != s_post_conn || s_post_mode == FLASH_POST_NONE) {
        return false;
    }

    flash_post_mode_t mode = s_post_mode;
    uint32_t addr = s_post_addr;
    uint16_t page_size = s_post_page_size;
    bool addr4 = s_post_addr4;
    bool do_erase = s_post_erase;
    size_t expected = s_post_expected;
    size_t len = s_post_received;
    bool overflow = s_post_overflow;

    s_post_conn = NULL;
    s_post_mode = FLASH_POST_NONE;
    s_post_received = 0;
    s_post_expected = 0;

    snprintf(response_uri, response_uri_len, "/flash_res");

    if (overflow || len == 0 || (expected > 0 && len != expected)) {
        flash_set_json("{\"ok\":false,\"err\":\"invalid or truncated payload (got %u, expected %u, max %u)\"}",
                       (unsigned)len, (unsigned)expected, (unsigned)FLASH_PROG_MAX_CHUNK);
        return true;
    }

    flash_ensure_spi(s_post_ch);
    const uint8_t *payload = s_http_buf + FLASH_HTTP_HDR_RESERVE;

    if (mode == FLASH_POST_WRITE) {
        if (do_erase) {
            if (!flash_start_erase("sector", addr & ~0xFFFu, addr4) || !flash_wait_ready(1000)) {
                flash_set_json("{\"ok\":false,\"err\":\"sector erase timeout\"}");
                return true;
            }
        }

        uint32_t pages = 0;
        bool ok = flash_program_range(addr, payload, len, page_size, addr4, &pages);
        if (!ok) {
            flash_set_json("{\"ok\":false,\"err\":\"page program timeout\"}");
            return true;
        }
        flash_set_json("{\"ok\":true,\"addr\":%lu,\"written\":%u,\"pages\":%lu}",
                       (unsigned long)addr, (unsigned)len, (unsigned long)pages);
        return true;
    }

    if (mode == FLASH_POST_VERIFY) {
        uint8_t rb[64];
        size_t pos = 0;
        bool match = true;
        uint32_t diff_addr = 0;
        uint8_t expected_b = 0;
        uint8_t actual_b = 0;

        while (pos < len && match) {
            size_t chunk = len - pos;
            if (chunk > sizeof(rb)) chunk = sizeof(rb);
            flash_read_bytes(addr + (uint32_t)pos, rb, chunk, addr4);
            for (size_t i = 0; i < chunk; i++) {
                if (rb[i] != payload[pos + i]) {
                    match = false;
                    diff_addr = addr + (uint32_t)pos + (uint32_t)i;
                    expected_b = payload[pos + i];
                    actual_b = rb[i];
                    break;
                }
            }
            pos += chunk;
        }

        flash_set_json(
            "{\"ok\":true,\"match\":%s,\"checked\":%u,\"diff_addr\":%lu,\"expected\":%u,\"actual\":%u}",
            match ? "true" : "false",
            (unsigned)len,
            (unsigned long)diff_addr,
            (unsigned)expected_b,
            (unsigned)actual_b
        );
        return true;
    }

    flash_set_json("{\"ok\":false,\"err\":\"internal post state\"}");
    return true;
}

/* -------------------------------------------------------------------------- */
/* USB CDC CLI Subcommand (`flash ...`)                                       */
/* -------------------------------------------------------------------------- */

static void cli_fmt(flash_cli_print_fn_t print_fn, const char *fmt, ...) {
    if (!print_fn) return;
    char line[160];
    va_list args;
    va_start(args, fmt);
    vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);
    print_fn(line);
}

void flash_prog_cli_cmd(int argc, char *argv[], flash_cli_print_fn_t print_fn) {
    if (argc < 2) {
        print_fn("Usage: flash <ch [0-3]|id|status|setup [baud]|read <addr> [len]|erase <sector|block64|chip> [addr]|unlock>\r\n");
        return;
    }

    if (strcmp(argv[1], "ch") == 0) {
        if (argc >= 3) {
            int req = parse_int(argv[2], -1);
            if (req < 0 || req >= (int)FLASH_PROG_NUM_CHANNELS) {
                print_fn("ERR: channel must be 0..3\r\n");
                return;
            }
            s_active_ch = (uint8_t)req;
        }
        cli_fmt(print_fn, "Active flash channel: CH%u (CS=GPIO%u, %lu Hz)\r\n",
                (unsigned)s_active_ch, (unsigned)flash_active_cs_gpio(),
                (unsigned long)s_channels[s_active_ch].baud_hz);
        return;
    }

    if (strcmp(argv[1], "setup") == 0) {
        flash_channel_cfg_t *cfg = &s_channels[s_active_ch];
        uint32_t baud = (argc >= 3) ? parse_u32(argv[2], cfg->baud_hz) : cfg->baud_hz;
        flash_spi_configure(s_active_ch, baud, cfg->spi_mode, cfg->cs_managed_idx);
        cli_fmt(print_fn, "Flash CH%u SPI configured: %lu Hz (CS=GPIO%u)\r\n",
                (unsigned)s_active_ch, (unsigned long)cfg->actual_baud_hz,
                (unsigned)flash_active_cs_gpio());
        return;
    }

    flash_ensure_spi(s_active_ch);

    if (strcmp(argv[1], "id") == 0) {
        uint8_t cmd = CMD_JEDEC_ID;
        uint8_t jedec[3] = {0};
        flash_send_cmd_only(CMD_RELEASE_PD);
        busy_wait_us_32(30);
        flash_cs_select();
        spi_write_blocking(PICOLAB_SPI_ID, &cmd, 1);
        spi_read_blocking(PICOLAB_SPI_ID, 0x00, jedec, 3);
        flash_cs_deselect();
        cli_fmt(print_fn, "CH%u JEDEC ID: %02X %02X %02X (CS=GPIO%u @ %lu Hz)\r\n",
                (unsigned)s_active_ch, jedec[0], jedec[1], jedec[2],
                (unsigned)flash_active_cs_gpio(),
                (unsigned long)s_channels[s_active_ch].actual_baud_hz);
        return;
    }

    if (strcmp(argv[1], "status") == 0) {
        uint8_t sr1 = flash_read_sr(CMD_RDSR1);
        uint8_t sr2 = flash_read_sr(CMD_RDSR2);
        uint8_t sr3 = flash_read_sr(CMD_RDSR3);
        cli_fmt(print_fn, "SR1=0x%02X (BUSY=%u WEL=%u) SR2=0x%02X SR3=0x%02X\r\n",
                sr1, sr1 & 1u, (sr1 >> 1) & 1u, sr2, sr3);
        return;
    }

    if (strcmp(argv[1], "unlock") == 0) {
        flash_write_enable(false);
        flash_send_cmd_only(CMD_GLOBAL_UNLOCK);
        uint8_t tx[2] = {CMD_WRSR1, 0x00};
        flash_write_enable(false);
        flash_cs_select();
        spi_write_blocking(PICOLAB_SPI_ID, tx, 2);
        flash_cs_deselect();
        flash_wait_ready(200);
        cli_fmt(print_fn, "Unlock done. SR1=0x%02X\r\n", flash_read_sr(CMD_RDSR1));
        return;
    }

    if (strcmp(argv[1], "read") == 0) {
        if (argc < 3) {
            print_fn("ERR: flash read <addr> [len<=256]\r\n");
            return;
        }
        uint32_t addr = parse_u32(argv[2], 0);
        uint32_t len = (argc >= 4) ? parse_u32(argv[3], 64) : 64;
        if (len == 0) len = 16;
        if (len > 256) len = 256;

        uint8_t row[16];
        for (uint32_t off = 0; off < len; off += 16) {
            uint32_t n = (len - off > 16u) ? 16u : (len - off);
            flash_read_bytes(addr + off, row, n, (addr + off) >= 0x1000000u);
            char line[80];
            int p = snprintf(line, sizeof(line), "%06lX: ", (unsigned long)(addr + off));
            for (uint32_t j = 0; j < n; j++) {
                p += snprintf(line + p, sizeof(line) - (size_t)p, "%02X ", row[j]);
            }
            snprintf(line + p, sizeof(line) - (size_t)p, "\r\n");
            print_fn(line);
        }
        return;
    }

    if (strcmp(argv[1], "erase") == 0) {
        if (argc < 3) {
            print_fn("ERR: flash erase <sector|block64|chip> [addr]\r\n");
            return;
        }
        uint32_t addr = (argc >= 4) ? parse_u32(argv[3], 0) : 0;
        if (!flash_start_erase(argv[2], addr, addr >= 0x1000000u)) {
            print_fn("ERR: erase failed to start.\r\n");
            return;
        }
        cli_fmt(print_fn, "Erase '%s' started at 0x%06lX (poll 'flash status' for BUSY=0)\r\n",
                argv[2], (unsigned long)addr);
        return;
    }

    print_fn("ERR: unknown flash subcommand.\r\n");
}
