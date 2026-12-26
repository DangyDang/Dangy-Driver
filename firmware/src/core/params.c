/**
 * @file    params.c
 * @brief   Parameter table + flash save/load (magic, version, CRC32).
 */
#include "params.h"
#include "hal.h"
#include "crc.h"
#include <string.h>
#include <stddef.h>
#include <ctype.h>

#define PARAM_MAGIC     0x53445256UL   /* "SDRV" */
#define PARAM_VERSION   1U

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t count;
    float    v[P_COUNT];
    uint32_t crc;
} param_image_t;

typedef struct { const char *name; float def, mn, mx; } param_desc_t;

static const param_desc_t s_desc[P_COUNT] = {
#define X_DESC(id, name, def, mn, mx) { name, def, mn, mx },
    PARAM_TABLE(X_DESC)
#undef X_DESC
};

volatile float g_param[P_COUNT];
static bool s_from_flash;

void params_defaults(void)
{
    for (int i = 0; i < P_COUNT; i++) g_param[i] = s_desc[i].def;
}

void params_init(void)
{
    params_defaults();
    s_from_flash = false;

    const param_image_t *img = (const param_image_t *)hal_param_flash_ptr();
    if (img == NULL || img->magic != PARAM_MAGIC || img->version != PARAM_VERSION) return;
    if (img->count == 0 || img->count > P_COUNT) return;

    /* CRC covers the header + the stored element count (so new parameters can be added later) */
    size_t len = offsetof(param_image_t, v) + img->count * sizeof(float);
    uint32_t crc_stored;
    memcpy(&crc_stored, (const uint8_t *)img + len, sizeof crc_stored);
    if (crc32_calc(img, len) != crc_stored) return;

    for (int i = 0; i < img->count; i++) {
        float v = img->v[i];
        if (v >= s_desc[i].mn && v <= s_desc[i].mx) g_param[i] = v;
    }
    s_from_flash = true;
}

bool params_loaded_from_flash(void) { return s_from_flash; }

bool params_save(void)
{
    param_image_t img;
    memset(&img, 0xFF, sizeof img);
    img.magic = PARAM_MAGIC;
    img.version = PARAM_VERSION;
    img.count = P_COUNT;
    for (int i = 0; i < P_COUNT; i++) img.v[i] = g_param[i];
    img.crc = crc32_calc(&img, offsetof(param_image_t, crc));
    return hal_param_flash_write(&img, sizeof img);
}

float param_get(param_id_t id) { return (id < P_COUNT) ? g_param[id] : 0.0f; }
float param_min(param_id_t id) { return (id < P_COUNT) ? s_desc[id].mn : 0.0f; }
float param_max(param_id_t id) { return (id < P_COUNT) ? s_desc[id].mx : 0.0f; }
const char *param_name(param_id_t id) { return (id < P_COUNT) ? s_desc[id].name : "?"; }

bool param_set(param_id_t id, float v)
{
    if (id >= P_COUNT) return false;
    if (!(v >= s_desc[id].mn && v <= s_desc[id].mx)) return false;   /* also catches NaN */
    g_param[id] = v;
    return true;
}

int param_find(const char *name)
{
    for (int i = 0; i < P_COUNT; i++) {
        const char *a = s_desc[i].name, *b = name;
        while (*a && *b && toupper((unsigned char)*a) == toupper((unsigned char)*b)) { a++; b++; }
        if (*a == 0 && *b == 0) return i;
    }
    return -1;
}
