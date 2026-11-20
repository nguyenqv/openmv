/*
 * SPDX-License-Identifier: MIT
 *
 * Copyright (C) 2013-2024 OpenMV, LLC.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 *
 * Python module for time of flight sensors.
 */
#include "py/runtime.h"
#include "py/objlist.h"
#include "py/mphal.h"

#include "board_config.h"

#if (MICROPY_PY_TOF == 1)
#include <string.h>
#include "omv_i2c.h"
#include "umalloc.h"
#include "py_assert.h"
#include "py_helper.h"
#include "py_image.h"
#include "framebuffer.h"

#if OMV_TOF_VL53L5CX_ENABLE
#include "vl53l5cx_api.h"
#endif

#if OMV_TOF_VL53L8CX_ENABLE
#include "vl53l8cx_api.h"
#endif

#if OMV_TOF_VL53L5CX_ENABLE || OMV_TOF_VL53L8CX_ENABLE
#define OMV_TOF_VL53LX_ENABLE   (1)
#endif

#define OMV_TOF_VL53LX_ADDR     0x52
#define OMV_TOF_VL53LX_WIDTH    8
#define OMV_TOF_VL53LX_HEIGHT   8

typedef enum omv_tof_id {
    OMV_TOF_NONE,
    #if OMV_TOF_VL53LX_ENABLE
    OMV_TOF_VL53LX_ID,
    #endif
} omv_tof_id_t;

static int tof_width = 0;
static int tof_height = 0;
static bool tof_transposed = false;
static omv_tof_id_t tof_sensor = OMV_TOF_NONE;

static omv_i2c_t tof_bus = { 0 };

#if OMV_TOF_VL53LX_ENABLE
static vl53lx_dev_t vl53lx_dev = {
    .platform = {
        .bus = &tof_bus,
        .address = OMV_TOF_VL53LX_ADDR,
    }
};
#endif

// Target status per ST UM3109 table 4: 5 is a valid range (100% confidence), 6 (wrap-around not
// performed, typically the first range) and 9 (valid with a large pulse) are 50% confidence. The
// ULD sets 255 for zones with no target detected. Everything else is not a range.
static inline bool tof_zone_valid(uint8_t status) {
    return (status == 5) || (status == 6) || (status == 9);
}

// Min/max over the zones with a valid target. 0/0 when no zone has one.
static void tof_get_min_max(const float *data, const uint8_t *status, size_t len, float *p_min, float *p_max) {
    float min = FLT_MAX;
    float max = -FLT_MAX;

    for (size_t i = 0; i < len; i++) {
        if (tof_zone_valid(status[i])) {
            float raw = data[i];

            if (raw < min) {
                min = raw;
            }

            if (raw > max) {
                max = raw;
            }
        }
    }

    if (min > max) {
        min = max = 0.0f;
    }

    *p_min = min;
    *p_max = max;
}

// img->w == data_w && img->h == data_h && img->pixfmt == PIXFORMAT_GRAYSCALE
// status is optional, zones without a valid target are drawn as 0.
static void tof_fill_image_float_obj(image_t *img, mp_obj_t *data, const uint8_t *status, float min, float max) {
    float tmp = min;
    min = (min < max) ? min : max;
    max = (max > tmp) ? max : tmp;

    float diff = 255.f / (max - min);

    for (int y = 0; y < img->h; y++) {
        int row_offset = y * img->w;
        mp_obj_t *raw_row = data + row_offset;
        const uint8_t *status_row = status ? (status + row_offset) : NULL;
        uint8_t *row_pointer = ((uint8_t *) img->data) + row_offset;

        for (int x = 0; x < img->w; x++) {
            float raw = (status_row && !tof_zone_valid(status_row[x])) ? -FLT_MAX : mp_obj_get_float_to_f(raw_row[x]);

            if (raw < min) {
                raw = min;
            }

            if (raw > max) {
                raw = max;
            }

            int pixel = fast_roundf((raw - min) * diff);
            row_pointer[x] = __USAT(pixel, 8);
        }
    }
}

#if OMV_TOF_VL53LX_ENABLE
static int tof_vl53lx_start_fps(vl53lx_dev_t *vl53lx_dev, int fps) {
    uint8_t is_alive = 0;

    // Wait for the sensor to come up after a power-cycle and check its device ID.
    for (mp_uint_t start = mp_hal_ticks_ms(); ; mp_hal_delay_ms(5)) {
        if (vl53lx_is_alive(vl53lx_dev, &is_alive) == 0 && is_alive) {
            break;
        }
        if ((mp_hal_ticks_ms() - start) >= 100) {
            return -1;
        }
    }

    // Load the firmware and initialize the sensor.
    if (vl53lx_init(vl53lx_dev) != 0) {
        return -1;
    }

    // Set resolution (number of zones).
    // NOTE: This function must be called before updating the ranging frequency.
    if (vl53lx_set_resolution(vl53lx_dev, VL53LX_RESOLUTION_8X8) != 0) {
        return -1;
    }

    // Set ranging frequency (FPS).
    // For 4x4 the allowed ranging frequency range is 1 -> 60.
    // For 8x8 the allowed ranging frequency range is 1 -> 15.
    if (vl53lx_set_ranging_frequency_hz(vl53lx_dev, fps) != 0) {
        return -1;
    }

    // Set ranging mode to continuous:
    // The device continuously grabs frames with the set ranging frequency.
    // Maximum ranging depth and ambient immunity are better.
    // This mode is advised for fast ranging measurements or high performances.
    if (vl53lx_set_ranging_mode(vl53lx_dev, VL53LX_RANGING_MODE_CONTINUOUS) != 0) {
        return -1;
    }

    if (vl53lx_set_sharpener_percent(vl53lx_dev, 50) != 0) {
        return -1;
    }

    // Start ranging.
    if (vl53lx_start_ranging(vl53lx_dev) != 0) {
        return -1;
    }
    mp_hal_delay_ms(10);

    return 0;
}

static int tof_vl53lx_start(vl53lx_dev_t *vl53lx_dev) {
    return tof_vl53lx_start_fps(vl53lx_dev, 15);
}

static int tof_vl53lx_recover(vl53lx_dev_t *vl53lx_dev) {
    // Deinit I2C, hard-reset device and reinit I2C
    omv_i2c_deinit(&tof_bus);
    vl53lx_reset(&vl53lx_dev->platform);
    omv_i2c_init(&tof_bus, OMV_TOF_I2C_ID, OMV_TOF_I2C_SPEED);

    return tof_vl53lx_start(vl53lx_dev);
}

// Set when data_ready() has seen a new frame. vl53lx_check_data_ready() consumes the
// frame-ready condition (it records the stream count), so without this the read that
// follows a data_ready() would wait for the NEXT frame, a whole period at 15 Hz.
static bool vl53lx_frame_pending = false;

// One valid frame into frame/status, or -1 if the part timed out or kept returning
// corrupted frames. Does not recover the part; the caller knows how.
static int tof_vl53lx_read_frame(vl53lx_dev_t *vl53lx_dev, bool *pending, float *frame,
                                 uint8_t *status, int timeout) {
    // Note depending on the config in platform.h, this struct can be too big to alloc on the stack.
    vl53lx_data_t ranging_data;

    // The sensor's output buffer is not double-buffered, so a read that overlaps the sensor's
    // update of it comes back with mismatching header/footer ids (a corrupted frame). The read
    // then retries with the next frame, which starts right after an update and does not overlap.
    for (int retry = 0; ; retry++) {
        uint8_t frame_ready = 0;

        // Wait for a new frame, unless data_ready() already saw one. GO2 errors (non-zero
        // status) are transient, keep polling.
        for (mp_uint_t start = mp_hal_ticks_ms(); !*pending; mp_hal_delay_ms(1)) {
            if (vl53lx_check_data_ready(vl53lx_dev, &frame_ready) == 0 && frame_ready) {
                break;
            }

            if ((timeout > 0) && (mp_hal_ticks_ms() - start) >= timeout) {
                return -1;
            }
        }
        *pending = false;

        if (vl53lx_get_ranging_data(vl53lx_dev, &ranging_data) == 0) {
            break;
        }

        if (retry >= 2) {
            return -1;
        }
    }

    // A zone without a valid target still carries whatever the sensor last estimated for it.
    // The status says which zones to trust (see tof_zone_valid).
    for (int i = 0, ii = OMV_TOF_VL53LX_WIDTH * OMV_TOF_VL53LX_HEIGHT; i < ii; i++) {
        frame[i] = (float) ranging_data.distance_mm[i];
        status[i] = ranging_data.target_status[i];
    }
    return 0;
}

static void tof_vl53lx_get_depth(vl53lx_dev_t *vl53lx_dev, float *frame, uint8_t *status, int timeout) {
    if (tof_vl53lx_read_frame(vl53lx_dev, &vl53lx_frame_pending, frame, status, timeout) != 0) {
        vl53lx_frame_pending = false;
        tof_vl53lx_recover(vl53lx_dev);
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("VL53LX ranging failed"));
    }
}

// Non-blocking: whether a frame is waiting. False on a transient GO2 error, as the
// read loop above treats those.
static bool tof_vl53lx_data_ready(vl53lx_dev_t *vl53lx_dev, bool *pending) {
    uint8_t frame_ready = 0;
    if (!*pending && vl53lx_check_data_ready(vl53lx_dev, &frame_ready) == 0 && frame_ready) {
        *pending = true;
    }
    return *pending;
}

static mp_obj_t tof_get_depth_obj(int w, int h, float *frame, uint8_t *status, bool mirror,
                                  bool flip, bool dst_transpose, bool src_transpose) {
    mp_obj_list_t *list = (mp_obj_list_t *) mp_obj_new_list(w * h, NULL);
    // Status bytes in the same order as the list (mp_obj_new_bytes copies them).
    uint8_t *status_out = m_new(uint8_t, w * h);
    float min, max;
    int w_1 = w - 1;
    int h_1 = h - 1;

    tof_get_min_max(frame, status, w * h, &min, &max);

    if (!src_transpose) {
        for (int y = 0; y < h; y++) {
            int y_dst = flip ? (h_1 - y) : y;
            float *raw_row = frame + (y * w);
            uint8_t *status_row = status + (y * w);
            mp_obj_t *list_row = list->items + (y_dst * w);
            mp_obj_t *t_list_row = list->items + y_dst;
            uint8_t *status_out_row = status_out + (y_dst * w);
            uint8_t *t_status_out_row = status_out + y_dst;

            for (int x = 0; x < w; x++) {
                int x_dst = mirror ? (w_1 - x) : x;
                mp_obj_t f = mp_obj_new_float(raw_row[x]);

                if (!dst_transpose) {
                    list_row[x_dst] = f;
                    status_out_row[x_dst] = status_row[x];
                } else {
                    t_list_row[x_dst * h] = f;
                    t_status_out_row[x_dst * h] = status_row[x];
                }
            }
        }
    } else {
        for (int x = 0; x < w; x++) {
            int x_dst = mirror ? (w_1 - x) : x;
            float *raw_row = frame + (x * h);
            uint8_t *status_row = status + (x * h);
            mp_obj_t *t_list_row = list->items + (x_dst * h);
            mp_obj_t *list_row = list->items + x_dst;
            uint8_t *t_status_out_row = status_out + (x_dst * h);
            uint8_t *status_out_row = status_out + x_dst;

            for (int y = 0; y < h; y++) {
                int y_dst = flip ? (h_1 - y) : y;
                mp_obj_t f = mp_obj_new_float(raw_row[y]);

                if (!dst_transpose) {
                    list_row[y_dst * w] = f;
                    status_out_row[y_dst * w] = status_row[y];
                } else {
                    t_list_row[y_dst] = f;
                    t_status_out_row[y_dst] = status_row[y];
                }
            }
        }
    }

    mp_obj_t tuple[4] = {
        MP_OBJ_FROM_PTR(list),
        mp_obj_new_float(min),
        mp_obj_new_float(max),
        mp_obj_new_bytes(status_out, w * h)
    };
    m_del(uint8_t, status_out, w * h);
    return mp_obj_new_tuple(4, tuple);
}
#endif

static mp_obj_t py_tof_reset() {
    tof_width = 0;
    tof_height = 0;
    tof_transposed = false;
    #if OMV_TOF_VL53LX_ENABLE
    vl53lx_frame_pending = false;
    #endif

    if (tof_sensor != OMV_TOF_NONE) {
        #if OMV_TOF_VL53LX_ENABLE
        if (tof_sensor == OMV_TOF_VL53LX_ID) {
            vl53lx_stop_ranging(&vl53lx_dev);
        }
        #endif
        omv_i2c_deinit(&tof_bus);
        tof_sensor = OMV_TOF_NONE;
    }
    #if OMV_TOF_VL53LX_ENABLE
    vl53lx_reset(&vl53lx_dev.platform);
    #endif
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_tof_reset_obj, py_tof_reset);

static mp_obj_t py_tof_deinit() {
    tof_width = 0;
    tof_height = 0;
    tof_transposed = false;
    #if OMV_TOF_VL53LX_ENABLE
    if (tof_sensor == OMV_TOF_VL53LX_ID) {
        vl53lx_shutdown(&vl53lx_dev.platform);
    }
    #endif
    omv_i2c_deinit(&tof_bus);
    tof_sensor = OMV_TOF_NONE;
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_tof_deinit_obj, py_tof_deinit);

mp_obj_t py_tof_init(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_type };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_type, MP_ARG_INT,  {.u_int = -1 } },
    };

    // Parse args.
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args, pos_args, kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    py_tof_reset();
    bool first_init = true;
    int type = args[ARG_type].u_int;

    if (type == -1) {
        TOF_SCAN_RETRY:
        omv_i2c_init(&tof_bus, OMV_TOF_I2C_ID, OMV_TOF_I2C_SPEED);
        // Scan and detect any supported sensor.
        uint8_t dev_list[10];
        int dev_size = omv_i2c_scan(&tof_bus, dev_list, sizeof(dev_list));
        for (int i = 0; i < dev_size && type == -1; i++) {
            switch (dev_list[i]) {
                #if OMV_TOF_VL53LX_ENABLE
                case (OMV_TOF_VL53LX_ADDR): {
                    type = OMV_TOF_VL53LX_ID;
                    break;
                }
                #endif
                default:
                    continue;
            }
        }

        if (type == -1 && first_init) {
            first_init = false;
            // Recover bus and scan one more time.
            omv_i2c_pulse_scl(&tof_bus);
            goto TOF_SCAN_RETRY;
        }

        omv_i2c_deinit(&tof_bus);
    }

    // Initialize the detected sensor.
    first_init = true;
    switch (type) {
        #if OMV_TOF_VL53LX_ENABLE
        case OMV_TOF_VL53LX_ID: {
            int error = 0;
            TOF_VL53LX_RETRY:
            // Initialize I2C bus.
            omv_i2c_init(&tof_bus, OMV_TOF_I2C_ID, OMV_TOF_I2C_SPEED);

            // Configure VL53lx and start ranging.
            error = tof_vl53lx_start(&vl53lx_dev);

            if (error != 0 && first_init) {
                first_init = false;
                // Recover the bus, power-cycle the sensor and try one more time.
                omv_i2c_pulse_scl(&tof_bus);
                vl53lx_reset(&vl53lx_dev.platform);
                goto TOF_VL53LX_RETRY;
            } else if (error != 0) {
                py_tof_reset();
                mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("Failed to init the VL53LX"));
            }
            tof_sensor = OMV_TOF_VL53LX_ID;
            tof_width = OMV_TOF_VL53LX_WIDTH;
            tof_height = OMV_TOF_VL53LX_HEIGHT;
            break;
        }
        #endif
        default: {
            mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("Failed to detect a supported TOF sensor."));
        }
    }

    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_tof_init_obj, 0, py_tof_init);

static mp_obj_t py_tof_type() {
    if (tof_sensor != OMV_TOF_NONE) {
        return mp_obj_new_int(tof_sensor);
    }
    mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("TOF sensor is not initialized"));
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_tof_type_obj, py_tof_type);

static mp_obj_t py_tof_width() {
    if (tof_sensor != OMV_TOF_NONE) {
        return mp_obj_new_int(tof_width);
    }
    mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("TOF sensor is not initialized"));
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_tof_width_obj, py_tof_width);

static mp_obj_t py_tof_height() {
    if (tof_sensor != OMV_TOF_NONE) {
        return mp_obj_new_int(tof_height);
    }
    mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("TOF sensor is not initialized"));
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_tof_height_obj, py_tof_height);

static mp_obj_t py_tof_refresh() {
    switch (tof_sensor) {
        #if OMV_TOF_VL53LX_ENABLE
        case OMV_TOF_VL53LX_ID:
            return mp_obj_new_int(15);
        #endif
        default:
            mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("TOF sensor is not initialized"));
    }
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_tof_refresh_obj, py_tof_refresh);

mp_obj_t py_tof_read_depth(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_hmirror, ARG_vflip, ARG_transpose, ARG_timeout };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_hmirror, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_bool = false } },
        { MP_QSTR_vflip, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_bool = false } },
        { MP_QSTR_transpose, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_bool = false } },
        { MP_QSTR_timeout, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_int = 200 } },
    };

    // Parse args.
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args, pos_args, kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    tof_transposed = args[ARG_transpose].u_bool;

    switch (tof_sensor) {
        #if OMV_TOF_VL53LX_ENABLE
        case OMV_TOF_VL53LX_ID: {
            size_t zones = OMV_TOF_VL53LX_WIDTH * OMV_TOF_VL53LX_HEIGHT;
            float *frame = uma_malloc(zones * sizeof(float), UMA_DTCM);
            uint8_t *status = uma_malloc(zones * sizeof(uint8_t), UMA_DTCM);
            tof_vl53lx_get_depth(&vl53lx_dev, frame, status, args[ARG_timeout].u_int);
            mp_obj_t result = tof_get_depth_obj(OMV_TOF_VL53LX_WIDTH, OMV_TOF_VL53LX_HEIGHT, frame, status,
                                                !args[ARG_hmirror].u_bool, args[ARG_vflip].u_bool,
                                                args[ARG_transpose].u_bool, true);
            uma_free(status);
            uma_free(frame);
            return result;
        }
        #endif
        default:
            mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("TOF sensor is not initialized"));
    }

    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_tof_read_depth_obj, 0, py_tof_read_depth);

mp_obj_t py_tof_draw_depth(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum {
        ARG_status, ARG_x, ARG_y, ARG_x_scale, ARG_y_scale, ARG_roi, ARG_channel, ARG_alpha,
        ARG_color_palette, ARG_alpha_palette, ARG_hint, ARG_scale
    };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_status, MP_ARG_OBJ | MP_ARG_KW_ONLY, {.u_rom_obj = MP_ROM_NONE} },
        { MP_QSTR_x, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_int = 0 } },
        { MP_QSTR_y, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_int = 0 } },
        { MP_QSTR_x_scale, MP_ARG_OBJ | MP_ARG_KW_ONLY, {.u_rom_obj = MP_ROM_NONE} },
        { MP_QSTR_y_scale, MP_ARG_OBJ | MP_ARG_KW_ONLY, {.u_rom_obj = MP_ROM_NONE} },
        { MP_QSTR_roi, MP_ARG_OBJ | MP_ARG_KW_ONLY, {.u_rom_obj = MP_ROM_NONE} },
        { MP_QSTR_rgb_channel, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_int = -1 } },
        { MP_QSTR_alpha, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_int = 255 } },
        { MP_QSTR_color_palette, MP_ARG_OBJ | MP_ARG_KW_ONLY, {.u_rom_obj = MP_ROM_INT(COLOR_PALETTE_DEPTH)} },
        { MP_QSTR_alpha_palette, MP_ARG_OBJ | MP_ARG_KW_ONLY, {.u_rom_obj = MP_ROM_NONE} },
        { MP_QSTR_hint, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_int = 0 } },
        { MP_QSTR_scale, MP_ARG_OBJ | MP_ARG_KW_ONLY, {.u_rom_obj = MP_ROM_NONE} },
    };

    // Parse args.
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 2, pos_args + 2, kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    // Sanity checks
    if (tof_sensor == OMV_TOF_NONE) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("TOF sensor is not initialized"));
    }

    if (args[ARG_channel].u_int < -1 || args[ARG_channel].u_int > 2) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("RGB channel can be 0, 1, or 2"));
    }

    if (args[ARG_alpha].u_int < 0 || args[ARG_alpha].u_int > 255) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("Alpha ranges between 0 and 255"));
    }

    image_t src_img = {
        .w = tof_transposed ? tof_height : tof_width,
        .h = tof_transposed ? tof_width : tof_height,
        .pixfmt = PIXFORMAT_GRAYSCALE,
        //.data is allocated later.
    };

    image_t *dst_img = py_helper_arg_to_image(pos_args[0], ARG_IMAGE_MUTABLE);

    size_t zones = src_img.w * src_img.h;
    mp_obj_t *depth_array;
    mp_obj_get_array_fixed_n(pos_args[1], zones, &depth_array);

    // Optional per-zone target status from read_depth(). Zones without a valid target are drawn
    // as 0 and left out of the auto-scale.
    const uint8_t *status = NULL;
    if (args[ARG_status].u_obj != mp_const_none) {
        mp_buffer_info_t bufinfo;
        mp_get_buffer_raise(args[ARG_status].u_obj, &bufinfo, MP_BUFFER_READ);
        if (bufinfo.len != zones) {
            mp_raise_msg(&mp_type_ValueError, MP_ERROR_TEXT("Status size does not match the depth map"));
        }
        status = bufinfo.buf;
    }

    rectangle_t roi = py_helper_arg_to_roi(args[ARG_roi].u_obj, &src_img);

    float x_scale = 1.0f;
    float y_scale = 1.0f;
    py_helper_arg_to_scale(args[ARG_x_scale].u_obj, args[ARG_y_scale].u_obj, &x_scale, &y_scale);

    float min = FLT_MAX;
    float max = -FLT_MAX;
    if (status && (args[ARG_scale].u_obj == mp_const_none)) {
        float *depth = uma_malloc(zones * sizeof(float), UMA_DTCM);
        for (size_t i = 0; i < zones; i++) {
            depth[i] = mp_obj_get_float_to_f(depth_array[i]);
        }
        tof_get_min_max(depth, status, zones, &min, &max);
        uma_free(depth);
    } else {
        py_helper_arg_to_minmax(args[ARG_scale].u_obj, &min, &max, depth_array, zones);
    }

    const uint16_t *color_palette = py_helper_arg_to_palette(args[ARG_color_palette].u_obj, PIXFORMAT_RGB565);
    const uint8_t *alpha_palette = py_helper_arg_to_palette(args[ARG_alpha_palette].u_obj, PIXFORMAT_GRAYSCALE);

    src_img.data = uma_malloc(zones * sizeof(uint8_t), UMA_DTCM);
    tof_fill_image_float_obj(&src_img, depth_array, status, min, max);

    imlib_draw_image(dst_img, &src_img, args[ARG_x].u_int, args[ARG_y].u_int, x_scale, y_scale, &roi,
                     args[ARG_channel].u_int, args[ARG_alpha].u_int, color_palette, alpha_palette,
                     args[ARG_hint].u_int, NULL, NULL, NULL, NULL);

    uma_free(src_img.data);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_tof_draw_depth_obj, 2, py_tof_draw_depth);

mp_obj_t py_tof_snapshot(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum {
        ARG_hmirror, ARG_vflip, ARG_transpose, ARG_x_scale, ARG_y_scale, ARG_roi, ARG_channel,
        ARG_alpha, ARG_color_palette, ARG_alpha_palette, ARG_hint, ARG_scale, ARG_pixformat,
        ARG_copy_to_fb, ARG_timeout
    };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_hmirror, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_bool = false } },
        { MP_QSTR_vflip, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_bool = false } },
        { MP_QSTR_transpose, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_bool = false } },
        { MP_QSTR_x_scale, MP_ARG_OBJ | MP_ARG_KW_ONLY, {.u_rom_obj = MP_ROM_NONE} },
        { MP_QSTR_y_scale, MP_ARG_OBJ | MP_ARG_KW_ONLY, {.u_rom_obj = MP_ROM_NONE} },
        { MP_QSTR_roi, MP_ARG_OBJ | MP_ARG_KW_ONLY, {.u_rom_obj = MP_ROM_NONE} },
        { MP_QSTR_rgb_channel, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_int = -1 } },
        { MP_QSTR_alpha, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_int = 255 } },
        { MP_QSTR_color_palette, MP_ARG_OBJ | MP_ARG_KW_ONLY, {.u_rom_obj = MP_ROM_INT(COLOR_PALETTE_DEPTH)} },
        { MP_QSTR_alpha_palette, MP_ARG_OBJ | MP_ARG_KW_ONLY, {.u_rom_obj = MP_ROM_NONE} },
        { MP_QSTR_hint, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_int = 0 } },
        { MP_QSTR_scale, MP_ARG_OBJ | MP_ARG_KW_ONLY, {.u_rom_obj = MP_ROM_NONE} },
        { MP_QSTR_pixformat, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_int = PIXFORMAT_RGB565 } },
        { MP_QSTR_copy_to_fb, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_bool = false } },
        { MP_QSTR_timeout, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_int = 200 } },
    };

    // Parse args.
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args, pos_args, kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    // Sanity checks
    if (args[ARG_channel].u_int < -1 || args[ARG_channel].u_int > 2) {
        mp_raise_msg(&mp_type_ValueError, MP_ERROR_TEXT("RGB channel can be 0, 1, or 2"));
    }

    if (args[ARG_alpha].u_int < 0 || args[ARG_alpha].u_int > 255) {
        mp_raise_msg(&mp_type_ValueError, MP_ERROR_TEXT("Alpha ranges between 0 and 255"));
    }

    if ((args[ARG_pixformat].u_int != PIXFORMAT_GRAYSCALE) && (args[ARG_pixformat].u_int != PIXFORMAT_RGB565)) {
        mp_raise_msg(&mp_type_ValueError, MP_ERROR_TEXT("Invalid pixformat"));
    }

    image_t src_img = {
        .w = args[ARG_transpose].u_bool ? tof_height : tof_width,
        .h = args[ARG_transpose].u_bool ? tof_width : tof_height,
        .pixfmt = PIXFORMAT_GRAYSCALE,
        //.data is allocated later.
    };

    rectangle_t roi = py_helper_arg_to_roi(args[ARG_roi].u_obj, &src_img);

    float x_scale = 1.0f;
    float y_scale = 1.0f;
    py_helper_arg_to_scale(args[ARG_x_scale].u_obj, args[ARG_y_scale].u_obj, &x_scale, &y_scale);

    image_t dst_img = {
        .w = fast_floorf(roi.w * x_scale),
        .h = fast_floorf(roi.h * y_scale),
        .pixfmt = args[ARG_pixformat].u_int,
    };
    if (args[ARG_copy_to_fb].u_bool) {
        py_helper_set_to_framebuffer(&dst_img);
    } else {
        image_alloc(&dst_img, image_size(&dst_img));
    }

    float min = FLT_MAX;
    float max = -FLT_MAX;
    py_helper_arg_to_minmax(args[ARG_scale].u_obj, &min, &max, NULL, 0);

    const uint16_t *color_palette = py_helper_arg_to_palette(args[ARG_color_palette].u_obj, PIXFORMAT_RGB565);
    const uint8_t *alpha_palette = py_helper_arg_to_palette(args[ARG_alpha_palette].u_obj, PIXFORMAT_GRAYSCALE);

    // Allocate source image data.
    src_img.data = uma_malloc(src_img.w * src_img.h * sizeof(uint8_t), UMA_DTCM);

    switch (tof_sensor) {
        #if OMV_TOF_VL53LX_ENABLE
        case OMV_TOF_VL53LX_ID: {
            size_t zones = OMV_TOF_VL53LX_WIDTH * OMV_TOF_VL53LX_HEIGHT;
            float *frame = uma_malloc(zones * sizeof(float), UMA_DTCM);
            uint8_t *status = uma_malloc(zones * sizeof(uint8_t), UMA_DTCM);
            tof_vl53lx_get_depth(&vl53lx_dev, frame, status, args[ARG_timeout].u_int);
            if (args[ARG_scale].u_obj == mp_const_none) {
                tof_get_min_max(frame, status, zones, &min, &max);
            }
            // Zones without a valid target clamp to the scale minimum and render as 0.
            for (size_t i = 0; i < zones; i++) {
                if (!tof_zone_valid(status[i])) {
                    frame[i] = -FLT_MAX;
                }
            }
            imlib_fill_image_from_float(&src_img, OMV_TOF_VL53LX_WIDTH, OMV_TOF_VL53LX_HEIGHT,
                                        frame, min, max,
                                        !args[ARG_hmirror].u_bool, args[ARG_vflip].u_bool,
                                        args[ARG_transpose].u_bool, true);
            uma_free(status);
            uma_free(frame);
            break;
        }
        #endif
        default:
            mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("TOF sensor is not initialized"));
    }

    imlib_draw_image(&dst_img, &src_img, 0, 0, x_scale, y_scale, &roi,
                     args[ARG_channel].u_int, args[ARG_alpha].u_int, color_palette, alpha_palette,
                     (args[ARG_hint].u_int & (~IMAGE_HINT_CENTER)) | IMAGE_HINT_BLACK_BACKGROUND,
                     NULL, NULL, NULL, NULL);

    uma_free(src_img.data);

    return py_image_from_struct(&dst_img);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_tof_snapshot_obj, 0, py_tof_snapshot);

static mp_obj_t py_tof_data_ready() {
    switch (tof_sensor) {
        #if OMV_TOF_VL53LX_ENABLE
        case OMV_TOF_VL53LX_ID:
            return mp_obj_new_bool(tof_vl53lx_data_ready(&vl53lx_dev, &vl53lx_frame_pending));
        #endif
        default:
            mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("TOF sensor is not initialized"));
    }
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_tof_data_ready_obj, py_tof_data_ready);

#if OMV_TOF_VL53LX_ENABLE
// ---------------------------------------------------------------------------
// External arrays: tof.TOF(bus, address=0x52, speed=I2C_SPEED_FULL, fps=15)
//
// The built-in sensor above is a compile-time singleton on OMV_TOF_I2C_ID. The
// ULD itself is instance-based -- every call takes its own configuration struct
// -- so extra parts on a user bus need only a struct of their own, a shared bus
// handle, and an address. Nothing here touches the built-in part's power or
// reset pin: an external part's XSHUT is a user GPIO, driven from Python for the
// re-addressing sequence (hold every part in reset, release one, construct it at
// 0x52, set_address(new), repeat). read_depth() returns the same
// (depth, min, max, status) tuple as the module function.
//
// Addresses are 8-bit, as everywhere else in this module (0x52 is the part's
// default); omv_i2c shifts them itself.
// ---------------------------------------------------------------------------
#define OMV_TOF_EXT_MAX_BUS     (8)

static omv_i2c_t ext_bus[OMV_TOF_EXT_MAX_BUS];
static uint8_t ext_bus_refs[OMV_TOF_EXT_MAX_BUS];

// omv_i2c_init reprograms the peripheral and omv_i2c_deinit on ANY handle takes
// it down for every user, so all instances on one bus share one handle and the
// last one out closes it.
static omv_i2c_t *ext_bus_acquire(uint32_t bus_id, uint32_t speed) {
    if (bus_id >= OMV_TOF_EXT_MAX_BUS) {
        mp_raise_msg(&mp_type_ValueError, MP_ERROR_TEXT("Invalid I2C bus"));
    }
    if (ext_bus_refs[bus_id] == 0) {
        if (omv_i2c_init(&ext_bus[bus_id], bus_id, speed) != 0) {
            mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("I2C bus init failed"));
        }
    } else if (ext_bus[bus_id].speed != speed) {
        mp_raise_msg(&mp_type_ValueError, MP_ERROR_TEXT("I2C bus is open at a different speed"));
    }
    ext_bus_refs[bus_id]++;
    return &ext_bus[bus_id];
}

static void ext_bus_release(uint32_t bus_id) {
    if (bus_id < OMV_TOF_EXT_MAX_BUS && ext_bus_refs[bus_id] > 0) {
        if (--ext_bus_refs[bus_id] == 0) {
            omv_i2c_deinit(&ext_bus[bus_id]);
        }
    }
}

typedef struct _py_tof_obj_t {
    mp_obj_base_t base;
    vl53lx_dev_t dev;
    int bus_id;
    int fps;
    bool running;
    bool pending;
} py_tof_obj_t;

extern const mp_obj_type_t py_tof_TOF_type;

static py_tof_obj_t *py_tof_TOF_self(mp_obj_t self_in) {
    py_tof_obj_t *self = MP_OBJ_TO_PTR(self_in);
    if (!self->running) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("TOF instance is deinitialized"));
    }
    return self;
}

// The external counterpart of tof_vl53lx_recover(): the bus is shared with the
// other instances, so it is clocked free rather than torn down, and the part is
// restarted at its own frame rate rather than power-cycled.
static int tof_vl53lx_ext_recover(py_tof_obj_t *self) {
    self->pending = false;
    omv_i2c_pulse_scl(self->dev.platform.bus);
    return tof_vl53lx_start_fps(&self->dev, self->fps);
}

static mp_obj_t py_tof_TOF_make_new(const mp_obj_type_t *type, size_t n_args, size_t n_kw, const mp_obj_t *all_args) {
    enum { ARG_bus, ARG_address, ARG_speed, ARG_fps };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_bus, MP_ARG_REQUIRED | MP_ARG_INT, {.u_int = 0 } },
        { MP_QSTR_address, MP_ARG_INT, {.u_int = OMV_TOF_VL53LX_ADDR } },
        { MP_QSTR_speed, MP_ARG_INT | MP_ARG_KW_ONLY, {.u_int = OMV_I2C_SPEED_FULL } },
        { MP_QSTR_fps, MP_ARG_INT | MP_ARG_KW_ONLY, {.u_int = 15 } },
    };

    // Parse args.
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all_kw_array(n_args, n_kw, all_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    int address = args[ARG_address].u_int;
    if (address < 0x02 || address > 0xFE || (address & 1)) {
        mp_raise_msg(&mp_type_ValueError, MP_ERROR_TEXT("Address must be an even 8-bit I2C address"));
    }
    int fps = args[ARG_fps].u_int;
    if (fps < 1 || fps > 15) {
        mp_raise_msg(&mp_type_ValueError, MP_ERROR_TEXT("fps must be 1..15 at 8x8"));
    }
    int speed = args[ARG_speed].u_int;
    if (speed < OMV_I2C_SPEED_STANDARD || speed > OMV_I2C_SPEED_FAST) {
        mp_raise_msg(&mp_type_ValueError, MP_ERROR_TEXT("Invalid I2C speed"));
    }

    py_tof_obj_t *self = mp_obj_malloc_with_finaliser(py_tof_obj_t, &py_tof_TOF_type);
    memset(&self->dev, 0, sizeof(self->dev));
    self->bus_id = args[ARG_bus].u_int;
    self->fps = fps;
    self->running = false;
    self->pending = false;
    self->dev.platform.bus = ext_bus_acquire(self->bus_id, speed);
    self->dev.platform.address = address;

    // vl53lx_init uploads the part's ~86 KB firmware over the bus: about 2 s at
    // 400 kHz, 1 s at 1 MHz, per part.
    if (tof_vl53lx_start_fps(&self->dev, fps) != 0 && tof_vl53lx_ext_recover(self) != 0) {
        ext_bus_release(self->bus_id);
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("Failed to init the VL53LX at this address"));
    }
    self->running = true;
    return MP_OBJ_FROM_PTR(self);
}

static mp_obj_t py_tof_TOF_deinit(mp_obj_t self_in) {
    py_tof_obj_t *self = MP_OBJ_TO_PTR(self_in);
    if (self->running) {
        vl53lx_stop_ranging(&self->dev);
        ext_bus_release(self->bus_id);
        self->running = false;
        self->pending = false;
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_tof_TOF_deinit_obj, py_tof_TOF_deinit);

static mp_obj_t py_tof_TOF_data_ready(mp_obj_t self_in) {
    py_tof_obj_t *self = py_tof_TOF_self(self_in);
    return mp_obj_new_bool(tof_vl53lx_data_ready(&self->dev, &self->pending));
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_tof_TOF_data_ready_obj, py_tof_TOF_data_ready);

static mp_obj_t py_tof_TOF_read_depth(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_hmirror, ARG_vflip, ARG_transpose, ARG_timeout };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_hmirror, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_bool = false } },
        { MP_QSTR_vflip, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_bool = false } },
        { MP_QSTR_transpose, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_bool = false } },
        { MP_QSTR_timeout, MP_ARG_INT | MP_ARG_KW_ONLY,  {.u_int = 200 } },
    };

    // Parse args.
    py_tof_obj_t *self = py_tof_TOF_self(pos_args[0]);
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, pos_args + 1, kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    size_t zones = OMV_TOF_VL53LX_WIDTH * OMV_TOF_VL53LX_HEIGHT;
    float *frame = uma_malloc(zones * sizeof(float), UMA_DTCM);
    uint8_t *status = uma_malloc(zones * sizeof(uint8_t), UMA_DTCM);
    if (tof_vl53lx_read_frame(&self->dev, &self->pending, frame, status, args[ARG_timeout].u_int) != 0) {
        uma_free(status);
        uma_free(frame);
        tof_vl53lx_ext_recover(self);
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("VL53LX ranging failed"));
    }
    mp_obj_t result = tof_get_depth_obj(OMV_TOF_VL53LX_WIDTH, OMV_TOF_VL53LX_HEIGHT, frame, status,
                                        !args[ARG_hmirror].u_bool, args[ARG_vflip].u_bool,
                                        args[ARG_transpose].u_bool, true);
    uma_free(status);
    uma_free(frame);
    return result;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_tof_TOF_read_depth_obj, 1, py_tof_TOF_read_depth);

static mp_obj_t py_tof_TOF_set_address(mp_obj_t self_in, mp_obj_t address_in) {
    py_tof_obj_t *self = py_tof_TOF_self(self_in);
    int address = mp_obj_get_int(address_in);
    if (address < 0x02 || address > 0xFE || (address & 1)) {
        mp_raise_msg(&mp_type_ValueError, MP_ERROR_TEXT("Address must be an even 8-bit I2C address"));
    }
    // The ULD writes the new address to the part and updates its own
    // platform.address, so the next transfer already goes to the new one.
    if (vl53lx_set_i2c_address(&self->dev, address) != 0) {
        mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("VL53LX re-address failed"));
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(py_tof_TOF_set_address_obj, py_tof_TOF_set_address);

static mp_obj_t py_tof_TOF_address(mp_obj_t self_in) {
    return mp_obj_new_int(py_tof_TOF_self(self_in)->dev.platform.address);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_tof_TOF_address_obj, py_tof_TOF_address);

static mp_obj_t py_tof_TOF_width(mp_obj_t self_in) {
    py_tof_TOF_self(self_in);
    return mp_obj_new_int(OMV_TOF_VL53LX_WIDTH);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_tof_TOF_width_obj, py_tof_TOF_width);

static mp_obj_t py_tof_TOF_height(mp_obj_t self_in) {
    py_tof_TOF_self(self_in);
    return mp_obj_new_int(OMV_TOF_VL53LX_HEIGHT);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_tof_TOF_height_obj, py_tof_TOF_height);

static mp_obj_t py_tof_TOF_refresh(mp_obj_t self_in) {
    return mp_obj_new_int(py_tof_TOF_self(self_in)->fps);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_tof_TOF_refresh_obj, py_tof_TOF_refresh);

static const mp_rom_map_elem_t py_tof_TOF_locals_dict_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),            MP_ROM_QSTR(MP_QSTR_TOF) },
    { MP_ROM_QSTR(MP_QSTR___del__),             MP_ROM_PTR(&py_tof_TOF_deinit_obj) },
    { MP_ROM_QSTR(MP_QSTR_deinit),              MP_ROM_PTR(&py_tof_TOF_deinit_obj) },
    { MP_ROM_QSTR(MP_QSTR_data_ready),          MP_ROM_PTR(&py_tof_TOF_data_ready_obj) },
    { MP_ROM_QSTR(MP_QSTR_read_depth),          MP_ROM_PTR(&py_tof_TOF_read_depth_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_address),         MP_ROM_PTR(&py_tof_TOF_set_address_obj) },
    { MP_ROM_QSTR(MP_QSTR_address),             MP_ROM_PTR(&py_tof_TOF_address_obj) },
    { MP_ROM_QSTR(MP_QSTR_width),               MP_ROM_PTR(&py_tof_TOF_width_obj) },
    { MP_ROM_QSTR(MP_QSTR_height),              MP_ROM_PTR(&py_tof_TOF_height_obj) },
    { MP_ROM_QSTR(MP_QSTR_refresh),             MP_ROM_PTR(&py_tof_TOF_refresh_obj) },
};
static MP_DEFINE_CONST_DICT(py_tof_TOF_locals_dict, py_tof_TOF_locals_dict_table);

MP_DEFINE_CONST_OBJ_TYPE(
    py_tof_TOF_type,
    MP_QSTR_TOF,
    MP_TYPE_FLAG_NONE,
    make_new, py_tof_TOF_make_new,
    locals_dict, &py_tof_TOF_locals_dict
    );
#endif // OMV_TOF_VL53LX_ENABLE

static const mp_rom_map_elem_t globals_dict_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),            MP_ROM_QSTR(MP_QSTR_tof) },
    #if OMV_TOF_VL53LX_ENABLE
    { MP_ROM_QSTR(MP_QSTR_TOF_VL53LX),          MP_ROM_INT(OMV_TOF_VL53LX_ID) },
    #endif
    { MP_ROM_QSTR(MP_QSTR_init),                MP_ROM_PTR(&py_tof_init_obj) },
    { MP_ROM_QSTR(MP_QSTR_reset),               MP_ROM_PTR(&py_tof_reset_obj) },
    { MP_ROM_QSTR(MP_QSTR_deinit),              MP_ROM_PTR(&py_tof_deinit_obj) },
    { MP_ROM_QSTR(MP_QSTR_type),                MP_ROM_PTR(&py_tof_type_obj) },
    { MP_ROM_QSTR(MP_QSTR_width),               MP_ROM_PTR(&py_tof_width_obj) },
    { MP_ROM_QSTR(MP_QSTR_height),              MP_ROM_PTR(&py_tof_height_obj) },
    { MP_ROM_QSTR(MP_QSTR_refresh),             MP_ROM_PTR(&py_tof_refresh_obj) },
    { MP_ROM_QSTR(MP_QSTR_data_ready),          MP_ROM_PTR(&py_tof_data_ready_obj) },
    { MP_ROM_QSTR(MP_QSTR_read_depth),          MP_ROM_PTR(&py_tof_read_depth_obj) },
    { MP_ROM_QSTR(MP_QSTR_draw_depth),          MP_ROM_PTR(&py_tof_draw_depth_obj) },
    { MP_ROM_QSTR(MP_QSTR_snapshot),            MP_ROM_PTR(&py_tof_snapshot_obj) },
    #if OMV_TOF_VL53LX_ENABLE
    // External VL53LX arrays on a user bus; see py_tof_TOF_make_new.
    { MP_ROM_QSTR(MP_QSTR_TOF),                 MP_ROM_PTR(&py_tof_TOF_type) },
    { MP_ROM_QSTR(MP_QSTR_I2C_SPEED_STANDARD),  MP_ROM_INT(OMV_I2C_SPEED_STANDARD) },
    { MP_ROM_QSTR(MP_QSTR_I2C_SPEED_FULL),      MP_ROM_INT(OMV_I2C_SPEED_FULL) },
    { MP_ROM_QSTR(MP_QSTR_I2C_SPEED_FAST),      MP_ROM_INT(OMV_I2C_SPEED_FAST) },
    #endif
};

static MP_DEFINE_CONST_DICT(globals_dict, globals_dict_table);

const mp_obj_module_t tof_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_t) &globals_dict,
};

MP_REGISTER_MODULE(MP_QSTR_tof, tof_module);
#endif
