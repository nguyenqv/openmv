/*
 * SPDX-License-Identifier: MIT
 *
 * Copyright (C) 2013-2025 OpenMV, LLC.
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
 * The VL53L5CX / VL53L8CX helpers of py_tof.c, written once.
 *
 * The two parts have separate ULDs with the same API under different names,
 * and separate configuration structs. py_tof.c includes this file once per
 * enabled driver with
 *
 *     TOF_LC   the ULD's function prefix   (vl53l5cx or vl53l8cx)
 *     TOF_UC   its type / constant prefix  (VL53L5CX or VL53L8CX)
 *
 * and gets tof_<TOF_LC>_start_fps() and so on, plus tof_<TOF_LC>_ops, the
 * table an external tof.TOF instance dispatches through. A build may carry
 * both: the built-in part is one or the other at compile time, an external
 * part is whichever answers at its address.
 *
 * No include guard, on purpose.
 */
#define TOF_CAT_(a, b)      a##b
#define TOF_CAT(a, b)       TOF_CAT_(a, b)
#define TOF_ULD(name)       TOF_CAT(TOF_LC, name)                   // vl53l5cx_init
#define TOF_ULD_K(name)     TOF_CAT(TOF_UC, name)                   // VL53L5CX_Configuration
#define TOF_FN(name)        TOF_CAT(TOF_CAT(tof_, TOF_LC), name)    // tof_vl53l5cx_start_fps
#define TOF_STR_(x)         #x
#define TOF_STR(x)          TOF_STR_(x)

typedef TOF_ULD_K(_Configuration) TOF_FN(_dev_t);

static void TOF_FN(_bind) (void *dev_in, omv_i2c_t *bus, int address) {
    TOF_FN(_dev_t) * dev = dev_in;
    memset(dev, 0, sizeof(*dev));
    dev->platform.bus = bus;
    dev->platform.address = address;
}

// Whether THIS part answers at the address: the device and revision ids differ
// between the two parts, so each ULD turns the other's down.
static bool TOF_FN(_alive) (void *dev_in) {
    uint8_t is_alive = 0;
    return TOF_ULD(_is_alive) (dev_in, &is_alive) == 0 && is_alive;
}

static int TOF_FN(_start_fps) (void *dev_in, int fps) {
    TOF_FN(_dev_t) * dev = dev_in;

    // Wait for the sensor to come up after a power-cycle and check its device ID.
    for (mp_uint_t start = mp_hal_ticks_ms(); ; mp_hal_delay_ms(5)) {
        if (TOF_FN(_alive) (dev)) {
            break;
        }
        if ((mp_hal_ticks_ms() - start) >= 100) {
            return -1;
        }
    }

    // Load the firmware and initialize the sensor.
    if (TOF_ULD(_init) (dev) != 0) {
        return -1;
    }

    // Set resolution (number of zones).
    // NOTE: This function must be called before updating the ranging frequency.
    if (TOF_ULD(_set_resolution) (dev, TOF_ULD_K(_RESOLUTION_8X8)) != 0) {
        return -1;
    }

    // Set ranging frequency (FPS).
    // For 4x4 the allowed ranging frequency range is 1 -> 60.
    // For 8x8 the allowed ranging frequency range is 1 -> 15.
    if (TOF_ULD(_set_ranging_frequency_hz) (dev, fps) != 0) {
        return -1;
    }

    // Set ranging mode to continuous:
    // The device continuously grabs frames with the set ranging frequency.
    // Maximum ranging depth and ambient immunity are better.
    // This mode is advised for fast ranging measurements or high performances.
    if (TOF_ULD(_set_ranging_mode) (dev, TOF_ULD_K(_RANGING_MODE_CONTINUOUS)) != 0) {
        return -1;
    }

    if (TOF_ULD(_set_sharpener_percent) (dev, 50) != 0) {
        return -1;
    }

    // Start ranging.
    if (TOF_ULD(_start_ranging) (dev) != 0) {
        return -1;
    }
    mp_hal_delay_ms(10);

    return 0;
}

// One valid frame into frame/status, or -1 if the part timed out or kept returning
// corrupted frames. Does not recover the part; the caller knows how.
static int TOF_FN(_read_frame) (void *dev_in, bool *pending, float *frame, uint8_t *status, int timeout) {
    TOF_FN(_dev_t) * dev = dev_in;
    // Note depending on the config in platform.h, this struct can be too big to alloc on the stack.
    TOF_ULD_K(_ResultsData) ranging_data;

    // The sensor's output buffer is not double-buffered, so a read that overlaps the sensor's
    // update of it comes back with mismatching header/footer ids (a corrupted frame). The read
    // then retries with the next frame, which starts right after an update and does not overlap.
    for (int retry = 0; ; retry++) {
        uint8_t frame_ready = 0;

        // Wait for a new frame, unless data_ready() already saw one. GO2 errors (non-zero
        // status) are transient, keep polling.
        for (mp_uint_t start = mp_hal_ticks_ms(); !*pending; mp_hal_delay_ms(1)) {
            if (TOF_ULD(_check_data_ready) (dev, &frame_ready) == 0 && frame_ready) {
                break;
            }

            if ((timeout > 0) && (mp_hal_ticks_ms() - start) >= timeout) {
                return -1;
            }
        }
        *pending = false;

        if (TOF_ULD(_get_ranging_data) (dev, &ranging_data) == 0) {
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

// Non-blocking: whether a frame is waiting. False on a transient GO2 error, as the
// read loop above treats those.
static bool TOF_FN(_data_ready) (void *dev_in, bool *pending) {
    uint8_t frame_ready = 0;
    if (!*pending && TOF_ULD(_check_data_ready) (dev_in, &frame_ready) == 0 && frame_ready) {
        *pending = true;
    }
    return *pending;
}

static int TOF_FN(_stop) (void *dev_in) {
    return TOF_ULD(_stop_ranging) (dev_in);
}

// The ULD writes the new address to the part and updates its own
// platform.address, so the next transfer already goes to the new one.
static int TOF_FN(_set_address) (void *dev_in, int address) {
    return TOF_ULD(_set_i2c_address) (dev_in, address);
}

static const tof_vl53lx_ops_t TOF_FN(_ops) = {
    .name = TOF_STR(TOF_UC),
    .bind = TOF_FN(_bind),
    .alive = TOF_FN(_alive),
    .start_fps = TOF_FN(_start_fps),
    .read_frame = TOF_FN(_read_frame),
    .data_ready = TOF_FN(_data_ready),
    .stop = TOF_FN(_stop),
    .set_address = TOF_FN(_set_address),
};

#undef TOF_CAT_
#undef TOF_CAT
#undef TOF_ULD
#undef TOF_ULD_K
#undef TOF_FN
#undef TOF_STR_
#undef TOF_STR
#undef TOF_LC
#undef TOF_UC
