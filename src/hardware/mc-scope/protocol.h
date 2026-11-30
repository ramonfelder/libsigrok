/*
 * This file is part of the libsigrok project.
 *
 * Copyright (C) 2020 Ramon Felder <ramon.felder@afag.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef LIBSIGROK_HARDWARE_MC_SCOPE_PROTOCOL_H
#define LIBSIGROK_HARDWARE_MC_SCOPE_PROTOCOL_H

#include <stdint.h>
#include <glib.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"

#define LOG_PREFIX "mc-scope"

#define NUM_RECORDS                 (20000)
#define BYTES_PER_RECORD_RAW        (2 + 16 * 5) // 2 header bytes + 16 channels with 5 bytes each
#define BYTES_PER_ANALOG_RECORD_SR  (16 * 4)     // 16 channels * 4 bytes per channel
#define BYTES_PER_LOGIC_RECORD_SR   (5)          // 32 normal + 1 status logic channel = 33 logic channel = 33 bits = rounded 5 bytes
#define DATA_BUF_RAW_SIZE           ((NUM_RECORDS) * (BYTES_PER_RECORD_RAW))
#define ANALOG_SAMPLE_BUF_SIZE      ((NUM_RECORDS) * (BYTES_PER_ANALOG_RECORD_SR))
#define LOGIC_SAMPLE_BUF_SIZE       ((NUM_RECORDS) * (BYTES_PER_LOGIC_RECORD_SR))


enum trigger_source {
    TRIGGER_SOURCE_FREE_RUN = 0,
    TRIGGER_SOURCE_SPI,
};

struct ftdi_chip_desc
{
    uint16_t vendor;
    uint16_t product;
    char *analog_channels[32];
    char *logic_channels[];
};

struct dev_context
{
    struct ftdi_context *ftdic;
    const struct ftdi_chip_desc *desc;

    uint64_t limit_samples;
    //uint64_t limit_msec;
    uint32_t cur_samplerate;
    uint8_t *data_buf;
    int32_t *analog_sample_buf;
    uint8_t *logic_sample_buf;
    uint64_t samples_sent;
    uint64_t bytes_received;
    enum trigger_source cfg_trigger_source;
    GSList *analog_channels;
};

SR_PRIV int mc_scope_receive_data(int fd, int revents, void *cb_data);
SR_PRIV int mc_scope_cmd(const struct sr_dev_inst *sdi, uint8_t cmd);

#endif
