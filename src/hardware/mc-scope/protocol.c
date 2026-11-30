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

/* -------------------------------------------------------------------------- */
/*  Header Files                                                              */
/* -------------------------------------------------------------------------- */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>

#include <config.h>
#include <ftdi.h>
#include "protocol.h"

/* -------------------------------------------------------------------------- */
/* Local function prototypes                                                  */
/* -------------------------------------------------------------------------- */

static void send_samples(struct sr_dev_inst *sdi);

/* -------------------------------------------------------------------------- */
/* Implementation                                                             */
/* -------------------------------------------------------------------------- */

static void send_samples(struct sr_dev_inst *sdi)
{
    struct sr_datafeed_packet packet;
    struct sr_datafeed_analog analog;
    struct sr_analog_encoding encoding;
    struct sr_analog_meaning meaning;
    struct sr_analog_spec spec;
    struct sr_datafeed_logic logic;
    struct dev_context *devc = sdi->priv;

    uint64_t samples_sent = 0;
    uint64_t samples_to_send = NUM_RECORDS;
    uint8_t status = 0;
    static uint8_t last_status = 0;

    if (devc->limit_samples)
    {
        uint64_t samples_remaining = devc->limit_samples - devc->samples_sent;
        if (samples_remaining < samples_to_send)
        {
            samples_to_send = samples_remaining;
        }
    }

    uint8_t *src = devc->data_buf;
    int32_t *analog_dest = devc->analog_sample_buf;
    uint8_t *logic_dest = devc->logic_sample_buf;

    while ((devc->bytes_received >= BYTES_PER_RECORD_RAW)
            && (samples_sent < samples_to_send))
    {
        // discard all data until first byte with start bit set
        // should normally only be necessary a the beginning of the very first
        // packet and after an error. After that, the packets should be properly aligned.


        while (((*src & 0x80) == 0) && devc->bytes_received)
        {
            src++;
            devc->bytes_received--;
        }

        // if still enough data for a full record, process it
        if (devc->bytes_received >= BYTES_PER_RECORD_RAW)
        {
            // the first byte is the status/counter
            status = *(src++) & 0x7F;

            // the second byte is ignored
            src++;

            // the following bytes contain the samples, starting at channel 0
            for (int i = 0; i < 16; i++)
            {
                *analog_dest  = (((int32_t) *(src++)) & 0x7F);
                *analog_dest |= (((int32_t) *(src++)) & 0x7F) << 7;
                *analog_dest |= (((int32_t) *(src++)) & 0x7F) << 14;
                *analog_dest |= (((int32_t) *(src++)) & 0x7F) << 21;
                *analog_dest |= (((int32_t) *(src++)) & 0x0F) << 28;

                // channel 13 is also decoded as 32 logic signals
                if(i == 13)
                {
                    memcpy(logic_dest, analog_dest, 4);
                    logic_dest += 4;
                }

                analog_dest++;
            }

            // okay if counter increments by one or this is the first sample
            if((status == ((last_status + 1) & 0x7F)) || (devc->samples_sent + samples_sent == 0))
            {
                *logic_dest++ = 0xFF;
            }
            // error if the counter does not increment by one
            else
            {
                *logic_dest++ = 0;
            }
            last_status = status;

            devc->bytes_received -= BYTES_PER_RECORD_RAW;
            samples_sent++;
        }
    }

    // If any data remaining at the end, move it to the beginning of the buffer.
    // The next USB transfer will be shorter by that amount.
    // Only necessary for the very first packet and after errors;
    // normally, packets should be properly aligned.
    if (devc->bytes_received > 0)
    {
        memmove(devc->data_buf, src, devc->bytes_received);
    }

    // The following parameters are not well documented
    // A look at the source code of sr_analog_to_float() might help

    sr_analog_init(&analog, &encoding, &meaning, &spec, 0);

    analog.data = devc->analog_sample_buf;
    analog.num_samples = samples_sent;

    analog.encoding->digits = 0; // number of digits after decimal (binary?) point
    analog.encoding->is_bigendian = FALSE;
    analog.encoding->is_digits_decimal = FALSE;
    analog.encoding->is_float = FALSE;
    analog.encoding->is_signed = TRUE;
    analog.encoding->offset.p = 0;
    analog.encoding->offset.q = 1;
    analog.encoding->scale.p = 1;
    analog.encoding->scale.q = 0x80000000;
    analog.encoding->unitsize = 4; // bytes per sample

    analog.meaning->channels = devc->analog_channels;
    analog.meaning->mq = SR_MQ_GAIN;
    analog.meaning->mqflags = 0;
    analog.meaning->unit = SR_UNIT_UNITLESS;

    analog.spec->spec_digits = 0; // digits after decimal point

    sr_spew("Sending %" PRIu64 " samples.", samples_sent);

    packet.type = SR_DF_ANALOG;
    packet.payload = &analog;

    sr_session_send(sdi, &packet);

    logic.length = samples_sent * BYTES_PER_LOGIC_RECORD_SR;
    logic.unitsize = BYTES_PER_LOGIC_RECORD_SR;
    logic.data = devc->logic_sample_buf;
    packet.type = SR_DF_LOGIC;
    packet.payload = &logic;
    sr_session_send(sdi, &packet);

    devc->samples_sent += samples_sent;
}

SR_PRIV int mc_scope_receive_data(int fd, int revents, void *cb_data)
{
    struct sr_dev_inst *sdi;
    struct dev_context *devc;
    int bytes_read;

    (void) fd;
    (void) revents;

    if (!(sdi = cb_data))
        return TRUE;
    if (!(devc = sdi->priv))
        return TRUE;
    if (!(revents == G_IO_IN || revents == 0))
        return TRUE;
    if (!devc->ftdic)
        return TRUE;

    // Get a buffer of data from USB. If some data is left over from the last
    // transfer, add it at the beginning and reduce the number of transfered bytes
    // by that amount.
    uint8_t *p = devc->data_buf + devc->bytes_received;

    // fill buffer max. to current level + 0.1s of additional samples (to limit time until read function returns);
    int32_t bufsize = devc->cur_samplerate * BYTES_PER_RECORD_RAW * 0.1 + devc->bytes_received;
    if(bufsize > DATA_BUF_RAW_SIZE)
    {
        bufsize = DATA_BUF_RAW_SIZE;
    }

    int32_t len = bufsize - devc->bytes_received;
    bytes_read = ftdi_read_data(devc->ftdic, p, len);

    /*
    struct ftdi_transfer_control *tc = ftdi_read_data_submit(devc->ftdic, p, len);
    if(NULL == tc)
    {
        sr_err("Failed to ftdi_read_data_submit: %s.", bytes_read, ftdi_get_error_string(devc->ftdic));
        sr_dev_acquisition_stop(sdi);
        return FALSE;
    }
    bytes_read = ftdi_transfer_data_done(tc);
    */

    if (bytes_read < 0)
    {
        sr_err("Failed to read " "" "FTDI data (%d): %s.", bytes_read,
                ftdi_get_error_string(devc->ftdic));
        sr_dev_acquisition_stop(sdi);
        return FALSE;
    }
    if (bytes_read == 0)
    {
        sr_spew("Received 0 bytes, nothing to do.");
        return TRUE;
    }
    sr_spew("Got some data.");
    devc->bytes_received += bytes_read;

    send_samples(sdi);

    // if number of samples reached, stop acquisition
    if (devc->limit_samples && (devc->samples_sent >= devc->limit_samples))
    {
        sr_info("Requested number of samples reached.");
        sr_dev_acquisition_stop(sdi);
    }

    return TRUE;
}

SR_PRIV int mc_scope_cmd(const struct sr_dev_inst *sdi, uint8_t cmd)
{
    struct dev_context *devc = sdi->priv;

    return ftdi_write_data(devc->ftdic, &cmd, 1);
}
