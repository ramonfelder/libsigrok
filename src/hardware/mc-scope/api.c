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

#define _DEFAULT_SOURCE
#include <unistd.h>
#include <config.h>
#include <ftdi.h>
#include <libusb.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"
#include "protocol.h"

static const uint32_t scanopts[] =
{
    SR_CONF_CONN,
};

static const uint32_t drvopts[] =
{
    SR_CONF_OSCILLOSCOPE,
    SR_CONF_LOGIC_ANALYZER,
};

static const uint32_t devopts[] =
{
    SR_CONF_CONTINUOUS,
    SR_CONF_LIMIT_SAMPLES       | SR_CONF_GET | SR_CONF_SET,
    //SR_CONF_LIMIT_MSEC          | SR_CONF_GET | SR_CONF_SET ,
    SR_CONF_SAMPLERATE          | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
    SR_CONF_CONN                | SR_CONF_GET,
    SR_CONF_TRIGGER_SOURCE      | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST
};

static const uint64_t samplerates[] =
{

    // free running
    SR_HZ(1),       //  1
    SR_HZ(2),       //  2
    SR_HZ(5),       //  3
    SR_HZ(10),      //  4
    SR_HZ(20),      //  5
    SR_HZ(50),      //  6
    SR_HZ(100),     //  7
    SR_HZ(200),     //  8
    SR_HZ(500),     //  9
    SR_KHZ(1),      // 10
    SR_KHZ(2),      // 11
    SR_KHZ(5),      // 12
    SR_KHZ(10),     // 13
    SR_KHZ(20),     // 14
    SR_KHZ(50),     // 15
    SR_KHZ(100),    // 16
    SR_KHZ(200),    // 17
    SR_KHZ(500),    // 18

    // SPI synchronous
    SR_HZ(9766),    // 31
    SR_HZ(19531),   // 32
    SR_HZ(39062),   // 33
    SR_HZ(78125),   // 34
};

// Samplerate to command conversion:
// If it's a free runing sampling rate:  use index in array "samplerates" + 1 as command
// If itj's an SPI synchronous sampling: restart counting. The first SPI synchronous sampling rate gets the command number defined below
static const uint64_t samplerate_first_spi =  SR_HZ(9766);
static const uint8_t samplerate_first_spi_command = 31;


#define INITIAL_SAMPLERATE       SR_HZ(78125)

static const char *trigger_sources[] = {
    [TRIGGER_SOURCE_FREE_RUN] = "Free Run",
    [TRIGGER_SOURCE_SPI] = "SPI",
};

typedef enum
{
    eCmd_STOP = 100,
    eCmd_RUN = 101,
    eCmd_ARM = 102,
    eCmd_FLUSH = 200,
} tCmd;

static const struct ftdi_chip_desc ft232desc =
{
    .vendor = 0x0403,
    .product = 0x6014,
    .analog_channels = {
        "Ch0" , "Ch1" , "Ch2" , "Ch3" , "Ch4" , "Ch5" , "Ch6" , "Ch7" ,
        "Ch8" , "Ch9" , "Ch10", "Ch11", "Ch12", "Ch13", "Ch14", "Ch15",
        NULL
    },
    .logic_channels = {
        "D0" , "D1" , "D2" , "D3" , "D4" , "D5" , "D6" , "D7" ,
        "D8" , "D9" , "D10", "D11", "D12", "D13", "D14", "D15",
        "D16", "D17", "D18", "D19", "D20", "D21", "D22", "D23",
        "D24", "D25", "D26", "D27", "D28", "D29", "D30", "D31",
        "Status",
        NULL
    }
};

static const struct ftdi_chip_desc *chip_descs[] =
{
    &ft232desc,
    NULL,
};

static uint8_t check_samplerate(uint64_t samplerate)
{
    uint8_t cmd = 1;
    for (uint8_t i = 0; i < sizeof(samplerates) / sizeof(samplerates[0]); i++)
    {
        // at start of SPI synchronous samples: restart command counter
        if (samplerates[i] == samplerate_first_spi)
        {
            cmd = samplerate_first_spi_command;
        }
        if (samplerates[i] == samplerate)
        {
            return cmd;
        }
        cmd++;
    }
    return 0;
}

static void scan_device(struct ftdi_context *ftdic, struct libusb_device *dev,
        GSList **devices)
{
    static const int usb_str_maxlen = 32;
    struct libusb_device_descriptor usb_desc;
    const struct ftdi_chip_desc *desc;
    struct dev_context *devc;
    char *vendor, *model, *serial_num;
    struct sr_dev_inst *sdi;
    struct sr_channel_group *cg;
    SR_PRIV struct sr_channel *ch;
    int rv;

    libusb_get_device_descriptor(dev, &usb_desc);

    desc = NULL;
    for (unsigned long i = 0; i < ARRAY_SIZE(chip_descs); i++)
    {
        desc = chip_descs[i];
        if (!desc)
            break;
        if (desc->vendor == usb_desc.idVendor
                && desc->product == usb_desc.idProduct)
            break;
    }

    if (!desc)
    {
        sr_spew("Unsupported FTDI device 0x%04x:0x%04x.", usb_desc.idVendor,
                usb_desc.idProduct);
        return;
    }

    devc = g_malloc0(sizeof(struct dev_context));

    /* Allocate memory for the incoming data. */
    devc->data_buf = g_malloc0(DATA_BUF_RAW_SIZE);
    devc->analog_sample_buf = g_malloc0(ANALOG_SAMPLE_BUF_SIZE);
    devc->logic_sample_buf = g_malloc0(LOGIC_SAMPLE_BUF_SIZE);

    devc->desc = desc;

    vendor = g_malloc(usb_str_maxlen);
    model = g_malloc(usb_str_maxlen);
    //memcpy(vendor, "MC Scope ", 10);
    serial_num = g_malloc(usb_str_maxlen);
    rv = ftdi_usb_get_strings(ftdic, dev, vendor, usb_str_maxlen, model, usb_str_maxlen, serial_num,
            usb_str_maxlen);
    switch (rv)
    {
    case 0:
        break;
    /* ftdi_usb_get_strings() fails on first miss, hence fall through. */
    case -7:
        sr_dbg("The device lacks a manufacturer descriptor.");
        g_snprintf(vendor, usb_str_maxlen, "Generic");
        /* FALLTHROUGH  */
    case -8:
        sr_dbg("The device lacks a product descriptor.");
        switch (usb_desc.idProduct) {
        case 0x6001:
            g_snprintf(model, usb_str_maxlen, "FT232R");
            break;
        case 0x6010:
            g_snprintf(model, usb_str_maxlen, "FT2232H");
            break;
        case 0x6011:
            g_snprintf(model, usb_str_maxlen, "FT4232H");
            break;
        case 0x6014:
            g_snprintf(model, usb_str_maxlen, "FT232H");
            break;
        case 0x8a98:
            g_snprintf(model, usb_str_maxlen, "FT2232H-TUMPA");
            break;
        default:
            g_snprintf(model, usb_str_maxlen, "Unknown");
            break;
        }
        /* FALLTHROUGH */
    case -9:
        sr_dbg("The device lacks a serial number.");
        g_free(serial_num);
        serial_num = NULL;
        break;
    default:
        sr_err("Failed to get the FTDI strings: %d", rv);
        goto err_free_strings;
    }
    sr_dbg("Found an FTDI device: %s.", model);

    sdi = g_malloc0(sizeof(struct sr_dev_inst));
    sdi->status = SR_ST_INACTIVE;
    sdi->vendor = vendor;
    sdi->model = model;
    sdi->serial_num = serial_num;
    sdi->priv = devc;
    sdi->connection_id = g_strdup_printf("d:%u/%u", libusb_get_bus_number(dev),
            libusb_get_device_address(dev));

    // Analog channels
    int index = 1000;
    cg = g_malloc0(sizeof(struct sr_channel_group));
    cg->name = g_strdup("Analog");
    for (char *const*chan = &(desc->analog_channels[0]); *chan; chan++)
    {
        ch = sr_channel_new(sdi, index++, SR_CHANNEL_ANALOG, TRUE, *chan);
        cg->channels = g_slist_append(cg->channels, ch);
    }
    sdi->channel_groups = g_slist_append(sdi->channel_groups, cg);
    devc->analog_channels = cg->channels;


    // Logic channels (it seems the have to start at index 0)
    index = 0;
    cg = g_malloc0(sizeof(struct sr_channel_group));
    cg->name = g_strdup("Logic");
    for (char *const*chan = &(desc->logic_channels[0]); *chan; chan++)
    {
       ch = sr_channel_new(sdi, index++, SR_CHANNEL_LOGIC, FALSE, *chan);
       cg->channels = g_slist_append(cg->channels, ch);
    }
    sdi->channel_groups = g_slist_append(sdi->channel_groups, cg);

    *devices = g_slist_append(*devices, sdi);
    return;

err_free_strings:
    g_free(vendor);
    g_free(model);
    g_free(serial_num);
    g_free(devc->data_buf);
    g_free(devc->analog_sample_buf);
    g_free(devc->logic_sample_buf);
    g_free(devc);
}

static GSList* scan_all(struct ftdi_context *ftdic, GSList *options)
{
    GSList *devices;
    struct ftdi_device_list *devlist = 0;
    struct ftdi_device_list *curdev;
    int ret;

    (void) options;

    devices = NULL;

    ret = ftdi_usb_find_all(ftdic, &devlist, 0, 0);
    if (ret < 0)
    {
        sr_err("Failed to list devices (%d): %s", ret,
                ftdi_get_error_string(ftdic));
        return NULL;
    }

    curdev = devlist;
    while (curdev)
    {
        scan_device(ftdic, curdev->dev, &devices);
        curdev = curdev->next;
    }

    ftdi_list_free(&devlist);

    return devices;
}

static GSList* scan(struct sr_dev_driver *di, GSList *options)
{
    struct ftdi_context *ftdic;
    struct sr_config *src;
    struct sr_usb_dev_inst *usb;
    const char *conn;
    GSList *l, *conn_devices;
    GSList *devices;
    struct drv_context *drvc;
    libusb_device **devlist;
    int i;

    drvc = di->context;
    conn = NULL;
    for (l = options; l; l = l->next)
    {
        src = l->data;
        switch (src->key) {
        case SR_CONF_CONN:
            conn = g_variant_get_string(src->data, NULL);
            break;
        }
    }

    ftdic = ftdi_new();
    if (!ftdic)
    {
        sr_err("Failed to initialize libftdi.");
        return NULL;
    }

    if (conn)
    {
        devices = NULL;
        libusb_get_device_list(drvc->sr_ctx->libusb_ctx, &devlist);
        for (i = 0; devlist[i]; i++)
        {
            conn_devices = sr_usb_find(drvc->sr_ctx->libusb_ctx, conn);
            for (l = conn_devices; l; l = l->next)
            {
                usb = l->data;
                if (usb->bus == libusb_get_bus_number(devlist[i])
                        && usb->address
                                == libusb_get_device_address(devlist[i]))
                {
                    scan_device(ftdic, devlist[i], &devices);
                }
            }
        }
        libusb_free_device_list(devlist, 1);
    }
    else
        devices = scan_all(ftdic, options);

    ftdi_free(ftdic);

    return std_scan_complete(di, devices);
}

static void clear_helper(struct dev_context *devc)
{
    g_free(devc->data_buf);
    g_free(devc->analog_sample_buf);
    g_free(devc->logic_sample_buf);
}

static int dev_clear(const struct sr_dev_driver *di)
{
    return std_dev_clear_with_callback(di,
            (std_dev_clear_callback) clear_helper);
}

static int dev_open(struct sr_dev_inst *sdi)
{
    struct dev_context *devc;
    int ret = SR_OK;

    devc = sdi->priv;
    devc->bytes_received = 0;
    devc->cfg_trigger_source = TRIGGER_SOURCE_FREE_RUN;

    devc->ftdic = ftdi_new();
    if (!devc->ftdic)
        return SR_ERR;

    ret = ftdi_usb_open_string(devc->ftdic, sdi->connection_id);
    if (ret < 0)
    {
        /* Log errors, except for -3 ("device not found"). */
        if (ret != -3)
            sr_err("Failed to open device (%d): %s", ret,
                    ftdi_get_error_string(devc->ftdic));
        goto err_ftdi_free;
    }

    ret = ftdi_usb_purge_buffers(devc->ftdic);
    if (ret < 0)
    {
        sr_err("Failed to purge FTDI RX/TX buffers (%d): %s.", ret,
                ftdi_get_error_string(devc->ftdic));
        goto err_dev_open_close_ftdic;
    }

    ret = ftdi_set_bitmode(devc->ftdic, 0x00, BITMODE_RESET);
    if (ret < 0)
    {
        sr_err("Failed to reset the FTDI chip bitmode (%d): %s.", ret,
                ftdi_get_error_string(devc->ftdic));
        goto err_dev_open_close_ftdic;
    }

    ret = ftdi_set_bitmode(devc->ftdic, 0x00, BITMODE_SYNCFF);
    if (ret < 0)
    {
        sr_err("Failed to put FTDI chip into syncff mode (%d): %s.", ret,
                ftdi_get_error_string(devc->ftdic));
        goto err_dev_open_close_ftdic;
    }

    devc->cur_samplerate = INITIAL_SAMPLERATE;;

    return SR_OK;

    err_dev_open_close_ftdic: ftdi_usb_close(devc->ftdic);

    err_ftdi_free: ftdi_free(devc->ftdic);

    return SR_ERR;
}

static int dev_close(struct sr_dev_inst *sdi)
{
    struct dev_context *devc;

    devc = sdi->priv;

    if (!devc->ftdic)
        return SR_ERR_BUG;

    ftdi_usb_close(devc->ftdic);
    ftdi_free(devc->ftdic);
    devc->ftdic = NULL;

    return SR_OK;
}

static int config_get(uint32_t key, GVariant **data,
        const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
    struct dev_context *devc;
    struct sr_usb_dev_inst *usb;
    unsigned long int idx;

    (void) cg;

    devc = sdi->priv;

    switch (key)
    {
    /*
    case SR_CONF_LIMIT_MSEC:
        *data = g_variant_new_uint64(devc->limit_msec);
        break;
    */
    case SR_CONF_LIMIT_SAMPLES:
        *data = g_variant_new_uint64(devc->limit_samples);
        break;
    case SR_CONF_SAMPLERATE:
        *data = g_variant_new_uint64(devc->cur_samplerate);
        break;
    case SR_CONF_CONN:
        if (!sdi || !sdi->conn)
            return SR_ERR_ARG;
        usb = sdi->conn;
        *data = g_variant_new_printf("%d.%d", usb->bus, usb->address);
        break;
    case SR_CONF_TRIGGER_SOURCE:
        idx = devc->cfg_trigger_source;
        if (idx >= ARRAY_SIZE(trigger_sources))
            return SR_ERR_BUG;
        *data = g_variant_new_string(trigger_sources[idx]);
        break;
    default:
        return SR_ERR_NA;
    }

    return SR_OK;
}

static int config_set(uint32_t key, GVariant *data,
        const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
    struct dev_context *devc;
    uint64_t value;
    int idx;

    (void) cg;

    devc = sdi->priv;

    switch (key)
    {
    /*
    case SR_CONF_LIMIT_MSEC:
        devc->limit_msec = g_variant_get_uint64(data);
        break;
    */
    case SR_CONF_LIMIT_SAMPLES:
        devc->limit_samples = g_variant_get_uint64(data);
        break;
    case SR_CONF_SAMPLERATE:
        value = g_variant_get_uint64(data);
        uint8_t cmd = check_samplerate(value);
        if (cmd == 0)
            return SR_ERR_SAMPLERATE;
        devc->cur_samplerate = value;
        break;
    case SR_CONF_TRIGGER_SOURCE:
        if ((idx = std_str_idx(data, ARRAY_AND_SIZE(trigger_sources))) < 0)
            return SR_ERR_ARG;
        devc->cfg_trigger_source = idx;
        break;
    default:
        return SR_ERR_NA;
    }

    return SR_OK;
}

static int config_list(uint32_t key, GVariant **data,
        const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
    int ret = SR_OK;

    switch (key)
    {
    case SR_CONF_SCAN_OPTIONS:
    case SR_CONF_DEVICE_OPTIONS:
        return STD_CONFIG_LIST(key, data, sdi, cg, scanopts, drvopts, devopts);
    case SR_CONF_SAMPLERATE:
        *data = std_gvar_samplerates(ARRAY_AND_SIZE(samplerates));
        break;
    case SR_CONF_TRIGGER_SOURCE:
        *data = g_variant_new_strv(ARRAY_AND_SIZE(trigger_sources));
        break;
    default:
        return SR_ERR_NA;
    }

    return ret;
}

static int dev_acquisition_start(const struct sr_dev_inst *sdi)
{
    struct dev_context *devc;

    devc = sdi->priv;

    if (!devc->ftdic)
        return SR_ERR_BUG;

    mc_scope_cmd(sdi, eCmd_STOP);   // stop streaming new samples
    mc_scope_cmd(sdi, eCmd_FLUSH); // flush FIFO (other block might still hold/produce a date byte at this moment)
    ftdi_usb_purge_buffers(devc->ftdic); // flush FTDI FIFO. The last potential few data bytes in the FPGA are now sent to the FTDI FIFO
    usleep(1000);
    ftdi_usb_purge_buffers(devc->ftdic); // flush again so the last bytes are also removed
    usleep(1000);

    ftdi_set_latency_timer(devc->ftdic, 1);
    //uint8_t latency;
    //int rc = ftdi_get_latency_timer(devc->ftdic, &latency);
    //printf("latency: %d, rc: %d\n", (int)latency, rc);

    uint8_t cmd = check_samplerate(devc->cur_samplerate);
    if (cmd == 0)
    {
        return SR_ERR_SAMPLERATE;
    }
    mc_scope_cmd(sdi, cmd);

    cmd = devc->cfg_trigger_source == TRIGGER_SOURCE_SPI ? eCmd_ARM : eCmd_RUN;
    mc_scope_cmd(sdi, cmd);

    /* Properly reset internal variables before every new acquisition. */
    devc->samples_sent = 0;
    devc->bytes_received = 0;

    std_session_send_df_header(sdi);

    /* Hook up a dummy handler to receive data from the device. */
    sr_session_source_add(sdi->session, -1, G_IO_IN, 0, mc_scope_receive_data,
            (void*) sdi);

    return SR_OK;
}

static int dev_acquisition_stop(struct sr_dev_inst *sdi)
{
    struct dev_context *devc;

    devc = sdi->priv;
    if (!devc->ftdic)
    {
        return SR_ERR_BUG;
    }

    sr_session_source_remove(sdi->session, -1);
    std_session_send_df_end(sdi);

    mc_scope_cmd(sdi, eCmd_STOP);
    ftdi_usb_purge_tx_buffer(devc->ftdic);

    return SR_OK;
}

static struct sr_dev_driver mc_scope_driver_info =
{
    .name = "mc-scope",
    .longname = "MC Scope",
    .api_version = 1,
    .init = std_init,
    .cleanup = std_cleanup,
    .scan = scan,
    .dev_list = std_dev_list,
    .dev_clear = dev_clear,
    .config_get = config_get,
    .config_set = config_set,
    .config_list = config_list,
    .dev_open = dev_open,
    .dev_close = dev_close,
    .dev_acquisition_start = dev_acquisition_start,
    .dev_acquisition_stop = dev_acquisition_stop,
    .context = NULL,
};
SR_REGISTER_DEV_DRIVER(mc_scope_driver_info);
