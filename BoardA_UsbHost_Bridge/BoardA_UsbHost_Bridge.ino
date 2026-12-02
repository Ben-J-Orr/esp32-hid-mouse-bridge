/* ===========================================================================
 *  BoardA_UsbHost_Bridge.ino   --   ESP32-S3, USB HOST side
 * ---------------------------------------------------------------------------
 *  Enumerates a USB HID mouse (or a wireless mouse's dongle, which enumerates
 *  as an ordinary HID mouse), requests the HID BOOT protocol so reports arrive
 *  in a fixed 3-4 byte layout, and forwards each report over UART1 as an
 *  ml_packet_t.
 *
 *  This sketch does not interpret, filter, or synthesise motion. It is a wire.
 *
 *  ---- Hardware -----------------------------------------------------------
 *  USB host on an S3 devkit needs more than software:
 *
 *    - Use the *native* USB pins: GPIO19 = D-, GPIO20 = D+. The other USB
 *      connector on most devkits is a CP2102/CH340 UART bridge and cannot do
 *      host mode.
 *    - You must supply 5V to the downstream device's VBUS yourself. A devkit
 *      does not source VBUS on its own; you need a USB-A breakout with 5V
 *      wired from the board's 5V pin, and grounds tied together.
 *    - Add a 5.1k pulldown on each of D+/D- if your board has the USB-C CC
 *      resistors populated for device mode, or host detection can latch.
 *
 *  ---- Toolchain ----------------------------------------------------------
 *  Requires arduino-esp32 core 3.x (IDF 5.x) and the Espressif USB HID host
 *  class driver, which provides <usb/hid_host.h>. That driver is a managed
 *  IDF component ("espressif/usb_host_hid") and is NOT bundled with the
 *  stock Arduino core -- if the include fails to resolve, that is why. The
 *  two usual routes are to build this sketch under PlatformIO with the
 *  component declared in idf_component.yml, or to drop the driver's
 *  hid_host.c/.h into this sketch folder.
 *
 *  Board settings: Tools > USB Mode > "USB-OTG (TinyUSB)".
 * ======================================================================== */

#include <Arduino.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "usb/usb_host.h"
#include "usb/hid_host.h"

#include "mouse_link.h"

/* --- Diagnostics ---------------------------------------------------------
 *  Debug output goes to Serial (UART0 / the devkit's UART-bridge port), which
 *  is a different peripheral from the Serial1 link to Board B. Printing here
 *  cannot corrupt the bridge. It can still cost time inside the report path,
 *  so ML_DEBUG stays off by default.
 */
#define ML_DEBUG 0
#if ML_DEBUG
  #define DBG(...) Serial.printf(__VA_ARGS__)
#else
  #define DBG(...) do {} while (0)
#endif

/* Forwarded-report counter, read by the heartbeat in loop(). */
static volatile uint32_t g_reports_forwarded = 0;

/* ===========================================================================
 *  Report forwarding
 * ======================================================================== */

/* ---------------------------------------------------------------------------
 *  Report layouts
 *
 *  Boot protocol is a fixed 3-4 bytes: buttons, int8 X, int8 Y, int8 wheel.
 *  Devices that ignore SET_PROTOCOL keep sending their native format instead,
 *  which is longer, uses little-endian int16 axes, and may or may not carry a
 *  leading report-ID byte. There is no way to tell these apart from the
 *  report bytes alone, so the layout is selected by length with an override.
 *
 *  If your device is not one of these, set ML_DEBUG 1 and read the raw dump:
 *  move the mouse slowly right and watch which byte pair counts up. Then add
 *  an entry here. The fully general solution is to parse the device's HID
 *  report descriptor, which is a much larger job and rarely worth it when you
 *  control which mouse is plugged in.
 * ------------------------------------------------------------------------ */
typedef struct {
    const char *name;
    uint8_t     btn_off;
    uint8_t     x_off;
    uint8_t     y_off;
    uint8_t     coord_bytes;   /* 1 or 2 */
    uint8_t     wheel_off;     /* 0xFF = device sends no wheel */
} ml_layout_t;

static const ml_layout_t ML_LAYOUT_BOOT    = { "boot",     0, 1, 2, 1, 3    };
static const ml_layout_t ML_LAYOUT_16      = { "rpt16",    0, 1, 3, 2, 5    };
static const ml_layout_t ML_LAYOUT_16_ID   = { "rpt16+id", 1, 2, 4, 2, 6    };

/*  Set to one of the above to force a layout; NULL auto-selects by length. */
static const ml_layout_t *g_layout_override = NULL;

static const ml_layout_t *pick_layout(size_t len)
{
    if (g_layout_override) return g_layout_override;
    if (len <= 4) return &ML_LAYOUT_BOOT;
    if (len >= 7) return &ML_LAYOUT_16_ID;   /* 8-byte reports usually carry an ID */
    return &ML_LAYOUT_16;                    /* 5-6 bytes: no ID */
}

static inline int16_t rd_axis(const uint8_t *d, uint8_t off, uint8_t bytes)
{
    /*  Little-endian, and assembled by shift rather than by casting the
     *  pointer to int16_t* -- the offset can be odd, and an unaligned 16-bit
     *  load is a fault on some targets and merely slow on others.
     */
    if (bytes == 1) return (int16_t)(int8_t)d[off];
    return (int16_t)((uint16_t)d[off] | ((uint16_t)d[off + 1] << 8));
}

/*  Called from the HID host driver's task, once per report. The whole body
 *  must stay short: anything slow here shows up directly as input latency.
 */
static void forward_mouse_report(const uint8_t *data, size_t len)
{
    if (len < 3) {
        return;  /* Too short to be any mouse report. Drop it rather than guess. */
    }

#if ML_DEBUG
    /*  Raw dump for identifying an unknown layout. Deliberately behind the
     *  debug flag -- it is far too slow to run in the report path otherwise.
     */
    {
        static uint32_t n = 0;
        if ((n++ % 64) == 0) {
            Serial.printf("raw[%u]:", (unsigned)len);
            for (size_t i = 0; i < len && i < 12; i++) Serial.printf(" %02x", data[i]);
            Serial.printf("\n");
        }
    }
#endif

    const ml_layout_t *L = pick_layout(len);

    /*  Bounds-check before reading. A device that changes report length
     *  mid-stream would otherwise walk off the end of the buffer.
     */
    const uint8_t need = (uint8_t)(L->y_off + L->coord_bytes);
    if (len < need) return;

    ml_packet_t pkt;
    pkt.sync0   = ML_SYNC0;
    pkt.sync1   = ML_SYNC1;
    pkt.buttons = data[L->btn_off] & 0x07;      /* mask off vendor bits */
    pkt.dx      = rd_axis(data, L->x_off, L->coord_bytes);
    pkt.dy      = rd_axis(data, L->y_off, L->coord_bytes);
    pkt.wheel   = (L->wheel_off != 0xFF && len > L->wheel_off)
                      ? (int8_t)data[L->wheel_off] : 0;
    pkt.crc     = ml_crc(&pkt);

    /*  Serial1's TX FIFO is 128 bytes deep plus the software buffer set in
     *  setup(), so this returns immediately unless the link is saturated --
     *  which, at ML_BAUD, it will not be. See the baud discussion in
     *  mouse_link.h for why that matters.
     */
    Serial1.write((const uint8_t *)&pkt, sizeof(pkt));

    g_reports_forwarded++;
    DBG("rpt[%s] b=%02x x=%+6d y=%+6d w=%+3d\n",
        L->name, pkt.buttons, pkt.dx, pkt.dy, pkt.wheel);
}

/*  On disconnect, tell Board B that every button is up.
 *
 *  Without this, unplugging the mouse mid-click leaves the target PC holding
 *  a button down forever -- Board B has no way to know the difference between
 *  "still held" and "source vanished". Cheap insurance.
 */
static void forward_all_buttons_released(void)
{
    ml_packet_t pkt;
    pkt.sync0   = ML_SYNC0;
    pkt.sync1   = ML_SYNC1;
    pkt.buttons = 0;
    pkt.dx      = 0;
    pkt.dy      = 0;
    pkt.wheel   = 0;
    pkt.crc     = ml_crc(&pkt);
    Serial1.write((const uint8_t *)&pkt, sizeof(pkt));
}

/* ===========================================================================
 *  HID host callbacks
 * ======================================================================== */

/*  Per-interface events: one input report, a transfer error, or removal.
 *  Runs in the HID host driver's background task (created in setup()).
 */
static void hid_interface_callback(hid_host_device_handle_t dev,
                                   const hid_host_interface_event_t event,
                                   void *arg)
{
    (void)arg;

    hid_host_dev_params_t params;
    if (hid_host_device_get_params(dev, &params) != ESP_OK) {
        return;
    }

    switch (event) {

    case HID_HOST_INTERFACE_EVENT_INPUT_REPORT: {
        uint8_t buf[16];
        size_t  len = 0;

        if (hid_host_device_get_raw_input_report_data(dev, buf, sizeof(buf),
                                                      &len) != ESP_OK) {
            return;
        }

        /*  A dongle can expose several HID interfaces (mouse, keyboard,
         *  consumer-control). Only the mouse one is ours.
         */
        if (params.proto == HID_PROTOCOL_MOUSE) {
            forward_mouse_report(buf, len);
        }
        break;
    }

    case HID_HOST_INTERFACE_EVENT_DISCONNECTED:
        DBG("hid: interface disconnected\n");
        if (params.proto == HID_PROTOCOL_MOUSE) {
            forward_all_buttons_released();
        }
        hid_host_device_close(dev);
        break;

    case HID_HOST_INTERFACE_EVENT_TRANSFER_ERROR:
        /*  Usually a dongle that briefly lost its radio link. The driver
         *  retries on its own; nothing to do but not spam the log.
         */
        DBG("hid: transfer error\n");
        break;

    default:
        break;
    }
}

/*  Device-level events: something was plugged in.
 */
static void hid_device_callback(hid_host_device_handle_t dev,
                                const hid_host_driver_event_t event,
                                void *arg)
{
    (void)arg;

    if (event != HID_HOST_DRIVER_EVENT_CONNECTED) {
        return;
    }

    hid_host_dev_params_t params;
    if (hid_host_device_get_params(dev, &params) != ESP_OK) {
        return;
    }

    DBG("hid: connected  addr=%d iface=%d sub=%d proto=%d\n",
        params.addr, params.iface_num, params.sub_class, params.proto);

    hid_host_device_config_t cfg = {};
    cfg.callback     = hid_interface_callback;
    cfg.callback_arg = NULL;

    if (hid_host_device_open(dev, &cfg) != ESP_OK) {
        DBG("hid: open failed\n");
        return;
    }

    /*  Ask for BOOT protocol.
     *
     *  This is the single most important line in the sketch, and the one most
     *  likely to bite you. Boot protocol guarantees the fixed 3-4 byte layout
     *  that forward_mouse_report() assumes.
     *
     *  Caveat worth knowing up front: plenty of modern gaming and wireless
     *  mice advertise a boot interface but ignore SET_PROTOCOL and keep
     *  sending their native report-protocol format -- typically 16-bit deltas,
     *  often with a leading report-ID byte, sometimes 8+ bytes long. If your
     *  cursor moves erratically or only in one axis, that is what happened.
     *  The fix is to parse the device's real HID report descriptor instead of
     *  assuming boot layout, and to widen ml_packet_t's dx/dy to int16_t so
     *  the extra resolution survives the link.
     *
     *  Turn on ML_DEBUG and look at the raw report length first -- if it is
     *  not 3 or 4, you are in report protocol.
     */
    if (params.sub_class == HID_SUBCLASS_BOOT_INTERFACE) {
        if (hid_class_request_set_protocol(dev, HID_REPORT_PROTOCOL_BOOT)
                != ESP_OK) {
            DBG("hid: SET_PROTOCOL(boot) refused\n");
        }
    } else {
        DBG("hid: no boot subclass; report layout may not be 3-4 bytes\n");
    }

    if (hid_host_device_start(dev) != ESP_OK) {
        DBG("hid: start failed\n");
    }
}

/* ===========================================================================
 *  USB Host library event pump
 * ---------------------------------------------------------------------------
 *  The USB Host library needs a task calling usb_host_lib_handle_events() to
 *  drive enumeration and transfer completion. Pinned to core 0 so it is not
 *  competing with anything Arduino puts on core 1.
 * ======================================================================== */
static void usb_lib_task(void *arg)
{
    usb_host_config_t host_config = {};
    host_config.skip_phy_setup = false;
    host_config.intr_flags     = ESP_INTR_FLAG_LEVEL1;

    ESP_ERROR_CHECK(usb_host_install(&host_config));

    /* Tell setup() the host library is up before it installs the HID driver. */
    xTaskNotifyGive((TaskHandle_t)arg);

    for (;;) {
        uint32_t flags;
        usb_host_lib_handle_events(portMAX_DELAY, &flags);

        /*  Release device resources once the last client has let go,
         *  otherwise a replugged dongle fails to enumerate.
         */
        if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            usb_host_device_free_all();
        }
    }
}

/* ===========================================================================
 *  setup / loop
 * ======================================================================== */

void setup(void)
{
#if ML_DEBUG
    Serial.begin(115200);
    delay(200);
#endif

    /*  Bridge UART to Board B.
     *
     *  setTxBufferSize() must precede begin(). 576 bytes is 64 frames of
     *  slack, which covers a burst from a mouse that briefly reports faster
     *  than the link drains.
     *
     *  Note the argument order: begin(baud, config, rxPin, txPin).
     */
    Serial1.setTxBufferSize(576);   /* 64 frames of slack at 9 bytes each */
    Serial1.begin(ML_BAUD, SERIAL_8N1, ML_PIN_RX, ML_PIN_TX);

    /* Bring up the USB Host library and wait for it to be ready. */
    TaskHandle_t self = xTaskGetCurrentTaskHandle();
    xTaskCreatePinnedToCore(usb_lib_task, "usb_lib", 4096, self, 5, NULL, 0);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    /*  Install the HID class driver. create_background_task spawns the task
     *  that our callbacks run in; priority 6 keeps it above the USB library
     *  pump so a finished report is handled promptly.
     */
    hid_host_driver_config_t hid_cfg = {};
    hid_cfg.create_background_task = true;
    hid_cfg.task_priority          = 6;
    hid_cfg.stack_size             = 4096;
    hid_cfg.core_id                = 0;
    hid_cfg.callback               = hid_device_callback;
    hid_cfg.callback_arg           = NULL;

    ESP_ERROR_CHECK(hid_host_install(&hid_cfg));

    DBG("board A ready: waiting for a HID mouse\n");
}

void loop(void)
{
    /*  All real work happens in the USB host tasks on core 0. Nothing to poll
     *  here, so sleep rather than spin -- a busy loop would burn a core for
     *  no reason.
     */
    vTaskDelay(pdMS_TO_TICKS(1000));

#if ML_DEBUG
    static uint32_t last = 0;
    uint32_t now = g_reports_forwarded;
    Serial.printf("fwd %lu reports (%lu/s)\n",
                  (unsigned long)now, (unsigned long)(now - last));
    last = now;
#endif
}
