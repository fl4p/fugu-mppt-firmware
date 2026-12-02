#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif


#include <Arduino.h>

#include <esp_pm.h>
#include <new>
#include <string>
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG || CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
#include <hal/usb_serial_jtag_ll.h>
#endif
#include "util.h"
#include "app_state.h"

#include <esp_private/usb_console.h>

#include <USB.h>
#include <Wire.h>
#include <driver/uart.h>
#include <hal/uart_types.h>
#include "logging.h"
#include "console.h"
#include "con_guard.h"
#ifdef CONFIG_FUGU_WITH_USB_MSC
#include "usb/usb_dev.h"
#endif

#include <driver/esp_private/usb_serial_jtag_vfs.h>
#include <esp_idf_version.h>

// The USB-Serial-JTAG VFS ops struct holds read/read_p and write/write_p in unions. Since IDF v6.0.1
// (esp-idf ece7bf6af6) the driver fills the context-pointer members, so calling the context-less
// ->read(fd, ..) shifts every argument (buf lands in fd -> assert(fd == USJ_LOCAL_FD)).
// IDF <= v6.0 (incl. 5.5.x) fills the context-less members. The driver ignores ctx.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 1)
#define USJ_VFS_READ(buf, len) esp_vfs_usb_serial_jtag_get_vfs()->read_p(nullptr, 0, buf, len)
#define USJ_VFS_WRITE(buf, len) esp_vfs_usb_serial_jtag_get_vfs()->write_p(nullptr, 0, buf, len)
#else
#define USJ_VFS_READ(buf, len) esp_vfs_usb_serial_jtag_get_vfs()->read(0, buf, len)
#define USJ_VFS_WRITE(buf, len) esp_vfs_usb_serial_jtag_get_vfs()->write(0, buf, len)
#endif
//#include "../vfs/private_include/esp_vfs_private.h"

QueueHandle_t uart_queue;

#include "cli.h"

void (*consoleFlushHook)() = nullptr;
int (*consoleLocalWrite)(const char *buf, size_t len) = nullptr;

void consoleFlush() { if (consoleFlushHook) consoleFlushHook(); }

size_t (*consoleRoomHook[2])() = {};

bool consolePace(size_t need, int64_t &since) {
    size_t room = SIZE_MAX;
    for (auto f: consoleRoomHook) if (f) room = std::min(room, f());
    if (room >= need + 256) return since = 0, true;
    const int64_t now = esp_timer_get_time();
    if (!since) since = now;
    return now - since >= 10000000;
}

void consoleDispatchAsync(const char *line, size_t len, const char *ro) {
    try {
        enqueue_task([cmd = std::string(line, len), ro]() {
            String inp(cmd.c_str());
            inp.trim();
            if (!inp.length()) return;
            const auto t0 = esp_timer_get_time();
            const bool ok = handleCommand(inp, ro);
            if (!cmdDeferred()) logCmdResult(ok, inp.c_str(), t0);
        });
    } catch (const std::bad_alloc &) {
        ESP_LOGW("console", "cmd dropped (OOM)");
    }
}

static constexpr auto uartPortNum = UART_NUM_0;


static ConsoleLine uartLine{}, usbLine{};

void loopConsole(ConsoleLine &ln, int read(char *buf, size_t len), int write(const char *buf, size_t len),
                        time_ms nowMs, const char *ro, void self(const char *s, uint16_t len)) {
    constexpr uint8_t bufSiz = ConsoleLine::bufSiz;
    char *buf = ln.buf;
    uint8_t &buf_pos = ln.pos;
    constexpr uint8_t kDrop = 0xff;

    char chunk[bufSiz];
    int length = read(chunk, sizeof(chunk));
    if (length <= 0) return;

    // a partial line left idle (line noise, an aborted client) must not prefix the next command
    if (buf_pos && nowMs - ln.lastMs > 30000) buf_pos = 0;
    ln.lastMs = nowMs;

    lastTimeOutUs = wallClockUs(); // stop logging during user input

    // Process byte-by-byte: the raw stream interleaves printable chars, edits and line ends, and a
    // backspace may arrive in a different read() than the char it deletes, so we can't post-process
    // the whole chunk in one pass.
    for (int i = 0; i < length; ++i) {
        char c = chunk[i];

        if (buf_pos == kDrop) {
            if (c == '\r' || c == '\n') {
                write("\r\nERR: line too long\r\n", 22);
                buf_pos = 0;
            }
            continue;
        }

        if (c == '\b' || c == 0x7f) { // backspace (^H) or DEL (terminals/macOS send 0x7f)
            if (buf_pos > 0) {
                --buf_pos;
                write("\b \b", 3); // move back, overwrite with space, move back again
            }
            continue;
        }

        if (c == '\r' || c == '\n') {
            write("\r\n", 2);
            buf[buf_pos] = 0;
            String inp(buf);
            inp.trim();
            if (inp.length() > 0) {
                bool ok = handleCommand(inp, ro);
                char marker[160];
                const int m = secretCut(inp.c_str());
                int n = snprintf(marker, sizeof(marker), "%s: %.*s%s\r\n", ok ? "OK" : "ERR", CG_MASKED(inp.c_str(), m));
                if (n > 0 && !cmdDeferred()) {
                    if (n >= (int) sizeof(marker)) n = sizeof(marker) - 1;
                    write(marker, n);
                    if (n >= 2 && marker[n - 2] == '\r') marker[n-- - 2] = '\n'; // mirror sinks take \n lines
                    logMirror(marker, n, self); // the log (MQTT) sees these results too
                }
            }
            buf_pos = 0;
            continue;
        }

        if (buf_pos == 0) write("> ", 2); // prompt at the start of each line

        if (buf_pos < bufSiz - 1) {
            buf[buf_pos++] = c;
            write(&c, 1); // echo
        } else {
            buf_pos = kDrop;
        }
    }
}

int uartRead(char *buf, size_t len) {
    int length = 0;
    ESP_ERROR_CHECK(uart_get_buffered_data_len(uartPortNum, (size_t *) &length));
    if (length == 0) return 0;
    length = uart_read_bytes(uartPortNum, buf, len, 10);
    return length;
}

int uartWrite(const char *buf, size_t len) {
    return uart_write_bytes(uartPortNum, buf, len);
}

int console_read_usb(char *buf, size_t len) {
#ifdef CONFIG_FUGU_WITH_USB_MSC
    return usbCdcRead(buf, len);
#elif CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
    return USJ_VFS_READ(buf, len);
#else
    return 0;
#endif
}

int console_write_usb(const char *buf, size_t len) {
#ifdef CONFIG_FUGU_WITH_USB_MSC
    return usbCdcWrite(buf, len);
#elif CONFIG_SOC_USB_SERIAL_JTAG_SUPPORTED
    auto r = USJ_VFS_WRITE(buf, len);
    usb_serial_jtag_ll_txfifo_flush();
    return r;
#else
    return 0;
#endif
}

void loopUart(time_ms nowMs) {
    // for some reason Serial.available() doesn't work under platformio
    // so access the uart port directly
    consoleLocalWrite = uartWrite;
    loopConsole(uartLine, uartRead, uartWrite, nowMs, nullptr, nullptr);

    if (g_app.usbConnected) {
        consoleLocalWrite = console_write_usb;
        //loopConsole(esp_usb_console_read_buf, esp_usb_console_write_buf, nowMs);
        #ifdef CONFIG_FUGU_WITH_USB_MSC
        loopConsole(usbLine, console_read_usb, console_write_usb, nowMs, nullptr, usbCdcLogSink);
#else
        loopConsole(usbLine, console_read_usb, console_write_usb, nowMs, nullptr, nullptr);
#endif
    }
    consoleLocalWrite = nullptr;
}


void consoleInit() {
    Serial.begin(115200);
    //ESP_ERROR_CHECK(esp_usb_console_init()); // using JTAG

#ifndef CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
    //usb_serial_jtag_driver_config_t usb_serial_jtag_config = {
    //        .tx_buffer_size = 1024,
    //        .rx_buffer_size = 1024,
    //};
    //ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb_serial_jtag_config));
#endif

#if CONFIG_IDF_TARGET_ESP32S3 and !CONFIG_ESP_CONSOLE_UART_DEFAULT
    // for unknown reason need to initialize uart0 for serial reading (see loop below)
    // Serial.available() works under Arduino IDE (for both ESP32,ESP32S3), but always returns 0 under platformio
    // so we access the uart port directly. on ESP32 the Serial.begin() is sufficient (since it uses the uart0)
    // see esp-idf vfs_console.c
    uartInit(0);
#endif

}

void uartInit() {
    uart_port_t port_num = uartPortNum;

    uart_config_t uart_config = {
            .baud_rate = 115200,
            .data_bits = UART_DATA_8_BITS,
            .parity    = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, // UART_HW_FLOWCTRL_CTS_RTS
            .rx_flow_ctrl_thresh = 122,
            .source_clk = UART_SCLK_APB,
            .flags = {.allow_pd = false, .backup_before_sleep = false },
    };
    int intr_alloc_flags = 0;

// tx=34, rx=33, stack=2048


#if CONFIG_IDF_TARGET_ESP32S3
    //const int PIN_TX = 34, PIN_RX = 33;
    const int PIN_TX = 43, PIN_RX = 44;
#else
    const int PIN_TX = 1, PIN_RX = 3;
#endif

    ESP_ERROR_CHECK(uart_set_pin(port_num, PIN_TX, PIN_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_param_config(port_num, &uart_config));
    ESP_ERROR_CHECK(uart_driver_install(port_num, UART_BUF_SIZE * 2, UART_BUF_SIZE * 2, 10, &uart_queue, intr_alloc_flags));


/* uart_intr_config_t uart_intr = {
     .intr_enable_mask = (0x1 << 0) | (0x8 << 0),  // UART_INTR_RXFIFO_FULL | UART_INTR_RXFIFO_TOUT,
     .rx_timeout_thresh = 1,
     .txfifo_empty_intr_thresh = 10,
     .rxfifo_full_thresh = 112,
};
uart_intr_config((uart_port_t) 0, &uart_intr);  // Zero is the UART number for Arduino Serial
*/
}
