/*
 * Presentation Bridge — HaLow STA + USB serial MJPEG relay
 *
 * Connects to floor3 AP over HaLow, fetches MJPEG stream,
 * sends individual JPEG frames over USB serial with framing:
 *   [0xFF 0xAA] [4-byte length big-endian] [JPEG bytes] [0xFF 0xBB]
 * Python script on laptop receives and displays frames.
 */

#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include "mmosal.h"
#include "mmipal.h"
#include "mm_app_common.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_rom_uart.h"

#define FLOOR3_IP    "192.168.100.1"
#define FLOOR3_PORT  80

/* Use UART0 at high baud for frame relay */



/* Frame markers */
static const uint8_t FRAME_START[] = {0xFF, 0xAA};
static const uint8_t FRAME_END[]   = {0xFF, 0xBB};

static void uart_init(void)
{
    /* Use ROM UART — no driver component needed */
    esp_rom_uart_set_clock_baudrate(0, APB_CLK_FREQ_ROM, 115200);
}

static void send_frame(const uint8_t *jpeg, size_t len)
{
    /* start marker */
    for (int i = 0; i < 2; i++) esp_rom_uart_tx_one_char(FRAME_START[i]);
    /* 4-byte length big-endian */
    uint8_t lenbuf[4] = {
        (len >> 24) & 0xFF,
        (len >> 16) & 0xFF,
        (len >>  8) & 0xFF,
        (len      ) & 0xFF,
    };
    for (int i = 0; i < 4; i++) esp_rom_uart_tx_one_char(lenbuf[i]);
    /* JPEG payload */
    for (size_t i = 0; i < len; i++) esp_rom_uart_tx_one_char(jpeg[i]);
    /* end marker */
    for (int i = 0; i < 2; i++) esp_rom_uart_tx_one_char(FRAME_END[i]);
}

static void relay_task(void *arg)
{
    uint8_t *buf = malloc(32768);
    if (!buf) {
        printf("relay buf alloc failed\n");
        vTaskDelete(NULL);
        return;
    }

    while (1) {
        int sock = socket(AF_INET, SOCK_STREAM, 0);
        struct sockaddr_in addr = {
            .sin_family = AF_INET,
            .sin_port   = htons(FLOOR3_PORT),
        };
        inet_pton(AF_INET, FLOOR3_IP, &addr.sin_addr);

        if (connect(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
            printf("Connect to floor3 failed, retrying...\n");
            close(sock);
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        const char *req = "GET / HTTP/1.1\r\nHost: floor3\r\nConnection: keep-alive\r\n\r\n";
        send(sock, req, strlen(req), 0);
        printf("Connected to floor3, relaying frames over serial...\n");

        /* Parse multipart MJPEG stream — find JPEG SOI (0xFF 0xD8) markers */
        size_t bufpos = 0;
        int in_jpeg = 0;
        size_t jpeg_start = 0;

        while (1) {
            int n = recv(sock, buf + bufpos, 32768 - bufpos - 1, 0);
            if (n <= 0) break;
            bufpos += n;

            /* Scan for JPEG SOI and EOI markers */
            for (size_t i = 0; i + 1 < bufpos; i++) {
                if (!in_jpeg && buf[i] == 0xFF && buf[i+1] == 0xD8) {
                    in_jpeg = 1;
                    jpeg_start = i;
                }
                if (in_jpeg && buf[i] == 0xFF && buf[i+1] == 0xD9) {
                    /* Found complete JPEG */
                    size_t jpeg_len = i + 2 - jpeg_start;
                    send_frame(buf + jpeg_start, jpeg_len);
                    /* Shift remaining bytes to front */
                    size_t remaining = bufpos - (i + 2);
                    memmove(buf, buf + i + 2, remaining);
                    bufpos = remaining;
                    in_jpeg = 0;
                    i = 0;
                    break;
                }
            }

            /* If buffer is full and no JPEG found, reset */
            if (bufpos >= 32767) {
                bufpos = 0;
                in_jpeg = 0;
            }
        }

        printf("Floor3 connection lost, reconnecting...\n");
        close(sock);
        free(buf);
        buf = malloc(32768);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main(void)
{
    printf("\n\nPresentation Bridge — HaLow STA + Serial MJPEG relay\n\n");

    uart_init();

    app_wlan_init();
    app_wlan_start();

    printf("HaLow link up — starting serial relay\n");
    xTaskCreate(relay_task, "relay", 16384, NULL, 5, NULL);

    while (1) { mmosal_task_sleep(10000); }
}
