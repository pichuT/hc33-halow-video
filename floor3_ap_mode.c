/*
 * Floor 3 Camera Board
 * HaLow AP + onboard camera MJPEG stream server
 *
 * Cloned from ap_mode example. Added:
 *  - esp_camera init (HC-33 pin map from sdkconfig)
 *  - FreeRTOS task that accepts TCP connections on port 80
 *    and streams MJPEG until client disconnects
 */

#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include "mmhal.h"
#include "mmosal.h"
#include "mmutils.h"
#include "mmipal.h"
#include "mmregdb.h"
#include "esp_camera.h"
#include "img_converters.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* ---- HaLow AP config (matches your working ap_mode sdkconfig) ---- */
#ifndef COUNTRY_CODE
#define COUNTRY_CODE "US"
#endif
#define STATIC_LOCAL_IP   "192.168.100.1"
#define STATIC_GATEWAY    "192.168.100.1"
#define STATIC_NETMASK    "255.255.255.0"
#define AP_SSID           FLOOR3_AP
#define SAE_PASSPHRASE    halow1234
#define SECURITY_TYPE     MMWLAN_SAE
#define PMF_MODE          MMWLAN_PMF_REQUIRED
#define OP_CLASS          (68)
#define S1G_CHANNEL       (3)

/* ---- Camera pin map (HC-33, from your working Arduino sketch) ---- */
#define CAM_PIN_PWDN     20
#define CAM_PIN_RESET    -1
#define CAM_PIN_XCLK     47
#define CAM_PIN_SIOD     45
#define CAM_PIN_SIOC     42
#define CAM_PIN_D7       38
#define CAM_PIN_D6       46
#define CAM_PIN_D5       18
#define CAM_PIN_D4       14
#define CAM_PIN_D3       12
#define CAM_PIN_D2       13
#define CAM_PIN_D1       17
#define CAM_PIN_D0       17
#define CAM_PIN_VSYNC    40
#define CAM_PIN_HREF     39
#define CAM_PIN_PCLK     21

#define _STRINGIFY(x) #x
#define STRINGIFY(x) _STRINGIFY(x)

/* ------------------------------------------------------------------ */

static void camera_init(void)
{
    camera_config_t config = {
        .pin_pwdn     = CAM_PIN_PWDN,
        .pin_reset    = CAM_PIN_RESET,
        .pin_xclk     = CAM_PIN_XCLK,
        .pin_sccb_sda = CAM_PIN_SIOD,
        .pin_sccb_scl = CAM_PIN_SIOC,
        .pin_d7 = CAM_PIN_D7, .pin_d6 = CAM_PIN_D6,
        .pin_d5 = CAM_PIN_D5, .pin_d4 = CAM_PIN_D4,
        .pin_d3 = CAM_PIN_D3, .pin_d2 = CAM_PIN_D2,
        .pin_d1 = CAM_PIN_D1, .pin_d0 = CAM_PIN_D0,
        .pin_vsync = CAM_PIN_VSYNC,
        .pin_href  = CAM_PIN_HREF,
        .pin_pclk  = CAM_PIN_PCLK,
        .ledc_channel  = LEDC_CHANNEL_0,
        .ledc_timer    = LEDC_TIMER_0,
        .xclk_freq_hz  = 20000000,
        .pixel_format  = PIXFORMAT_YUV422,
        .frame_size    = FRAMESIZE_QQVGA,
        .jpeg_quality  = 12,
        .fb_count      = 1,
        .grab_mode     = CAMERA_GRAB_WHEN_EMPTY,
        .fb_location   = CAMERA_FB_IN_DRAM,
    };

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        printf("Camera init failed: 0x%x — check pin map!\n", err);
        return;
    }

    /* Flip vertically — camera is mounted upside-down on HC-33 */
    sensor_t *s = esp_camera_sensor_get();
    s->set_vflip(s, 1);
    s->set_brightness(s, 1);
    s->set_quality(s, 12);
    vTaskDelay(pdMS_TO_TICKS(500));
    printf("Camera ready\n");
}


/* JPEG streaming callback — writes chunks directly to socket */
typedef struct { int fd; size_t total; } jpg_cb_arg_t;

static size_t jpg_encode_cb(void *arg, size_t index, const void *data, size_t len)
{
    jpg_cb_arg_t *ctx = (jpg_cb_arg_t *)arg;
    int sent = send(ctx->fd, data, len, 0);
    if (sent > 0) ctx->total += sent;
    return (sent > 0) ? (size_t)sent : 0;
}

/* Serve MJPEG to one connected client, then return. */
static void serve_one_client(int client_fd)
{
    /* Drain HTTP request headers */
    char buf[256];
    int n;
    int header_done = 0;
    while (!header_done) {
        n = recv(client_fd, buf, sizeof(buf) - 1, 0);
        if (n <= 0) return;
        buf[n] = '\0';
        if (strstr(buf, "\r\n\r\n") || strstr(buf, "\n\n"))
            header_done = 1;
    }

    const char *resp_hdr =
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
        "Cache-Control: no-cache\r\n"
        "Connection: close\r\n\r\n";
    send(client_fd, resp_hdr, strlen(resp_hdr), 0);

    while (1) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) { printf("frame grab failed\n"); break; }

        /* Stream JPEG directly to socket via callback — zero extra heap */
        const char *part_hdr =
            "--frame\r\nContent-Type: image/jpeg\r\n\r\n";
        send(client_fd, part_hdr, strlen(part_hdr), 0);

        jpg_cb_arg_t cb_arg = { .fd = client_fd, .total = 0 };
        bool ok = fmt2jpg_cb(fb->buf, fb->len, fb->width, fb->height,
                             fb->format, 12, jpg_encode_cb, &cb_arg);
        esp_camera_fb_return(fb);

        printf("fmt2jpg_cb ok=%d total=%u\n", ok, (unsigned)cb_arg.total);
        if (!ok || cb_arg.total == 0) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        int r = send(client_fd, "\r\n", 2, 0);
        if (r < 0) break;
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

/* FreeRTOS task: listen on :80, serve one client at a time */
static void stream_server_task(void *arg)
{
    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port   = htons(80),
        .sin_addr.s_addr = INADDR_ANY,
    };
    bind(server_fd, (struct sockaddr *)&addr, sizeof(addr));
    listen(server_fd, 1);

    printf("Stream server listening on port 80\n");
    printf("View stream at: http://%s/\n", STATIC_LOCAL_IP);

    while (1) {
        int client_fd = accept(server_fd, NULL, NULL);
        if (client_fd >= 0) {
            printf("Client connected\n");
            serve_one_client(client_fd);
            close(client_fd);
            printf("Client disconnected\n");
        }
    }
}

/* ------------------------------------------------------------------ */

static void link_status_callback(const struct mmipal_link_status *link_status)
{
    if (link_status->link_state == MMIPAL_LINK_UP)
        printf("HaLow AP link up — IP: %s\n", link_status->ip_addr);
    else
        printf("HaLow AP link down\n");
}

void app_main(void)
{
    printf("\n\nFloor3 Camera Board — HaLow AP + MJPEG stream\n\n");

    /* Init camera first (before HaLow to avoid SPI conflicts) */
    camera_init();

    /* HaLow bring-up (same sequence as working ap_mode example) */
    mmhal_init();
    mmwlan_init();

    const struct mmwlan_s1g_channel_list *channel_list =
        mmwlan_lookup_regulatory_domain(get_regulatory_db(), COUNTRY_CODE);
    if (!channel_list) {
        printf("Bad country code\n");
        return;
    }
    mmwlan_set_channel_list(channel_list);

    struct mmwlan_boot_args boot_args = MMWLAN_BOOT_ARGS_INIT;
    mmwlan_boot(&boot_args);

    struct mmipal_init_args ip_args = MMIPAL_INIT_ARGS_DEFAULT;
    ip_args.mode     = MMIPAL_STATIC;
    ip_args.ip6_mode = MMIPAL_IP6_DISABLED;
    strncpy(ip_args.ip_addr,      STATIC_LOCAL_IP, sizeof(ip_args.ip_addr));
    strncpy(ip_args.netmask,      STATIC_NETMASK,  sizeof(ip_args.netmask));
    strncpy(ip_args.gateway_addr, STATIC_GATEWAY,  sizeof(ip_args.gateway_addr));
    mmipal_init(&ip_args);
    mmipal_set_link_status_callback(link_status_callback);

    mmwlan_set_power_save_mode(MMWLAN_PS_DISABLED);

    struct mmwlan_ap_args ap_args = MMWLAN_AP_ARGS_INIT;
    strncpy((char *)ap_args.ssid, STRINGIFY(AP_SSID), sizeof(ap_args.ssid));
    ap_args.ssid_len = strlen((char *)ap_args.ssid);
    strncpy(ap_args.passphrase, STRINGIFY(SAE_PASSPHRASE), sizeof(ap_args.passphrase));
    ap_args.passphrase_len = strlen(ap_args.passphrase);
    ap_args.security_type  = SECURITY_TYPE;
    ap_args.pmf_mode       = PMF_MODE;
    ap_args.op_class       = OP_CLASS;
    ap_args.s1g_chan_num   = S1G_CHANNEL;
    ap_args.max_stas       = MMWLAN_DEFAULT_AP_MAX_STAS;

    enum mmwlan_status status = mmwlan_ap_enable(&ap_args);
    if (status == MMWLAN_SUCCESS) {
        printf("HaLow AP started. Free heap: %lu\n", (unsigned long)esp_get_free_heap_size());
        /* Start stream server task — 8KB stack, priority 5 */
        xTaskCreate(stream_server_task, "stream", 8192, NULL, 5, NULL);
        while (1) { mmosal_task_sleep(10000); printf("AP running...\n"); }
    } else {
        printf("AP start failed: %d\n", status);
    }
}
