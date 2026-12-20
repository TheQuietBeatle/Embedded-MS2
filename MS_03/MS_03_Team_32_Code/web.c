// web.c - MS3 network task (FreeRTOS): Wi-Fi + web server for the game page and the laptop AI.
//
// Wi-Fi: joins WIFI_SSID (wifi_config.h). If that fails twice (or WIFI_SSID is ""), the Pico
// starts its OWN network "NeuralCalibrator" (password robotarm123): open http://192.168.4.1.
//
// Tasks involved:
//   net task   prio 1, 1024 words: starts Wi-Fi and the server, then prints the address
//              every 10 s (vTaskDelay - sleeps in between).
//   lwIP       its own "tcpip" thread (lwIP + FreeRTOS, pico_cyw43_arch_lwip_sys_freertos).
//              The HTTP callbacks below run there. They NEVER touch hardware: they only
//              post events to the game queue (game_post, never blocks) or ask the sensor
//              task to record, and read the published snapshots to answer with JSON.
//
// API (every call answers with the full state as JSON, except / and /audio.wav):
//   /state                         current state
//   /unlock?result=correct|wrong|unclear|no_speech|stranger   laptop voice AI result
//   /unlock?result=bypass          B key on the page: unlock without the AI (testing)
//   /record   /audio.wav           3 s recording for the laptop AI (and the test page)
//   /start   /reset                game buttons
//   /step?servo=K&delta=D  /set?servo=K&angle=N  /grip?do=open|close  /home   manual moves
//   /motor?dir=1|-1|0              reward motor test
#include "web.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "lwip/tcp.h"
#include "lwip/ip4_addr.h"
#include "hardware/watchdog.h"

#include "gripper.h"
#include "actuators.h"
#include "sensors.h"
#include "game.h"
#include "dhcp_server.h"
#include "page_html.h"                  // PAGE[] (generated from page.html)

#if __has_include("wifi_config.h")
#include "wifi_config.h"
#else
#include "wifi_config.example.h"
#endif

#ifndef AP_SSID
#define AP_SSID          "NeuralCalibrator"
#endif
#ifndef AP_PASSWORD
#define AP_PASSWORD      "robotarm123"
#endif

// The riddle on the LOCKED page. Its answer must match voice_unlock.py --answer (default "echo").
#define RIDDLE_TEXT "I speak without a mouth and hear without ears. I have no body, but I come alive with wind. What am I?"

#define HTTP_PORT          80
#define WIFI_JOIN_ATTEMPTS 2
#define NUDGE_DEG          5
#define FSR_BAR_MAX        500
#define MIC_QUIET          10u
#define MIC_LOUD           400u

// ---- Joints shown on the page (same order as act_joint_t, then the gripper) -----------------
typedef struct { const char *key, *label, *dn, *up; } joint_info_t;
#define NUM_PAGE_JOINTS (ACT_NUM_JOINTS + 1)
#define GRIPPER_INDEX   ACT_NUM_JOINTS
static const joint_info_t joints[NUM_PAGE_JOINTS] = {
    {"waist",       "Waist (MG996R, GP0)",       "&larr; Left",  "Right &rarr;"},
    {"shoulder",    "Shoulder (MG996R, GP1)",    "&darr; Down",  "Up &uarr;"},
    {"elbow",       "Elbow (MG996R, GP4)",       "Up &uarr;",    "&darr; Down"},
    {"wrist_pitch", "Wrist pitch (MG90S, GP14)", "&darr; Down",  "Up &uarr;"},
    {"gripper",     "Gripper (MG90S, GP15)",     "Close",        "Open"},
};

static int joint_by_key(const char *key) {
    for (int i = 0; i < NUM_PAGE_JOINTS; i++) if (strcmp(key, joints[i].key) == 0) return i;
    return -1;
}

// ---- HTTP server (lwIP raw TCP API, runs in the lwIP thread) --------------------------------
// One open browser/laptop connection. lwIP hands us the request in pieces and can only
// take a limited amount of outgoing data at a time, so each connection remembers how far
// it got: the HTTP header is sent first, then the body (the page, the WAV or the JSON).
// Allocated from the FreeRTOS heap in on_accept(), freed when the connection closes.
typedef struct {
    struct tcp_pcb *pcb;                // lwIP's handle for this TCP connection
    bool        responded;              // request already answered (ignore any extra data)
    char        head[192];              // HTTP status line + headers
    size_t      head_len, head_sent;    // header length / bytes already handed to lwIP
    const char *body;                   // what to send: PAGE, the WAV buffer or json[] below
    size_t      body_len, body_sent;    // body length / bytes already handed to lwIP
    char        json[2048];             // the state JSON is built here (one copy per connection)
} http_conn_t;

// Builds the JSON the page and the laptop read: game state, joints, FSR, mic, recording,
// uptime, free stack per task and free heap. Every value comes from a snapshot copied
// under a critical section (actuators_get_status, sensors_get, game_get), so this runs
// safely in the lwIP thread without touching hardware or another task's variables.

static size_t state_json(char *out, size_t cap) {
    act_status_t a;  actuators_get_status(&a);
    sensors_t    s;  sensors_get(&s);
    game_status_t g; game_get(&g);

    bool moving = false;
    size_t n = 0;
#define ADD(...) do { if (n < cap) n += (size_t)snprintf(out + n, cap - n, __VA_ARGS__); } while (0)
    ADD("{\"game\":{\"state\":\"%s\",\"msg\":\"%s\",\"hold_ms\":%lu,\"hold_total\":%u,\"attempts\":%lu},",
        game_state_name(g.state), g.message, (unsigned long)g.hold_ms, HOLD_MS, (unsigned long)g.attempts);
    ADD("\"riddle\":\"%s\",\"servos\":[", RIDDLE_TEXT);
    for (int i = 0; i < NUM_PAGE_JOINTS; i++) {
        int angle, target, lo, hi;
        if (i == GRIPPER_INDEX) {
            angle = a.gripper_us; target = a.gripper_target_us; lo = GRIPPER_MIN_US; hi = GRIPPER_MAX_US;
            if (!a.gripper_released && angle != target) moving = true;
        } else {
            angle = (int)(a.joint_deg[i] + 0.5f); target = (int)(a.joint_target[i] + 0.5f);
            lo = (int)ACT_JOINT_MIN_DEG; hi = (int)ACT_JOINT_MAX_DEG;
            if (angle != target) moving = true;
        }
        ADD("%s{\"key\":\"%s\",\"label\":\"%s\",\"dn\":\"%s\",\"up\":\"%s\",\"angle\":%d,\"target\":%d,\"lo\":%d,\"hi\":%d}",
            i ? "," : "", joints[i].key, joints[i].label, joints[i].dn, joints[i].up, angle, target, lo, hi);
    }
    ADD("],\"motor\":%d,\"moving\":%s,\"nudge\":%d,\"gstep\":%d,",
        a.motor_speed, moving ? "true" : "false", NUDGE_DEG,
        GRIPPER_OPEN_US > GRIPPER_CLOSE_US ? GRIP_STEP_US : -GRIP_STEP_US);   // + = toward OPEN
    ADD("\"fsr\":{\"units\":%u,\"raw\":%u,\"zone_lo\":%u,\"zone_hi\":%u,\"safety\":%u,\"scale\":%d},",
        s.fsr_units, s.fsr_raw, FSR_ZONE_LO, FSR_ZONE_HI, FSR_SAFETY, FSR_BAR_MAX);
    ADD("\"mic\":{\"ok\":%s,\"level\":%lu,\"quiet\":%u,\"loud\":%u},",
        s.mic_ok ? "true" : "false", (unsigned long)s.mic_level, MIC_QUIET, MIC_LOUD);
    ADD("\"rec\":{\"state\":\"%s\",\"secs\":%u,\"id\":%lu},",
        s.rec_state == REC_READY ? "ready" : s.rec_state == REC_IDLE ? "idle" : "recording",
        REC_SECONDS, (unsigned long)s.rec_id);
    ADD("\"up\":%lu,\"wd\":%s,", (unsigned long)(xTaskGetTickCount() / configTICK_RATE_HZ),
        watchdog_caused_reboot() ? "true" : "false");   // uptime: if it drops back to 0 the Pico restarted
    ADD("\"stack\":{\"actuators\":%lu,\"sensors\":%lu,\"game\":%lu,\"net\":%lu},\"heap\":%u}",
        (unsigned long)actuators_stack_free_words(), (unsigned long)sensors_stack_free_words(),
        (unsigned long)game_stack_free_words(), (unsigned long)web_stack_free_words(),
        (unsigned)xPortGetFreeHeapSize());
#undef ADD
    return n < cap ? n : cap - 1;
}

// Finds name=value in a query string like "servo=elbow&delta=5" and copies the value.
static bool query_get(const char *query, const char *name, char *out, size_t cap) {
    size_t len = strlen(name);
    const char *p = query;
    while (p && *p) {
        if (strncmp(p, name, len) == 0 && p[len] == '=') {
            p += len + 1;
            size_t i = 0;
            while (*p && *p != '&' && *p != ' ' && i + 1 < cap) out[i++] = *p++;
            out[i] = '\0';
            return true;
        }
        p = strchr(p, '&');
        if (p) p++;
    }
    return false;
}

// Decides the answer to one request. req is the start of "GET /path?query HTTP/1.1".
// Three kinds of answer: the page itself (/), the last recording (/audio.wav), or a
// command followed by the current state as JSON (everything else).
static void handle_request(http_conn_t *c, const char *req) {
    char path[128] = "";                // "/step?servo=elbow&delta=5" -> path "/step", query "servo=..." 
    const char *sp = strchr(req, ' ');
    if (sp) {
        size_t i = 0;
        sp++;
        while (*sp && *sp != ' ' && i + 1 < sizeof path) path[i++] = *sp++;
        path[i] = '\0';
    }
    char *query = strchr(path, '?');
    if (query) *query++ = '\0';

    char key[16] = "", val[16] = "";
    int j = (query && query_get(query, "servo", key, sizeof key)) ? joint_by_key(key) : -1;

    if (strcmp(path, "/audio.wav") == 0) {      // the laptop AI downloads the 3 s recording
        const uint8_t *wav; size_t len;
        if (sensors_wav(&wav, &len)) {
            c->body = (const char *)wav;  c->body_len = len;
            c->head_len = (size_t)snprintf(c->head, sizeof c->head,
                "HTTP/1.1 200 OK\r\nContent-Type: audio/wav\r\nCache-Control: no-store\r\n"
                "Content-Length: %u\r\nConnection: close\r\n\r\n", (unsigned)len);
        } else {
            static const char none[] = "no recording yet";
            c->body = none;  c->body_len = sizeof none - 1;
            c->head_len = (size_t)snprintf(c->head, sizeof c->head,
                "HTTP/1.1 404 Not Found\r\nContent-Type: text/plain\r\nContent-Length: %u\r\n"
                "Connection: close\r\n\r\n", (unsigned)c->body_len);
        }
        return;
    }
    if (strcmp(path, "/") == 0) {                // the dashboard page (page.html, built into the firmware)
        c->body = PAGE;  c->body_len = sizeof PAGE - 1;
        c->head_len = (size_t)snprintf(c->head, sizeof c->head,
            "HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nContent-Length: %u\r\n"
            "Connection: close\r\n\r\n", (unsigned)c->body_len);
        return;
    }

    // Commands: turned into events for the game task (it decides if they are allowed now).
    if (strcmp(path, "/unlock") == 0 && query && query_get(query, "result", val, sizeof val)) {
        int r = strcmp(val, "correct") == 0 ? VOICE_CORRECT : strcmp(val, "wrong") == 0 ? VOICE_WRONG
              : strcmp(val, "unclear") == 0 ? VOICE_UNCLEAR : strcmp(val, "stranger") == 0 ? VOICE_STRANGER
              : strcmp(val, "bypass") == 0 ? VOICE_BYPASS     // B key on the page
              : VOICE_NO_SPEECH;
        game_post(EV_VOICE, r, 0);
    } else if (strcmp(path, "/record") == 0) {
        sensors_request_record();
    } else if (strcmp(path, "/start") == 0) {
        game_post(EV_START, 0, 0);
    } else if (strcmp(path, "/reset") == 0) {
        game_post(EV_RESET, 0, 0);
    } else if (strcmp(path, "/home") == 0) {
        game_post(EV_HOME, 0, 0);
    } else if (strcmp(path, "/grip") == 0 && query && query_get(query, "do", val, sizeof val)) {
        game_post(strcmp(val, "open") == 0 ? EV_GRIP_OPEN : EV_GRIP_CLOSE, 0, 0);
    } else if (strcmp(path, "/set") == 0 && j >= 0 && query_get(query, "angle", val, sizeof val)) {
        if (j == GRIPPER_INDEX) game_post(EV_GRIP_TO, atoi(val), 0);
        else                    game_post(EV_JOINT_SET, j, atoi(val));
    } else if (strcmp(path, "/step") == 0 && j >= 0 && query_get(query, "delta", val, sizeof val)) {
        if (j == GRIPPER_INDEX) game_post(EV_GRIP_STEP, atoi(val), 0);
        else                    game_post(EV_JOINT_STEP, j, atoi(val));
    } else if (strcmp(path, "/motor") == 0 && query && query_get(query, "dir", val, sizeof val)) {
        game_post(EV_MOTOR_TEST, atoi(val), 0);
    }

    c->body = c->json;
    c->body_len = state_json(c->json, sizeof c->json);
    c->head_len = (size_t)snprintf(c->head, sizeof c->head,
        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nCache-Control: no-store\r\n"
        "Access-Control-Allow-Origin: *\r\nContent-Length: %u\r\nConnection: close\r\n\r\n",
        (unsigned)c->body_len);
}

// ---- Connection life cycle ------------------------------------------------------------------
// on_accept -> on_recv (answer) -> send_more / on_sent (until everything is out) -> conn_close.
// on_poll closes connections that stall, on_err frees one lwIP has already dropped.

static void conn_free(http_conn_t *c) {   // unhook our callbacks, then free the memory
    if (c->pcb) {
        tcp_arg(c->pcb, NULL);  tcp_recv(c->pcb, NULL);  tcp_sent(c->pcb, NULL);
        tcp_err(c->pcb, NULL);  tcp_poll(c->pcb, NULL, 0);
    }
    vPortFree(c);                       // FreeRTOS heap (thread-safe)
}

static err_t conn_close(http_conn_t *c) {    // polite close; abort if lwIP can't close now
    struct tcp_pcb *pcb = c->pcb;
    err_t result = ERR_OK;
    conn_free(c);
    if (pcb && tcp_close(pcb) != ERR_OK) { tcp_abort(pcb); result = ERR_ABRT; }
    return result;
}

static bool all_written(const http_conn_t *c) {
    return c->head_sent >= c->head_len && c->body_sent >= c->body_len;
}

// Hands lwIP as much of the answer as fits in its send buffer right now. The 96 KB WAV
// does not fit at once: on_sent() calls this again each time the browser confirms data.
static void send_more(http_conn_t *c) {
    while (!all_written(c)) {
        u16_t space = tcp_sndbuf(c->pcb);
        if (space == 0) break;
        bool in_head = c->head_sent < c->head_len;
        const char *src = in_head ? c->head + c->head_sent : c->body + c->body_sent;
        size_t left = in_head ? c->head_len - c->head_sent : c->body_len - c->body_sent;
        u16_t n = (u16_t)(left < space ? left : space);
        if (tcp_write(c->pcb, src, n, TCP_WRITE_FLAG_COPY) != ERR_OK) break;
        if (in_head) c->head_sent += n; else c->body_sent += n;
    }
    tcp_output(c->pcb);
}

static err_t on_sent(void *arg, struct tcp_pcb *pcb, u16_t len) {   // the other side received data
    (void)len;
    http_conn_t *c = arg;
    if (!c) return ERR_OK;
    send_more(c);
    if (all_written(c) && tcp_sndbuf(pcb) == TCP_SND_BUF) return conn_close(c);
    return ERR_OK;
}

static err_t on_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err) {   // request arrived
    http_conn_t *c = arg;
    if (!c) { if (p) pbuf_free(p); return ERR_OK; }
    if (!p || err != ERR_OK) { if (p) pbuf_free(p); return conn_close(c); }
    tcp_recved(pcb, p->tot_len);
    if (!c->responded) {
        char req[256];
        u16_t n = pbuf_copy_partial(p, req, sizeof req - 1, 0);
        req[n] = '\0';
        c->responded = true;
        handle_request(c, req);
        send_more(c);
    }
    pbuf_free(p);
    return ERR_OK;
}

static void on_err(void *arg, err_t err) {  // connection broken (lwIP already freed the pcb)
    (void)err;
    http_conn_t *c = arg;
    if (c) { c->pcb = NULL; vPortFree(c); }
}

static err_t on_poll(void *arg, struct tcp_pcb *pcb) {   // every ~5 s: retry sending or give up
    (void)pcb;
    http_conn_t *c = arg;
    if (!c) return ERR_OK;
    if (c->responded && !all_written(c)) { send_more(c); return ERR_OK; }
    return conn_close(c);
}

static err_t on_accept(void *arg, struct tcp_pcb *pcb, err_t err) {   // new connection: give it a record
    (void)arg;
    if (err != ERR_OK || !pcb) return ERR_VAL;
    http_conn_t *c = pvPortMalloc(sizeof *c);
    if (!c) { tcp_abort(pcb); return ERR_ABRT; }
    memset(c, 0, sizeof *c);
    c->pcb = pcb;
    tcp_arg(pcb, c);  tcp_recv(pcb, on_recv);  tcp_sent(pcb, on_sent);
    tcp_err(pcb, on_err);  tcp_poll(pcb, on_poll, 10);
    return ERR_OK;
}

static bool http_start(void) {          // listen on port 80
    cyw43_arch_lwip_begin();            // lock lwIP's core
    struct tcp_pcb *pcb = tcp_new_ip_type(IPADDR_TYPE_ANY);
    bool ok = pcb && tcp_bind(pcb, IP_ANY_TYPE, HTTP_PORT) == ERR_OK;
    if (ok) {
        struct tcp_pcb *listener = tcp_listen_with_backlog(pcb, 4);
        ok = listener != NULL;
        if (ok) tcp_accept(listener, on_accept);
    }
    cyw43_arch_lwip_end();
    return ok;
}

// ---- Wi-Fi --------------------------------------------------------------------------------
static const char *wifi_error_text(int err) {
    switch (err) {
    case PICO_ERROR_BADAUTH:        return "wrong password";
    case PICO_ERROR_TIMEOUT:        return "timed out - network not found (name typo? 5 GHz only? out of range?)";
    case PICO_ERROR_CONNECT_FAILED: return "connection refused by the network";
    default:                        return "unknown error";
    }
}

// Tries the network in wifi_config.h (first WPA2, then WPA2/WPA3). False = use our own network.
static bool wifi_join(void) {
    static const uint32_t auth_modes[] = { CYW43_AUTH_WPA2_AES_PSK, CYW43_AUTH_WPA3_WPA2_AES_PSK };
    static const char *auth_names[]    = { "WPA2", "WPA2/WPA3" };
    if (strlen(WIFI_SSID) == 0) { printf("WIFI_SSID is empty - using the Pico's own network.\n"); return false; }
    printf("Connecting to Wi-Fi \"%s\"...\n", WIFI_SSID);
    for (int attempt = 0; attempt < WIFI_JOIN_ATTEMPTS; attempt++) {
        int m = attempt % 2;
        int err = cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD, auth_modes[m], 20000);  // this task sleeps meanwhile
        if (err == 0) { printf("Connected (%s).\n", auth_names[m]); return true; }
        printf("  %s attempt failed: %s (%d)\n", auth_names[m], wifi_error_text(err), err);
    }
    return false;
}

// Access-point mode: the Pico becomes the router (192.168.4.1) and hands out addresses
// with the small DHCP server in dhcp_server.c.
static struct netif *start_own_network(void) {
    cyw43_arch_disable_sta_mode();
    cyw43_arch_enable_ap_mode(AP_SSID, AP_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
    struct netif *ap = &cyw43_state.netif[CYW43_ITF_AP];
    cyw43_arch_lwip_begin();
    bool ok = dhcp_server_start(ap);
    cyw43_arch_lwip_end();
    printf("Started own Wi-Fi \"%s\" (password \"%s\")%s\n", AP_SSID, AP_PASSWORD, ok ? "" : " - DHCP FAILED");
    return ap;
}

// ---- Net task ----------------------------------------------------------------------------------
static TaskHandle_t task;

static void net_task(void *arg) {
    (void)arg;
    for (int i = 0; i < 50 && !stdio_usb_connected(); i++) vTaskDelay(pdMS_TO_TICKS(100));  // up to 5 s for the serial monitor
    printf("\n=== Neural Calibrator - MS3 (FreeRTOS) ===\n");
    printf("Start-up reason: %s\n", watchdog_caused_reboot()
           ? "WATCHDOG (the program froze or hit a fault and restarted itself)"
           : "power-on / reset button (a power dip from the servos looks like this too)");

    if (cyw43_arch_init()) {            // must run inside a task with lwIP + FreeRTOS
        printf("Wi-Fi chip failed to start\n");
        vTaskDelete(NULL);
    }
    cyw43_arch_enable_sta_mode();
    struct netif *net = &cyw43_state.netif[CYW43_ITF_STA];
    bool own = !wifi_join();
    if (own) net = start_own_network();
    // Power saving OFF: by default the Wi-Fi chip naps between beacons, and in access-point
    // mode that makes laptops/phones drop the connection every so often.
    cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);      // onboard LED on = network up

    if (!http_start()) { printf("Web server failed to start\n"); vTaskDelete(NULL); }

    for (;;) {                          // remind the address every 10 s
        if (own) printf("Join Wi-Fi \"%s\" (password \"%s\"), then open http://%s\n",
                        AP_SSID, AP_PASSWORD, ip4addr_ntoa(netif_ip4_addr(net)));
        else     printf("Open http://%s\n", ip4addr_ntoa(netif_ip4_addr(net)));
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

bool web_start(void) {
    return xTaskCreate(net_task, "net", WEB_STACK_WORDS, NULL, WEB_PRIORITY, &task) == pdPASS;
}

uint32_t web_stack_free_words(void) {
    return task ? (uint32_t)uxTaskGetStackHighWaterMark(task) : 0u;
}
