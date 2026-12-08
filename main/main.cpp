// M5Dial -> QMX CAT controller, v3
//   Screens: VFO / CW / AUDIO / PAN (spectrum or 3D, button at top) / INFO (startup splash)
//   3D: perspective waterfall of the PAN spectrum, newest at the front, history receding
//   PAN: IQ spectrum, dial +/-3..12 kHz (tap the edge labels) (QMX IQ mode on while the screen is open)
//   Wi-Fi: joins the saved network, else runs access point "QMX-Dial" with a setup page at
//   http://192.168.4.1 . CAT server (Hamlib rigctld protocol) on port 4532 either way.
//   INFO screen long-touch = start Wi-Fi setup.
//   RX audio: VBAN stream "Stream1" (12 kHz mono) to the CAT client's PC, UDP 6980, when IQ mode is off.
//   TX audio: VBAN INT16 stream from that PC on UDP 6981 -> QMX USB audio input.
//   Safety: CAT PTT is dropped if the PC's audio stops for 1 s.
//   (swipe left/right, or long-press the knob)
//   CW screen: speed, CW center (QMX moves offset + sidetone with it), filter width
//              (filter choices = filters enabled in "Choose filters")
//   VFO taps: mode button = next mode, VFO button = A/B/SPLIT,
//             band button = next band, frequency digit = step,
//             RIT button = on/off (long-press: knob adjusts offset; long-press again: zero)
//   Band stack, radio profiles saved in NVS, step-grid tuning
// ESP-IDF v6, components: m5stack/m5unified, espressif/usb_host_cdc_acm (>=2.2.0)
// sdkconfig: CONFIG_USB_HOST_CONTROL_TRANSFER_MAX_SIZE=2048

#include <M5Unified.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include "freertos/queue.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/pulse_cnt.h"
#include "driver/gpio.h"
#include "usb/usb_host.h"
#include "usb/cdc_acm_host.h"
#include "usb/uac_host.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "lwip/sockets.h"
#include "esp_http_server.h"
#if __has_include("secrets.h")
#include "secrets.h"                        // optional defaults: WIFI_SSID / WIFI_PASS / AP_PASS
#endif
#ifndef AP_PASS
#define AP_PASS "qmxdial73"                 // access-point password (8+ characters)
#endif
#define AP_SSID "QMX-Dial"
#include <math.h>

// ---------------- settings ----------------
#define QMX_CDC_IF  5               // fallback only; the CDC interface is auto-detected
#define ENC_A       GPIO_NUM_40
#define ENC_B       GPIO_NUM_41

static uint32_t ms() { return (uint32_t)(esp_timer_get_time() / 1000); }

// ---------------- radio profiles ----------------
struct radio_t {
    const char *name;
    uint32_t fmin, fmax;            // bands outside this range are hidden on the BAND screen
    const char *modes;              // tap-to-cycle mode list, Kenwood MD codes
};
static const radio_t radios[] = {
    {"QMX",   14000000, 29700000, "3216"},   // high-band QMX: 20/17/15/12/10m
    {"QMX+",   1800000, 54000000, "3216"},
    {"QDX",    3500000, 30000000, "6"},
    {"TS-480", 1800000, 54000000, "3214"},
};
static constexpr int NRADIOS = sizeof(radios) / sizeof(radios[0]);
static int radio_idx = 0;
static const radio_t &R() { return radios[radio_idx]; }

// ---------------- bands ----------------
struct band_t { const char *name; uint32_t lo, hi, def; };
static const band_t bands[] = {          // def = QRP CW calling frequencies; add 60m if you use it
    {"160m",  1800000,  2000000,  1836000},
    {"80m",   3500000,  4000000,  3560000},
    {"40m",   7000000,  7300000,  7030000},
    {"30m",  10100000, 10150000, 10116000},
    {"20m",  14000000, 14350000, 14060000},
    {"17m",  18068000, 18168000, 18086000},
    {"15m",  21000000, 21450000, 21060000},
    {"12m",  24890000, 24990000, 24906000},
    {"10m",  28000000, 29700000, 28060000},
    {"6m",   50000000, 54000000, 50060000},
};
static constexpr int NBANDS = sizeof(bands) / sizeof(bands[0]);
static uint32_t band_last[NBANDS];       // band stack: last frequency used on each band

static int band_of(uint32_t f)
{
    for (int i = 0; i < NBANDS; i++)
        if (f >= bands[i].lo && f <= bands[i].hi) return i;
    return -1;
}
// Bands the radio reports in its "Band config." menu (metres, e.g. 20, 17 ...). Until they are
// read, the radio profile's frequency range is used.
static int radio_bands[16];
static int n_radio_bands = 0;

static bool band_visible(int i)
{
    if (n_radio_bands > 0) {
        int m = atoi(bands[i].name);                 // "20m" -> 20
        for (int k = 0; k < n_radio_bands; k++) if (radio_bands[k] == m) return true;
        return false;
    }
    return bands[i].lo >= R().fmin && bands[i].hi <= R().fmax;
}

// ---------------- settings storage (NVS) ----------------
static void settings_save_u8(const char *key, uint8_t v)
{
    nvs_handle_t h;
    if (nvs_open("qmxctl", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, key, v);
        nvs_commit(h);
        nvs_close(h);
    }
}

static bool tx_regen_saved = true;          // loaded before the audio code starts
static uint8_t pan_span_saved = 1;          // PAN/3D range level 0..3 = +/-3, 6, 9, 12 kHz

static void settings_load()
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    nvs_handle_t h;
    if (nvs_open("qmxctl", NVS_READONLY, &h) == ESP_OK) {
        uint8_t r = 0;
        if (nvs_get_u8(h, "radio", &r) == ESP_OK && r < NRADIOS) radio_idx = r;
        uint8_t tr = 1;
        if (nvs_get_u8(h, "txboost", &tr) == ESP_OK) tx_regen_saved = tr != 0;
        uint8_t ps = 1;
        if (nvs_get_u8(h, "panspan", &ps) == ESP_OK && ps < 4) pan_span_saved = ps;
        nvs_close(h);
    }
}

// ---------------- encoder ----------------
static pcnt_unit_handle_t enc;

static void encoder_init()
{
    pcnt_unit_config_t ucfg = {};
    ucfg.low_limit  = -10000;
    ucfg.high_limit =  10000;
    ucfg.flags.accum_count = 1;
    ESP_ERROR_CHECK(pcnt_new_unit(&ucfg, &enc));

    pcnt_glitch_filter_config_t flt = {};
    flt.max_glitch_ns = 1000;
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(enc, &flt));

    pcnt_chan_config_t a = {}; a.edge_gpio_num = ENC_A; a.level_gpio_num = ENC_B;
    pcnt_chan_config_t b = {}; b.edge_gpio_num = ENC_B; b.level_gpio_num = ENC_A;
    pcnt_channel_handle_t ca, cb;
    ESP_ERROR_CHECK(pcnt_new_channel(enc, &a, &ca));
    ESP_ERROR_CHECK(pcnt_new_channel(enc, &b, &cb));
    pcnt_channel_set_edge_action(ca, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(ca, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_channel_set_edge_action(cb, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(cb, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    pcnt_unit_add_watch_point(enc, ucfg.low_limit);
    pcnt_unit_add_watch_point(enc, ucfg.high_limit);

    gpio_set_pull_mode(ENC_A, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(ENC_B, GPIO_PULLUP_ONLY);

    ESP_ERROR_CHECK(pcnt_unit_enable(enc));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(enc));
    ESP_ERROR_CHECK(pcnt_unit_start(enc));
}

static int detents()
{
    int c = 0;
    pcnt_unit_get_count(enc, &c);
    return (c >= 0) ? c / 4 : (c - 3) / 4;
}

// ---------------- USB host / CAT ----------------
#define USB_FIFO_RX    108                  // see usb_init(): total must fit the S3's FIFO (200 lines)
#define USB_FIFO_PTX   76
#define USB_FIFO_NPTX  16
typedef struct { char s[96]; } reply_t;        // one complete CAT reply

static QueueHandle_t rxq;
static cdc_acm_dev_hdl_t qmx = nullptr;
static volatile bool qmx_gone = true;
static volatile bool connected = false;

static volatile uint16_t seen_vid = 0, seen_pid = 0;
static volatile int seen_ifaces = 0;
static volatile int cdc_if = -1;
static volatile int open_if = -1;             // interface actually opened

static void usb_lib_task(void *)
{
    while (true) {
        uint32_t flags = 0;
        usb_host_lib_handle_events(portMAX_DELAY, &flags);
        if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) usb_host_device_free_all();
    }
}

static void on_new_dev(usb_device_handle_t h)
{
    const usb_device_desc_t *dd;
    if (usb_host_get_device_descriptor(h, &dd) == ESP_OK) {
        seen_vid = dd->idVendor;
        seen_pid = dd->idProduct;
    }
    const usb_config_desc_t *cfg;
    if (usb_host_get_active_config_descriptor(h, &cfg) == ESP_OK) {
        const uint8_t *p = (const uint8_t *)cfg;
        int off = 0, n = 0, first_cdc = -1;
        while (off + 1 < cfg->wTotalLength) {
            uint8_t len = p[off], type = p[off + 1];
            if (len == 0) break;
            if (type == 0x04 && p[off + 3] == 0) {            // interface descriptor, alt 0
                n++;
                if (p[off + 5] == 0x02 && first_cdc < 0)      // CDC Communications class
                    first_cdc = p[off + 2];
            }
            off += len;
        }
        seen_ifaces = n;
        cdc_if = first_cdc;
    }
}

static bool on_rx(const uint8_t *data, size_t len, void *)
{
    static reply_t cur;
    static size_t n = 0;
    for (size_t i = 0; i < len; i++) {
        char c = (char)data[i];
        if (c == '\r' || c == '\n') continue;
        if (n < sizeof(cur.s) - 1) cur.s[n++] = c;
        if (c == ';') {
            cur.s[n] = 0;
            xQueueSend(rxq, &cur, 0);
            n = 0;
        }
    }
    return true;
}

static void on_event(const cdc_acm_host_dev_event_data_t *ev, void *)
{
    if (ev->type == CDC_ACM_HOST_DEVICE_DISCONNECTED) {
        qmx_gone = true;
        connected = false;
        cdc_acm_host_close(ev->data.cdc_hdl);
    }
}

static bool qmx_open()
{
    cdc_acm_host_device_config_t dc = {};
    dc.connection_timeout_ms = 1000;
    dc.out_buffer_size = 128;
    dc.in_buffer_size = 128;
    dc.event_cb = on_event;
    dc.data_cb = on_rx;
    dc.user_arg = nullptr;
    int iface = (cdc_if >= 0) ? cdc_if : QMX_CDC_IF;
    cdc_acm_dev_hdl_t h = nullptr;
    if (cdc_acm_host_open(CDC_HOST_ANY_VID, CDC_HOST_ANY_PID, iface, &dc, &h) != ESP_OK) return false;
    qmx = h;
    open_if = iface;
    qmx_gone = false;
    connected = true;
    return true;
}

// Keeps (re)connecting in the background so the UI never blocks
static void usb_connect_task(void *)
{
    while (true) {
        if (!connected || qmx_gone) {
            qmx = nullptr;
            connected = false;
            if (!qmx_open()) vTaskDelay(pdMS_TO_TICKS(500));
        } else {
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }
}

static void usb_init()
{
    usb_host_config_t hc = {};
    hc.skip_phy_setup = false;
    hc.intr_flags = ESP_INTR_FLAG_LEVEL1;
    // Custom USB FIFO split (32-bit lines). The default split can't hold the QMX's isochronous
    // audio in BOTH directions (~288-294 bytes/ms each), so playback failed with NOT_SUPPORTED.
    //   RX 108 lines (432 B): audio IN packets + CDC/control IN
    //   PTX 76 lines (304 B): audio OUT packet (playback to the QMX)
    //   NPTX 16 lines (64 B): CDC bulk OUT / control OUT (64-byte packets)
    hc.fifo_settings_custom.rx_fifo_lines = USB_FIFO_RX;
    hc.fifo_settings_custom.ptx_fifo_lines = USB_FIFO_PTX;
    hc.fifo_settings_custom.nptx_fifo_lines = USB_FIFO_NPTX;
    ESP_ERROR_CHECK(usb_host_install(&hc));
    xTaskCreate(usb_lib_task, "usb_lib", 4096, nullptr, 10, nullptr);

    cdc_acm_host_driver_config_t drv = {};
    drv.driver_task_stack_size = 4096;
    drv.driver_task_priority = 10;
    drv.xCoreID = 0;
    drv.new_dev_cb = on_new_dev;
    ESP_ERROR_CHECK(cdc_acm_host_install(&drv));

    xTaskCreate(usb_connect_task, "usb_conn", 4096, nullptr, 5, nullptr);
}
static void pan_audio_init();

// Never send CR/LF: a carriage return drops the QMX port into its menu
static void cat_send(const char *cmd)
{
    cdc_acm_dev_hdl_t h = qmx;
    if (!h || !connected || qmx_gone) return;
    cdc_acm_host_data_tx_blocking(h, (const uint8_t *)cmd, strlen(cmd), 200);
}


// ---------------- PAN: USB audio (IQ) + FFT ----------------
// The QMX's sound card streams 48 kHz, 24-bit stereo. In IQ mode (Q91;) left/right are I/Q,
// so an FFT of them is the spectrum +/-24 kHz around the receiver's LO.
#define PAN_N        1024                   // FFT size -> 46.9 Hz per bin
#define PAN_AVG      3                      // FFTs averaged per display update (~15 fps)
// Hz shown across the screen, symmetric about the dial: 6000..24000 = +/-3..+/-12 kHz.
// +/-12 kHz is the most the 48 kHz IQ stream allows around the dial (it sits 12 kHz above
// the IQ centre), and at that width the left edge reaches the IQ centre (DC spike).
#define PAN_SPAN_STEP 6000
#define PAN_SPAN_LEVELS 4
static volatile int pan_span = 12000;
#define PAN_W        240                    // display columns
#define PAN_SWAP_IQ  0                      // set 1 if the spectrum is mirrored
#define PAN_LO_OFS   12000                  // Hz: dial freq minus IQ centre (QMX uses a ~12 kHz low IF)

struct uac_evt_t { bool driver; int event; uint8_t addr, iface; uac_host_device_handle_t h; };
static QueueHandle_t uac_q;
static volatile bool pan_active = false;    // PAN screen showing -> run the FFT
static volatile bool pan_audio_ok = false;  // audio stream running
static volatile bool pan_ready = false;     // new pan_px[] available for the UI
static float pan_px[PAN_W];                 // dB per display column (published)
static volatile int  pan_rate = 48000;

static float fft_re[PAN_N], fft_im[PAN_N], pan_win[PAN_N], pan_acc[PAN_N];
static float tw_c[PAN_N / 2], tw_s[PAN_N / 2];
static uint16_t bitrev[PAN_N];

static void fft_init()
{
    int bits = 0;
    while ((1 << bits) < PAN_N) bits++;
    for (int i = 0; i < PAN_N; i++) {
        int r = 0;
        for (int b = 0; b < bits; b++) if (i & (1 << b)) r |= 1 << (bits - 1 - b);
        bitrev[i] = r;
        pan_win[i] = 0.5f - 0.5f * cosf(2 * (float)M_PI * i / (PAN_N - 1));   // Hann
    }
    for (int i = 0; i < PAN_N / 2; i++) {
        tw_c[i] = cosf(2 * (float)M_PI * i / PAN_N);
        tw_s[i] = -sinf(2 * (float)M_PI * i / PAN_N);
    }
}

static void fft_run()                       // in place, radix-2
{
    for (int i = 0; i < PAN_N; i++) {
        int j = bitrev[i];
        if (j > i) {
            float t = fft_re[i]; fft_re[i] = fft_re[j]; fft_re[j] = t;
            t = fft_im[i]; fft_im[i] = fft_im[j]; fft_im[j] = t;
        }
    }
    for (int len = 2; len <= PAN_N; len <<= 1) {
        int half = len / 2, step = PAN_N / len;
        for (int i = 0; i < PAN_N; i += len) {
            for (int k = 0; k < half; k++) {
                float wr = tw_c[k * step], wi = tw_s[k * step];
                int a = i + k, b = a + half;
                float xr = fft_re[b] * wr - fft_im[b] * wi;
                float xi = fft_re[b] * wi + fft_im[b] * wr;
                fft_re[b] = fft_re[a] - xr; fft_im[b] = fft_im[a] - xi;
                fft_re[a] += xr;            fft_im[a] += xi;
            }
        }
    }
}

// ---- RX audio to the PC over Wi-Fi (VBAN) ----
// When a CAT client (e.g. WSJT-X) is connected and IQ mode is off, the QMX's demodulated audio
// is filtered, decimated 48 kHz -> 12 kHz mono 16-bit, and sent as VBAN stream "Stream1" to the
// client's IP address, UDP port 6980.
#define VBAN_PORT     6980                  // RX audio: Dial -> PC (VBAN Receptor)
#define VBAN_TX_PORT  6981                  // TX audio: PC (VBAN Talkie) -> Dial
#define VBAN_STREAM   "Stream1"             // VBAN Receptor's default stream name
#define VBAN_NS       256                   // samples per packet (21 ms at 12 kHz)
#define VBAN_DECIM    4                     // 48 kHz -> 12 kHz
#define VBAN_TAPS     31
static volatile uint32_t vban_ip = 0;       // destination (network byte order); 0 = off
static volatile uint32_t vban_last_t = 0;   // last packet sent (for the INFO screen)
static float vban_fir[VBAN_TAPS];

static void vban_init()
{
    // Windowed-sinc low-pass, cutoff 5 kHz at 48 kHz (passes the 3 kHz audio, stops aliasing)
    const float fc = 5000.0f / 48000.0f;
    float sum = 0;
    for (int i = 0; i < VBAN_TAPS; i++) {
        int m = i - (VBAN_TAPS - 1) / 2;
        float h = (m == 0) ? 2 * fc : sinf(2 * (float)M_PI * fc * m) / ((float)M_PI * m);
        h *= 0.54f - 0.46f * cosf(2 * (float)M_PI * i / (VBAN_TAPS - 1));      // Hamming
        vban_fir[i] = h;
        sum += h;
    }
    for (int i = 0; i < VBAN_TAPS; i++) vban_fir[i] /= sum;
}

// Feed one 48 kHz sample (full scale +/-1); sends a packet every VBAN_NS output samples
static void vban_push(float x)
{
    static float hist[VBAN_TAPS];
    static int hp = 0, dec = 0, n = 0, sock = -1;
    static uint32_t frame = 0;
    static uint8_t pkt[28 + VBAN_NS * 2];

    hist[hp] = x;
    hp = (hp + 1) % VBAN_TAPS;
    if (++dec < VBAN_DECIM) return;
    dec = 0;

    float y = 0;                                            // FIR at the decimated rate only
    for (int i = 0; i < VBAN_TAPS; i++) y += vban_fir[i] * hist[(hp + i) % VBAN_TAPS];
    int v = (int)lroundf(y * 32767.0f);
    if (v > 32767) v = 32767;
    if (v < -32768) v = -32768;
    pkt[28 + n * 2] = (uint8_t)(v & 0xff);
    pkt[28 + n * 2 + 1] = (uint8_t)((v >> 8) & 0xff);
    if (++n < VBAN_NS) return;
    n = 0;

    uint32_t ip = vban_ip;
    if (!ip) return;
    if (sock < 0) sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) return;
    memcpy(pkt, "VBAN", 4);
    pkt[4] = 1;                                             // audio, sample-rate index 1 = 12000
    pkt[5] = VBAN_NS - 1;                                   // samples per frame - 1
    pkt[6] = 0;                                             // channels - 1 (mono)
    pkt[7] = 1;                                             // INT16, PCM
    memset(pkt + 8, 0, 16);
    memcpy(pkt + 8, VBAN_STREAM, strlen(VBAN_STREAM));      // stream name
    memcpy(pkt + 24, &frame, 4);                            // frame counter (little-endian)
    frame++;
    struct sockaddr_in to = {};
    to.sin_family = AF_INET;
    to.sin_port = htons(VBAN_PORT);
    to.sin_addr.s_addr = ip;
    sendto(sock, pkt, sizeof(pkt), 0, (struct sockaddr *)&to, sizeof(to));
    vban_last_t = ms();
}

// ---- TX audio from the PC over Wi-Fi (VBAN) -> QMX USB audio input ----
// Accepts a VBAN INT16 stream (any channel count; first channel used; common sample rates)
// on UDP 6981 from the CAT client's PC. A jitter buffer absorbs Wi-Fi timing; the audio is
// resampled to 48 kHz and played into the QMX's USB sound card input.
#define TXR_N        12288                  // jitter buffer, source samples (1 s at 12 kHz)
#define TX_PREFILL_MS 200                   // buffer this much before starting playout
static volatile bool tx_digi = false;       // set from the radio mode (DIGI / DIGI-R)
static volatile bool test_tone = false;     // INFO screen knob press: 10 s, 1500 Hz internal tone
static int16_t txr[TXR_N];
static volatile uint32_t txr_w = 0, txr_r = 0;
static volatile int txr_rate = 12000;
static volatile uint32_t vban_rx_last_t = 0;   // last usable VBAN packet from the PC
static volatile uint32_t vban_any_t = 0;       // last VBAN packet of any kind from the PC
static volatile int vban_any_fmt = -1, vban_any_rate = 0, vban_any_ok = 0;  // for the INFO screen
static volatile int vban_sps = 0;              // samples per second actually received (per channel)
static uac_host_device_handle_t volatile spk = nullptr;
static volatile int spk_ch = 2, spk_sub = 3;
static volatile int spk_seen = 0;             // QMX offered a playback interface
static volatile int spk_step = 0;             // where opening it failed: 1 open, 2 format, 3 start
static volatile int spk_err = 0;              // esp_err_t of that step
static volatile int spk_fmt = 0;              // first alt setting: ch*100 + bits (diagnostics)
static volatile int spk_vol = -1;             // playback volume the QMX reports (0-100)
static volatile int play_peak_db = -99;       // level of audio sent to the QMX (dBFS, last 0.5 s)
static volatile uint32_t play_underruns = 0;  // jitter-buffer underruns while playing (gaps in audio)

static int vban_rate(int idx)
{
    static const int sr[] = {6000, 12000, 24000, 48000, 96000, 192000, 384000, 8000, 16000,
                             32000, 64000, 128000, 256000, 512000, 11025, 22050, 44100,
                             88200, 176400, 352800, 705600};
    return (idx >= 0 && idx < (int)(sizeof(sr) / sizeof(sr[0]))) ? sr[idx] : 0;
}

static void vban_rx_task(void *)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in a = {};
    a.sin_family = AF_INET;
    a.sin_port = htons(VBAN_TX_PORT);
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (sock < 0 || bind(sock, (struct sockaddr *)&a, sizeof(a)) != 0) { vTaskDelete(nullptr); return; }
    static uint8_t pkt[1500];
    while (true) {
        struct sockaddr_in from;
        socklen_t fl = sizeof(from);
        int n = recvfrom(sock, pkt, sizeof(pkt), 0, (struct sockaddr *)&from, &fl);
        if (n < 28 || memcmp(pkt, "VBAN", 4) != 0) continue;
        if (!vban_ip || from.sin_addr.s_addr != vban_ip) continue;   // only the CAT client's PC
        if ((pkt[4] & 0xE0) != 0) continue;                          // audio sub-protocol only
        int fmt = pkt[7];
        int rate = vban_rate(pkt[4] & 0x1F);
        vban_any_t = ms();
        vban_any_fmt = fmt;
        vban_any_rate = rate;
        // PCM only (codec bits 0); data types: 1 INT16, 2 INT24, 3 INT32, 4 FLOAT32
        int bps = 0;
        switch (fmt & 0x07) { case 1: bps = 2; break; case 2: bps = 3; break;
                              case 3: case 4: bps = 4; break; }
        int ns = pkt[5] + 1, nc = pkt[6] + 1;
        if ((fmt & 0xF0) != 0 || !bps || !rate || n < 28 + ns * nc * bps) { vban_any_ok = 0; continue; }
        vban_any_ok = 1;
        if (rate != txr_rate) { txr_rate = rate; txr_r = txr_w; }     // format change: flush
        const uint8_t *d = pkt + 28;
        for (int i = 0; i < ns; i++) {
            if (txr_w - txr_r >= TXR_N) break;                       // full: drop the rest
            const uint8_t *q = d + i * nc * bps;                     // first channel
            int16_t v;
            switch (fmt & 0x07) {
                case 1:  v = (int16_t)(q[0] | (q[1] << 8)); break;
                case 2:  v = (int16_t)(q[1] | (q[2] << 8)); break;   // top 16 of 24 bits
                case 3:  v = (int16_t)(q[2] | (q[3] << 8)); break;   // top 16 of 32 bits
                default: {                                           // FLOAT32
                    float f;
                    memcpy(&f, q, 4);
                    if (f > 1) f = 1;
                    if (f < -1) f = -1;
                    v = (int16_t)(f * 32767.0f);
                    break;
                }
            }
            txr[txr_w % TXR_N] = v;
            txr_w = txr_w + 1;
        }
        vban_rx_last_t = ms();
        {
            static uint32_t cnt = 0, t0 = 0;
            uint32_t t = ms();
            cnt += ns;
            if (!t0) t0 = t;
            if (t - t0 >= 2000) { vban_sps = (int)(cnt * 1000ULL / (t - t0)); cnt = 0; t0 = t; }
        }
    }
}

// Writes 10 ms blocks to the QMX continuously (silence when there's no audio); the blocking
// write paces this task to the USB audio clock.
//
// DIGI modes: the PC audio is not passed through. Its tone frequency is measured (zero
// crossings) and a clean sine at that frequency is sent instead - which is exactly how the QMX
// itself transmits in DIGI (single tone, frequency measured from the audio). Distortion from
// Wi-Fi, resampling or the PC's audio chain can no longer stop the QMX from keying.
// Other modes (SSB voice): the audio is passed through unchanged.
static volatile int tx_freq_meas = 0;       // measured PC tone frequency, Hz (for INFO)
static volatile bool tx_regen = true;       // DIGI: true = BOOST (clean regenerated tone),
                                            // false = PASS (passthrough). INFO button, saved.

static void tx_audio_task(void *)
{
    static uint8_t out[480 * 2 * 4];         // 10 ms at 48 kHz, up to stereo 32-bit
    bool playing = false;
    float frac = 0;
    int32_t pk = 0;
    uint32_t pk_t = ms();
    int conceal = 0;                         // samples spent bridging an underrun
    const int CONCEAL_MAX = 48000 * 3 / 10;  // give up after 300 ms of missing audio

    // tone tracker (DIGI)
    float xprev = 0, env = 0, freq = 0, ph = 0;
    double n = 0, last_zc = -1;
    static float hist_pass[480];             // passthrough concealment (non-DIGI)
    int hpos = 0;

    while (true) {
        uac_host_device_handle_t h = spk;
        if (!h) { playing = false; vTaskDelay(pdMS_TO_TICKS(100)); continue; }
        int ch = spk_ch, sub = spk_sub, fb = ch * sub;
        float step = txr_rate / 48000.0f;
        uint32_t avail = txr_w - txr_r;
        if (!playing && avail >= (uint32_t)(txr_rate * TX_PREFILL_MS / 1000)) { playing = true; frac = 0; }

        for (int f = 0; f < 480; f++) {
            float y = 0;                                         // output, full scale +/-1
            if (test_tone) {                                     // INFO-screen test tone
                static float tph = 0;
                tph += 2 * (float)M_PI * 1500.0f / 48000.0f;
                if (tph > 2 * (float)M_PI) tph -= 2 * (float)M_PI;
                y = 0.9f * sinf(tph);
            } else if (playing) {
                bool have = txr_w - txr_r >= 2;
                float x = 0;
                if (have) {
                    conceal = 0;
                    float s0 = txr[txr_r % TXR_N], s1 = txr[(txr_r + 1) % TXR_N];
                    x = (s0 + (s1 - s0) * frac) * (1.0f / 32768.0f);
                    frac += step;
                    while (frac >= 1.0f && txr_w - txr_r >= 2) { frac -= 1.0f; txr_r = txr_r + 1; }
                } else {
                    if (conceal == 0) play_underruns = play_underruns + 1;
                    if (++conceal > CONCEAL_MAX) { playing = false; conceal = 0; }
                }

                if (tx_digi && tx_regen) {
                    if (have) {
                        float ax = fabsf(x);
                        env = ax > env ? ax : env * 0.9995f;      // peak follower (~40 ms decay)
                        if (xprev < 0 && x >= 0 && x != xprev) {  // rising zero crossing
                            double zc = n - 1 + (double)(-xprev / (x - xprev));
                            if (last_zc >= 0) {
                                double per = zc - last_zc;        // samples per cycle
                                if (per > 48000.0 / 4000 && per < 48000.0 / 100) {
                                    float fr = (float)(48000.0 / per);
                                    // follow quickly, but ignore single wild readings
                                    freq = (freq == 0 || fabsf(fr - freq) > 50) ? fr
                                                                                 : freq * 0.6f + fr * 0.4f;
                                }
                            }
                            last_zc = zc;
                        }
                        xprev = x;
                        n += 1;
                    }
                    // tone present (above -50 dBFS) -> clean sine; bridge gaps at the last frequency
                    bool on = freq > 0 && (env > 0.003f || (!have && conceal > 0 && playing));
                    if (on) {
                        ph += 2 * (float)M_PI * freq / 48000.0f;
                        if (ph > 2 * (float)M_PI) ph -= 2 * (float)M_PI;
                        y = 0.9f * sinf(ph);
                    }
                    if (env < 0.001f) freq = 0;                   // silence: forget the tone
                } else {
                    if (have) { y = x; hist_pass[hpos] = x; hpos = (hpos + 1) % 480; }
                    else if (playing) y = hist_pass[(hpos + conceal) % 480];
                }
            }
            if (y > pk / 2147483648.0f) pk = (int32_t)(y * 2147483647.0f);
            if (-y > pk / 2147483648.0f) pk = (int32_t)(-y * 2147483647.0f);
            int32_t v = (int32_t)(y * 2147483647.0f);
            uint8_t *o = out + f * fb;
            for (int c = 0; c < ch; c++, o += sub) {
                uint32_t u = (uint32_t)v;
                for (int b = 0; b < sub; b++) o[b] = (uint8_t)(u >> (8 * (4 - sub + b)));
            }
        }
        if (uac_host_device_write(h, out, 480 * fb, pdMS_TO_TICKS(100)) != ESP_OK)
            vTaskDelay(pdMS_TO_TICKS(10));
        if (ms() - pk_t >= 500) {                                // publish level and tone
            play_peak_db = pk > 0 ? (int)lroundf(20 * log10f(pk / 2147483648.0f)) : -99;
            tx_freq_meas = (int)lroundf(freq);
            pk = 0;
            pk_t = ms();
        }
    }
}

static void uac_driver_cb(uint8_t addr, uint8_t iface, const uac_host_driver_event_t ev, void *)
{
    uac_evt_t e = {true, (int)ev, addr, iface, nullptr};
    xQueueSend(uac_q, &e, 0);
}
static void uac_device_cb(uac_host_device_handle_t h, const uac_host_device_event_t ev, void *)
{
    uac_evt_t e = {false, (int)ev, 0, 0, h};
    xQueueSend(uac_q, &e, 0);
}

static inline int32_t pcm24(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] << 8 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 24);
}

static void uac_task(void *)
{
    uac_host_device_handle_t mic = nullptr;
    static uint8_t buf[4096];
    uint8_t carry[8];
    int carry_n = 0, sub = 3, ch = 2, n = 0, nacc = 0;

    while (true) {
        uac_evt_t e;
        if (xQueueReceive(uac_q, &e, pdMS_TO_TICKS(100)) != pdTRUE) continue;

        if (e.driver && e.event == UAC_HOST_DRIVER_EVENT_TX_CONNECTED && !spk) {
            spk_seen = 1;
            uac_host_device_handle_t h = nullptr;
            uac_host_device_config_t dc = {};
            dc.addr = e.addr;
            dc.iface_num = e.iface;
            dc.buffer_size = 11520;                // 40 ms of 48 kHz stereo 24-bit
            dc.buffer_threshold = 2880;
            dc.callback = uac_device_cb;
            esp_err_t oe = uac_host_device_open(&dc, &h);
            if (oe != ESP_OK) { spk_step = 1; spk_err = oe; continue; }
            uac_host_dev_info_t info;
            uac_host_get_device_info(h, &info);
            {
                uac_host_dev_alt_param_t p0;
                if (uac_host_get_device_alt_param(h, 1, &p0) == ESP_OK)
                    spk_fmt = p0.channels * 100 + p0.bit_resolution;
            }
            uac_host_dev_alt_param_t best = {};
            bool found = false;
            for (int alt = 1; alt <= info.iface_alt_num && !found; alt++) {
                uac_host_dev_alt_param_t p;
                if (uac_host_get_device_alt_param(h, alt, &p) != ESP_OK) continue;
                if (p.sample_freq_type > 0) {
                    for (int k = 0; k < p.sample_freq_type && k < UAC_FREQ_NUM_MAX; k++)
                        if (p.sample_freq[k] == 48000) found = true;
                } else if (48000 >= p.sample_freq_lower && 48000 <= p.sample_freq_upper) {
                    found = true;
                }
                if (found) best = p;
            }
            uac_host_stream_config_t sc = {};
            sc.channels = best.channels;
            sc.bit_resolution = best.bit_resolution;
            sc.sample_freq = 48000;
            if (!found || best.channels < 1 || best.channels > 2 || best.subframe_size < 2 ||
                best.subframe_size > 4) {
                spk_step = 2; spk_err = 0;
                uac_host_device_close(h);
                continue;
            }
            esp_err_t se = uac_host_device_start(h, &sc);
            if (se != ESP_OK) {
                spk_step = 3; spk_err = se;
                uac_host_device_close(h);
                continue;
            }
            spk_step = 0;
            uac_host_device_set_mute(h, false);
            uac_host_device_set_volume(h, 100);    // full volume (if the QMX has a volume control)
            {
                uint8_t v = 0;
                spk_vol = (uac_host_device_get_volume(h, &v) == ESP_OK) ? v : -1;   // -1: no control
            }
            spk_ch = best.channels;
            spk_sub = best.subframe_size;
            spk = h;
        } else if (e.driver && e.event == UAC_HOST_DRIVER_EVENT_RX_CONNECTED && !mic) {
            uac_host_device_config_t dc = {};
            dc.addr = e.addr;
            dc.iface_num = e.iface;
            dc.buffer_size = 19200;
            dc.buffer_threshold = 2880;            // ~10 ms
            dc.callback = uac_device_cb;
            if (uac_host_device_open(&dc, &mic) != ESP_OK) { mic = nullptr; continue; }
            uac_host_dev_info_t info;
            uac_host_get_device_info(mic, &info);
            uac_host_dev_alt_param_t best = {};
            bool found = false;
            for (int alt = 1; alt <= info.iface_alt_num && !found; alt++) {
                uac_host_dev_alt_param_t p;
                if (uac_host_get_device_alt_param(mic, alt, &p) != ESP_OK) continue;
                if (p.channels != 2 || p.subframe_size != 3) continue;
                if (p.sample_freq_type > 0) {
                    for (int k = 0; k < p.sample_freq_type && k < UAC_FREQ_NUM_MAX; k++)
                        if (p.sample_freq[k] == 48000) found = true;
                } else if (48000 >= p.sample_freq_lower && 48000 <= p.sample_freq_upper) {
                    found = true;
                }
                if (found) best = p;
            }
            uac_host_stream_config_t sc = {};
            sc.channels = 2;
            sc.bit_resolution = best.bit_resolution;
            sc.sample_freq = 48000;
            if (!found || uac_host_device_start(mic, &sc) != ESP_OK) {
                uac_host_device_close(mic);
                mic = nullptr;
                continue;
            }
            sub = 3; ch = 2; carry_n = 0; n = 0; nacc = 0;
            pan_rate = 48000;
            pan_audio_ok = true;
        } else if (!e.driver && e.event == UAC_HOST_DRIVER_EVENT_DISCONNECTED) {
            if (e.h == spk) { spk = nullptr; vTaskDelay(pdMS_TO_TICKS(20)); }   // stop writes first
            uac_host_device_close(e.h);
            if (e.h == mic) { mic = nullptr; pan_audio_ok = false; }
        } else if (!e.driver && e.event == UAC_HOST_DEVICE_EVENT_RX_DONE && mic && e.h == mic) {
            int fb = sub * ch;
            uint32_t got = 0;
            while (uac_host_device_read(mic, buf + carry_n, sizeof(buf) - carry_n, &got, 0) == ESP_OK
                   && got > 0) {
                if (carry_n) memcpy(buf, carry, carry_n);
                int total = carry_n + (int)got;
                int nfr = total / fb;
                if (pan_active) {
                    for (int f = 0; f < nfr; f++) {
                        const uint8_t *q = buf + f * fb;
                        float i = pcm24(q) * (1.0f / 2147483648.0f);
                        float v = pcm24(q + sub) * (1.0f / 2147483648.0f);
#if PAN_SWAP_IQ
                        float t = i; i = v; v = t;
#endif
                        fft_re[n] = i * pan_win[n];
                        fft_im[n] = v * pan_win[n];
                        if (++n < PAN_N) continue;
                        n = 0;
                        fft_run();
                        for (int k = 0; k < PAN_N; k++)
                            pan_acc[k] += fft_re[k] * fft_re[k] + fft_im[k] * fft_im[k];
                        if (++nacc < PAN_AVG) continue;
                        nacc = 0;
                        if (!pan_ready) {
                            // Columns cover dial +/- pan_span/2; the dial is PAN_LO_OFS above the
                            // IQ centre (bin 0). Each column takes the strongest bin it covers.
                            const float bin_hz = 48000.0f / PAN_N;
                            const int span = pan_span;
                            const float col_hz = (float)span / PAN_W;
                            for (int x = 0; x < PAN_W; x++) {
                                float f0 = PAN_LO_OFS - span / 2 + x * col_hz;       // Hz from IQ centre
                                int b0 = (int)floorf(f0 / bin_hz + 0.5f);
                                int b1 = (int)floorf((f0 + col_hz) / bin_hz + 0.5f);
                                if (b1 <= b0) b1 = b0 + 1;
                                float m = 0;
                                for (int b = b0; b < b1; b++) {
                                    float pw = pan_acc[(b + PAN_N) % PAN_N];      // negative -> top half
                                    if (pw > m) m = pw;
                                }
                                pan_px[x] = 10 * log10f(m / PAN_AVG + 1e-20f);
                            }
                            pan_ready = true;
                        }
                        memset(pan_acc, 0, sizeof(pan_acc));
                    }
                }
                if (!pan_active && vban_ip) {                   // normal audio -> PC
                    for (int f = 0; f < nfr; f++)
                        vban_push(pcm24(buf + f * fb) * (1.0f / 2147483648.0f));  // left channel
                }
                carry_n = total - nfr * fb;
                if (carry_n) memcpy(carry, buf + nfr * fb, carry_n);
            }
        }
    }
}

static void pan_audio_init()
{
    fft_init();
    vban_init();
    uac_q = xQueueCreate(32, sizeof(uac_evt_t));
    uac_host_driver_config_t ud = {};
    ud.create_background_task = true;
    ud.task_priority = 9;
    ud.stack_size = 4096;
    ud.core_id = 0;
    ud.callback = uac_driver_cb;
    ESP_ERROR_CHECK(uac_host_install(&ud));
    xTaskCreatePinnedToCore(uac_task, "uac", 6144, nullptr, 8, nullptr, 1);
    xTaskCreatePinnedToCore(tx_audio_task, "txaud", 4096, nullptr, 7, nullptr, 1);
}

// ---------------- radio state ----------------
static const uint32_t steps[] = {10, 100, 1000, 10000};   // knob-press presets
static constexpr int NSTEPS = sizeof(steps) / sizeof(steps[0]);
static uint32_t step = 100;                               // any power of 10 via digit tap
#define ROUND_MAX_STEP 10000                              // don't round when picking 100 kHz+ steps

static uint32_t freq = 0;           // 0 = unknown until the radio reports it
static char mode = 0;               // Kenwood MD code, 0 = unknown
static bool split = false, tx = false;
static const char *tx_stop = nullptr;  // why the last CAT transmission ended (shown briefly)
static uint32_t tx_stop_t = 0;
static int  tx_pwr = -1;
static bool qmx_tx = false;         // the QMX's own TX state from IF (not masked by CAT PTT)            // output power while transmitting, 0.1 W units (PC;); -1 = none
static char vfo_rx = '0';           // receive VFO from IF: '0' = A, '1' = B
static uint32_t txfreq = 0;         // VFO B (transmit) frequency while in split
static bool expect_fb = false;      // an FB; query is outstanding
static bool tune_tx = false;        // in split: knob tunes TX (VFO B) instead of RX (VFO A)

static bool tx_target() { return split && tune_tx; }
static uint32_t last_tune = 0;      // last time WE changed something (holds off poll updates)

static const char *mode_name(char m)
{
    switch (m) {
        case '1': return "LSB";
        case '2': return "USB";
        case '3': return "CW";
        case '4': return "FM";
        case '5': return "AM";
        case '6': return "DIGI";
        case '7': return "CW-R";
        case '9': return "DIGI-R";
        default:  return "";
    }
}

// Sets the VFO we're listening on: B when in VFO B mode, otherwise A (also A in split)
static void send_freq()
{
    char cmd[20];
    bool use_b = (vfo_rx == '1' && !split);
    snprintf(cmd, sizeof(cmd), "%s%011lu;", use_b ? "FB" : "FA", (unsigned long)freq);
    cat_send(cmd);
    last_tune = ms();
    int b = band_of(freq);
    if (b >= 0) band_last[b] = freq;
}

// Split: set the transmit VFO (B)
static void send_tx()
{
    char cmd[20];
    snprintf(cmd, sizeof(cmd), "FB%011lu;", (unsigned long)txfreq);
    cat_send(cmd);
    last_tune = ms();
}


// ---------------- Wi-Fi + rigctld-compatible CAT server ----------------
// WSJT-X etc.: Rig = "Hamlib NET rigctl", Network Server = <Dial IP>:4532, PTT = CAT.
// Implements the Hamlib rigctld protocol subset that Hamlib's netrigctl client uses.
#define RIGCTL_PORT 4532

enum { WS_OFF, WS_CONNECTING, WS_STA, WS_AP, WS_JOINING };
static volatile int  wifi_state = WS_OFF;
static char wifi_ip[20] = "";
static char sta_ssid[33] = "", sta_pass[65] = "";
static volatile bool rig_client = false;    // a rigctl client is connected

// Requests from the server task, carried out by the main loop (which owns the UI)
enum { RQ_FREQ, RQ_TXFREQ, RQ_MODE, RQ_PTT, RQ_SPLIT };
struct rig_req_t { int type; uint32_t val; uint32_t seq; };
static QueueHandle_t rig_q;
static volatile bool cat_ptt = false;       // transmitting because the CAT client asked
static volatile uint32_t cat_ptt_t = 0;
static uint32_t rig_seq = 0;                // last request number issued (server task only)
static volatile uint32_t rig_done = 0;      // last request number carried out (main loop)

// Queue a request and wait (up to 1.5 s) until the main loop has carried it out, so a
// following "get" sees the new value. The radio can be slow right after a band change.
static bool rig_request(int type, uint32_t val)
{
    rig_req_t q = {type, val, ++rig_seq};
    if (!rig_q || xQueueSend(rig_q, &q, pdMS_TO_TICKS(500)) != pdTRUE) return false;
    for (int i = 0; i < 300 && (int32_t)(rig_done - q.seq) < 0; i++) vTaskDelay(pdMS_TO_TICKS(5));
    return true;                            // queued: it will be done even if slow
}

static const char *hamlib_mode(char m)
{
    switch (m) {
        case '1': return "LSB";
        case '2': return "USB";
        case '3': return "CW";
        case '4': return "FM";
        case '5': return "AM";
        case '6': return "PKTUSB";
        case '7': return "CWR";
        case '9': return "PKTLSB";
        default:  return "USB";
    }
}
static char qmx_mode(const char *h)
{
    if (!strcmp(h, "LSB"))    return '1';
    if (!strcmp(h, "USB"))    return '2';
    if (!strcmp(h, "CW"))     return '3';
    if (!strcmp(h, "PKTUSB")) return '6';
    if (!strcmp(h, "CWR"))    return '7';
    if (!strcmp(h, "PKTLSB")) return '9';
    return 0;
}

// Capabilities block for "\dump_state" (protocol 1). Modes 0xc8e = CW USB LSB CWR PKTLSB PKTUSB.
static const char *DUMP_STATE =
    "1\n"                                                    // protocol version
    "2\n"                                                    // rig model (NET rigctl)
    "2\n"                                                    // ITU region
    "100000.000000 60000000.000000 0xc8e -1 -1 0x3 0x0\n"    // RX range
    "0 0 0 0 0 0 0\n"
    "1800000.000000 54000000.000000 0xc8e 1000 5000 0x3 0x0\n" // TX range
    "0 0 0 0 0 0 0\n"
    "0xc8e 1\n"                                              // tuning steps
    "0 0\n"
    "0x82 500\n"                                             // filters: CW 500 Hz
    "0xc0c 3000\n"                                           //          SSB / data 3 kHz
    "0 0\n"
    "9990\n0\n0\n0\n"                                        // max RIT, XIT, IF shift, announces
    "\n\n"                                                   // preamp, attenuator lists (none)
    "0x0\n0x0\n0x0\n0x0\n0x0\n0x0\n"                         // get/set func, level, parm
    "ptt_type=0x1\n"                                         // PTT by CAT
    "has_set_vfo=0\n"
    "done\n";

static void sock_puts(int s, const char *t) { send(s, t, strlen(t), 0); }

// One command line; returns false to close the connection
static bool rig_cmd(int s, char *ln)
{
    char out[64];
    while (*ln == ' ') ln++;
    if (!*ln) return true;
    const char *RPRT_OK = "RPRT 0\n", *RPRT_EIO = "RPRT -6\n", *RPRT_NA = "RPRT -11\n";
    bool radio = connected && freq != 0;

    if (ln[0] == '\\') {                                     // long-form commands
        if (!strncmp(ln, "\\chk_vfo", 8))       sock_puts(s, "0\n");
        else if (!strncmp(ln, "\\dump_state", 11)) sock_puts(s, DUMP_STATE);
        else if (!strncmp(ln, "\\get_powerstat", 14)) sock_puts(s, "1\n");
        else sock_puts(s, RPRT_NA);
        return true;
    }

    char c = ln[0];
    const char *arg = ln + 1;
    while (*arg == ' ') arg++;
    switch (c) {
        case 'q': case 'Q':
            return false;
        case 'f':
            if (!radio) { sock_puts(s, RPRT_EIO); break; }
            snprintf(out, sizeof(out), "%lu\n", (unsigned long)freq);
            sock_puts(s, out);
            break;
        case 'F': {
            uint32_t f = (uint32_t)(atof(arg) + 0.5);
            sock_puts(s, (radio && f >= 100000 && rig_request(RQ_FREQ, f)) ? RPRT_OK : RPRT_EIO);
            break;
        }
        case 'm':
            if (!radio) { sock_puts(s, RPRT_EIO); break; }
            snprintf(out, sizeof(out), "%s\n%d\n", hamlib_mode(mode),
                     (mode == '3' || mode == '7') ? 500 : 3000);
            sock_puts(s, out);
            break;
        case 'M': {
            char h[16] = "";
            sscanf(arg, "%15s", h);
            char m = qmx_mode(h);
            if (!m) { sock_puts(s, "RPRT -1\n"); break; }
            sock_puts(s, (radio && rig_request(RQ_MODE, m)) ? RPRT_OK : RPRT_EIO);
            break;
        }
        case 'v':
            sock_puts(s, vfo_rx == '1' ? "VFOB\n" : "VFOA\n");
            break;
        case 'V':
            sock_puts(s, RPRT_OK);                           // VFO is chosen on the Dial
            break;
        case 't':                                            // keyed by the client = transmitting
            snprintf(out, sizeof(out), "%d\n", (tx || cat_ptt) ? 1 : 0);
            sock_puts(s, out);
            break;
        case 'T': {
            int on = atoi(arg) != 0;
            sock_puts(s, (connected && rig_request(RQ_PTT, on)) ? RPRT_OK : RPRT_EIO);
            break;
        }
        case 's':
            sock_puts(s, split ? "1\nVFOB\n" : "0\nVFOA\n");
            break;
        case 'S': {
            int on = atoi(arg) != 0;
            sock_puts(s, (radio && rig_request(RQ_SPLIT, on)) ? RPRT_OK : RPRT_EIO);
            break;
        }
        case 'i':
            if (!radio) { sock_puts(s, RPRT_EIO); break; }
            snprintf(out, sizeof(out), "%lu\n", (unsigned long)((split && txfreq) ? txfreq : freq));
            sock_puts(s, out);
            break;
        case 'I': {
            uint32_t f = (uint32_t)(atof(arg) + 0.5);
            sock_puts(s, (radio && f >= 100000 && rig_request(RQ_TXFREQ, f)) ? RPRT_OK : RPRT_EIO);
            break;
        }
        default:
            sock_puts(s, RPRT_NA);
            break;
    }
    return true;
}

static void rigctl_task(void *)
{
    int ls = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    int yes = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    struct sockaddr_in a = {};
    a.sin_family = AF_INET;
    a.sin_port = htons(RIGCTL_PORT);
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(ls, (struct sockaddr *)&a, sizeof(a)) != 0 || listen(ls, 1) != 0) {
        close(ls);
        vTaskDelete(nullptr);
        return;
    }
    while (true) {
        struct sockaddr_in ca;
        socklen_t cl = sizeof(ca);
        int s = accept(ls, (struct sockaddr *)&ca, &cl);
        if (s < 0) { vTaskDelay(pdMS_TO_TICKS(200)); continue; }
        setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
        rig_client = true;
        vban_ip = ca.sin_addr.s_addr;                       // send RX audio to this PC
        char line[128];
        int n = 0;
        while (true) {
            char buf[64];
            int r = recv(s, buf, sizeof(buf), 0);
            if (r <= 0) break;
            bool keep = true;
            for (int i = 0; i < r && keep; i++) {
                char ch = buf[i];
                if (ch == '\r') continue;
                if (ch == '\n') { line[n] = 0; keep = rig_cmd(s, line); n = 0; }
                else if (n < (int)sizeof(line) - 1) line[n++] = ch;
            }
            if (!keep) break;
        }
        if (tx) rig_request(RQ_PTT, 0);                      // never leave it transmitting
        close(s);
        rig_client = false;
        vban_ip = 0;
    }
}

// ----- Wi-Fi: join the saved network; if that fails, run an access point with a setup page -----
static volatile bool got_ip = false, was_connected = false;
static volatile bool join_req = false, setup_req = false;
static char join_ssid[33] = "", join_pass[65] = "";
static char wifi_msg[80] = "";
static uint32_t ws_t = 0;
static httpd_handle_t httpd = nullptr;

#define MAX_SCAN 16
static char scan_ssid[MAX_SCAN][33];
static int  scan_rssi[MAX_SCAN];
static int  scan_n = 0;

static void creds_load()
{
    nvs_handle_t h;
    size_t n;
    if (nvs_open("qmxctl", NVS_READONLY, &h) == ESP_OK) {
        n = sizeof(sta_ssid);
        if (nvs_get_str(h, "wssid", sta_ssid, &n) != ESP_OK) sta_ssid[0] = 0;
        n = sizeof(sta_pass);
        if (nvs_get_str(h, "wpass", sta_pass, &n) != ESP_OK) sta_pass[0] = 0;
        nvs_close(h);
    }
#ifdef WIFI_SSID
    if (!sta_ssid[0]) {                                      // first boot: take secrets.h
        strncpy(sta_ssid, WIFI_SSID, sizeof(sta_ssid) - 1);
        strncpy(sta_pass, WIFI_PASS, sizeof(sta_pass) - 1);
    }
#endif
}

static void creds_save(const char *ssid, const char *pass)
{
    nvs_handle_t h;
    if (nvs_open("qmxctl", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "wssid", ssid);
        nvs_set_str(h, "wpass", pass);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void sta_config(const char *ssid, const char *pass)
{
    wifi_config_t c = {};
    strncpy((char *)c.sta.ssid, ssid, sizeof(c.sta.ssid) - 1);
    strncpy((char *)c.sta.password, pass, sizeof(c.sta.password) - 1);
    esp_wifi_set_config(WIFI_IF_STA, &c);
}

static void wifi_event(void *, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        if (wifi_state == WS_CONNECTING) esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        got_ip = false;
        wifi_ip[0] = 0;
        if (wifi_state == WS_CONNECTING || wifi_state == WS_STA || wifi_state == WS_JOINING)
            esp_wifi_connect();                              // keep trying
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        snprintf(wifi_ip, sizeof(wifi_ip), IPSTR, IP2STR(&e->ip_info.ip));
        got_ip = true;
    }
}

static void scan_networks()
{
    wifi_scan_config_t sc = {};
    scan_n = 0;
    if (esp_wifi_scan_start(&sc, true) != ESP_OK) return;
    uint16_t n = 20;
    static wifi_ap_record_t recs[20];
    if (esp_wifi_scan_get_ap_records(&n, recs) != ESP_OK) return;
    for (int i = 0; i < n && scan_n < MAX_SCAN; i++) {       // strongest first, no duplicates
        const char *nm = (const char *)recs[i].ssid;
        if (!nm[0]) continue;
        bool dup = false;
        for (int k = 0; k < scan_n; k++) if (!strcmp(scan_ssid[k], nm)) dup = true;
        if (dup) continue;
        strncpy(scan_ssid[scan_n], nm, 32);
        scan_ssid[scan_n][32] = 0;
        scan_rssi[scan_n] = recs[i].rssi;
        scan_n++;
    }
}

// ----- setup web page (http://192.168.4.1) -----
static void html_esc(const char *in, char *out, size_t n)
{
    size_t o = 0;
    for (; *in && o + 7 < n; in++) {
        const char *r = nullptr;
        switch (*in) {
            case '<': r = "&lt;"; break;
            case '>': r = "&gt;"; break;
            case '&': r = "&amp;"; break;
            case '"': r = "&quot;"; break;
        }
        if (r) { strcpy(out + o, r); o += strlen(r); }
        else out[o++] = *in;
    }
    out[o] = 0;
}

static void url_decode(char *s)
{
    char *o = s;
    for (; *s; s++) {
        if (*s == '+') *o++ = ' ';
        else if (*s == '%' && isxdigit((unsigned char)s[1]) && isxdigit((unsigned char)s[2])) {
            char h[3] = {s[1], s[2], 0};
            *o++ = (char)strtol(h, nullptr, 16);
            s += 2;
        } else *o++ = *s;
    }
    *o = 0;
}

// Copy form field "name" from an x-www-form-urlencoded body
static void form_get(const char *body, const char *name, char *out, size_t n)
{
    out[0] = 0;
    size_t ln = strlen(name);
    for (const char *p = body; p && *p; ) {
        if (!strncmp(p, name, ln) && p[ln] == '=') {
            const char *v = p + ln + 1, *e = strchr(v, '&');
            size_t len = e ? (size_t)(e - v) : strlen(v);
            if (len >= n) len = n - 1;
            memcpy(out, v, len);
            out[len] = 0;
            url_decode(out);
            return;
        }
        p = strchr(p, '&');
        if (p) p++;
    }
}

static const char *PAGE_HEAD =
    "<!doctype html><html><head><meta charset=utf-8>"
    "<meta name=viewport content='width=device-width,initial-scale=1'><title>QMX Dial Wi-Fi</title>"
    "<style>body{font-family:sans-serif;max-width:420px;margin:20px auto;padding:0 14px}"
    "select,input,button{width:100%;box-sizing:border-box;padding:10px;margin:6px 0 14px;font-size:16px}"
    ".m{color:#b00}.s{color:#666;font-size:14px}</style></head><body><h2>QMX Dial Wi-Fi</h2>";

static esp_err_t page_root(httpd_req_t *req)
{
    char q[16];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK && strstr(q, "scan")) scan_networks();
    httpd_resp_set_type(req, "text/html");
    httpd_resp_sendstr_chunk(req, PAGE_HEAD);
    char buf[400], esc[100];
    if (wifi_msg[0]) {
        html_esc(wifi_msg, esc, sizeof(esc));
        snprintf(buf, sizeof(buf), "<p class=m>%s</p>", esc);
        httpd_resp_sendstr_chunk(req, buf);
    }
    httpd_resp_sendstr_chunk(req, "<form method=post action=/connect><label>Network</label><select name=ssid>");
    for (int i = 0; i < scan_n; i++) {
        html_esc(scan_ssid[i], esc, sizeof(esc));
        snprintf(buf, sizeof(buf), "<option value=\"%s\"%s>%s (%d dBm)</option>", esc,
                 !strcmp(scan_ssid[i], sta_ssid) ? " selected" : "", esc, scan_rssi[i]);
        httpd_resp_sendstr_chunk(req, buf);
    }
    httpd_resp_sendstr_chunk(req,
        "</select><label>or type a network name (hidden networks)</label><input name=ssid2>"
        "<label>Password</label><input type=password name=pass>"
        "<button>Connect</button></form>"
        "<p><a href='/?scan=1'>Scan again</a></p>"
        "<form method=post action=/stay><button>Stay in access-point mode</button></form>"
        "<p class=s>In access-point mode, connect WSJT-X (Hamlib NET rigctl) to 192.168.4.1:4532</p>"
        "</body></html>");
    httpd_resp_sendstr_chunk(req, nullptr);
    return ESP_OK;
}

static esp_err_t page_connect(httpd_req_t *req)
{
    char body[256];
    int n = httpd_req_recv(req, body, sizeof(body) - 1);
    if (n <= 0) return ESP_FAIL;
    body[n] = 0;
    char ssid[33], ssid2[33], pass[65];
    form_get(body, "ssid", ssid, sizeof(ssid));
    form_get(body, "ssid2", ssid2, sizeof(ssid2));
    form_get(body, "pass", pass, sizeof(pass));
    if (ssid2[0]) strcpy(ssid, ssid2);
    httpd_resp_set_type(req, "text/html");
    httpd_resp_sendstr_chunk(req, PAGE_HEAD);
    char buf[400], esc[100];
    html_esc(ssid, esc, sizeof(esc));
    if (!ssid[0]) {
        httpd_resp_sendstr_chunk(req, "<p class=m>No network chosen.</p><p><a href='/'>Back</a></p>");
    } else {
        strcpy(join_ssid, ssid);
        strcpy(join_pass, pass);
        join_req = true;
        snprintf(buf, sizeof(buf),
                 "<p>Joining <b>%s</b>...</p><p>The Dial's INFO screen will show its new address. "
                 "If it can't join, the QMX-Dial access point comes back: reconnect to it and open "
                 "this page again.</p>", esc);
        httpd_resp_sendstr_chunk(req, buf);
    }
    httpd_resp_sendstr_chunk(req, "</body></html>");
    httpd_resp_sendstr_chunk(req, nullptr);
    return ESP_OK;
}

static esp_err_t page_stay(httpd_req_t *req)
{
    snprintf(wifi_msg, sizeof(wifi_msg), "Staying in access-point mode.");
    httpd_resp_set_type(req, "text/html");
    httpd_resp_sendstr_chunk(req, PAGE_HEAD);
    httpd_resp_sendstr_chunk(req,
        "<p>Staying in access-point mode.</p>"
        "<p>Connect WSJT-X (Hamlib NET rigctl) to <b>192.168.4.1:4532</b>.</p>"
        "<p><a href='/'>Wi-Fi setup</a></p></body></html>");
    httpd_resp_sendstr_chunk(req, nullptr);
    return ESP_OK;
}

static void httpd_begin()
{
    if (httpd) return;
    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.stack_size = 6144;
    if (httpd_start(&httpd, &c) != ESP_OK) { httpd = nullptr; return; }
    httpd_uri_t u1 = {}; u1.uri = "/";        u1.method = HTTP_GET;  u1.handler = page_root;
    httpd_uri_t u2 = {}; u2.uri = "/connect"; u2.method = HTTP_POST; u2.handler = page_connect;
    httpd_uri_t u3 = {}; u3.uri = "/stay";    u3.method = HTTP_POST; u3.handler = page_stay;
    httpd_register_uri_handler(httpd, &u1);
    httpd_register_uri_handler(httpd, &u2);
    httpd_register_uri_handler(httpd, &u3);
}

static void httpd_end()
{
    if (httpd) { httpd_stop(httpd); httpd = nullptr; }
}

static void start_ap(const char *why)
{
    snprintf(wifi_msg, sizeof(wifi_msg), "%s", why);
    wifi_state = WS_AP;                    // set first, so the disconnect event doesn't reconnect
    esp_wifi_disconnect();
    esp_wifi_set_mode(WIFI_MODE_APSTA);    // AP for the setup page, STA for scanning / joining
    wifi_config_t c = {};
    strncpy((char *)c.ap.ssid, AP_SSID, sizeof(c.ap.ssid) - 1);
    c.ap.ssid_len = strlen(AP_SSID);
    strncpy((char *)c.ap.password, AP_PASS, sizeof(c.ap.password) - 1);
    c.ap.authmode = strlen(AP_PASS) >= 8 ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    c.ap.max_connection = 3;
    c.ap.channel = 1;
    esp_wifi_set_config(WIFI_IF_AP, &c);
    scan_networks();
    httpd_begin();
}

static void wifi_task(void *)
{
    while (true) {
        uint32_t now = ms();
        switch (wifi_state) {
            case WS_CONNECTING:
                if (got_ip) { wifi_state = WS_STA; was_connected = true; }
                else if (!was_connected && now - ws_t > 15000) {
                    char m[80];
                    snprintf(m, sizeof(m), "Could not join \"%s\".", sta_ssid);
                    start_ap(m);
                }
                break;
            case WS_STA:
                if (!got_ip) wifi_state = WS_CONNECTING;     // lost it: keep retrying
                break;
            case WS_AP:
                if (join_req) {
                    join_req = false;
                    sta_config(join_ssid, join_pass);
                    got_ip = false;
                    wifi_state = WS_JOINING;
                    ws_t = now;
                    esp_wifi_connect();
                }
                break;
            case WS_JOINING:
                if (got_ip) {
                    creds_save(join_ssid, join_pass);
                    strcpy(sta_ssid, join_ssid);
                    strcpy(sta_pass, join_pass);
                    wifi_msg[0] = 0;
                    vTaskDelay(pdMS_TO_TICKS(3000));           // let the page reply finish
                    httpd_end();
                    esp_wifi_set_mode(WIFI_MODE_STA);          // access point off
                    wifi_state = WS_STA;
                    was_connected = true;
                } else if (now - ws_t > 15000) {
                    char m[80];
                    snprintf(m, sizeof(m), "Could not join \"%s\" - check the password.", join_ssid);
                    start_ap(m);
                }
                break;
        }
        if (setup_req) {                                   // long-touch on the INFO screen
            setup_req = false;
            if (wifi_state != WS_AP) start_ap("Setup started from the Dial.");
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

static void wifi_init()
{
    rig_q = xQueueCreate(4, sizeof(rig_req_t));
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *nif = esp_netif_create_default_wifi_sta();
    esp_netif_set_hostname(nif, "qmx-dial");
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t wc = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wc));
    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, nullptr, nullptr);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, nullptr, nullptr);
    esp_wifi_set_storage(WIFI_STORAGE_RAM);                 // we keep the credentials ourselves
    creds_load();
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    sta_config(sta_ssid, sta_pass);
    ws_t = ms();
    if (sta_ssid[0]) {
        wifi_state = WS_CONNECTING;                         // STA_START event starts connecting
        ESP_ERROR_CHECK(esp_wifi_start());
    } else {
        ESP_ERROR_CHECK(esp_wifi_start());
        start_ap("No network saved yet.");
    }
    esp_wifi_set_ps(WIFI_PS_NONE);                          // low latency
    xTaskCreate(wifi_task, "wifi", 4096, nullptr, 4, nullptr);
    xTaskCreate(rigctl_task, "rigctl", 4096, nullptr, 5, nullptr);
    xTaskCreate(vban_rx_task, "vbanrx", 4096, nullptr, 9, nullptr);
}

// ---------------- display helpers ----------------
enum { SCR_VFO, SCR_CW, SCR_SSB, SCR_AUDIO, SCR_PAN, SCR_INFO, NSCR };
static uint32_t step_freq(uint32_t f0, int delta);

// CW screen only in CW / CW-R, SSB screen only in LSB / USB
static bool screen_visible(int s)
{
    if (s == SCR_CW)  return mode == '3' || mode == '7';
    if (s == SCR_SSB) return mode == '1' || mode == '2';
    return true;
}
static bool pan_3d = false;         // PAN screen view: false = spectrum, true = 3D waterfall
static int screen = SCR_INFO;       // start on the splash / info screen
static bool splash_auto = true;     // leave the splash automatically once the radio is identified
static uint32_t splash_ready_t = 0;

// Centred text at (centre + dx, centre + dy), clearing 'pad' pixels of width behind it
static void text_at(const char *s, int dx, int dy, const lgfx::IFont *font, uint16_t fg,
                    int pad, uint16_t bg = TFT_BLACK)
{
    auto &d = M5.Display;
    d.setTextDatum(middle_center);
    d.setTextColor(fg, bg);
    d.setFont(font);
    d.setTextPadding(pad);
    d.drawString(s, d.width() / 2 + dx, d.height() / 2 + dy);
    d.setTextPadding(0);
}

static void line(const char *s, int dy, const lgfx::IFont *font, uint16_t fg, int pad = 200)
{
    text_at(s, 0, dy, font, fg, pad);
}

static void draw_tx_ring()
{
    auto &d = M5.Display;
    int cx = d.width() / 2, cy = d.height() / 2;
    int r = (d.width() < d.height() ? d.width() : d.height()) / 2 - 1;
    d.fillArc(cx, cy, r, r - 6, 0, 360, tx ? TFT_RED : TFT_BLACK);
}

static void draw_page_dots()
{
    auto &d = M5.Display;
    int cx = d.width() / 2, y = d.height() - 22;
    int n = 0;
    for (int i = 0; i < NSCR; i++) if (screen_visible(i)) n++;
    d.fillRect(cx - 48, y - 5, 96, 11, TFT_BLACK);     // the number of dots can change
    int k = 0;
    for (int i = 0; i < NSCR; i++) {
        if (!screen_visible(i)) continue;
        int x = cx + k * 14 - (n - 1) * 7;
        k++;
        if (i == screen) d.fillCircle(x, y, 4, TFT_LIGHTGREY);
        else             d.drawCircle(x, y, 4, TFT_DARKGREY);
    }
}

static void fmt_freq(char *buf, size_t n, uint32_t f)
{
    if (f == 0) snprintf(buf, n, "--.---.---");
    else snprintf(buf, n, "%lu.%03lu.%03lu",
                  (unsigned long)(f / 1000000), (unsigned long)(f / 1000 % 1000),
                  (unsigned long)(f % 1000));
}

// ----- VFO screen -----
// VFO screen top line: output power while transmitting, the other split frequency in split,
// otherwise blank. (Connection, USB and last-TX details are on the INFO screen.)
static void vfo_status()
{
    char s[40] = "";
    uint16_t c = TFT_DARKGREY;
    const lgfx::IFont *f = &fonts::FreeSans9pt7b;
    if (connected && tx && tx_pwr >= 0) {
        snprintf(s, sizeof(s), "TX %d.%d W", tx_pwr / 10, tx_pwr % 10);
        c = TFT_RED;
        f = &fonts::FreeSansBold9pt7b;
    } else if (connected && split) {                          // the split frequency not shown big
        char fq[20];
        if (tune_tx) { fmt_freq(fq, sizeof(fq), freq);   snprintf(s, sizeof(s), "RX %s", fq); c = TFT_GREEN; }
        else         { fmt_freq(fq, sizeof(fq), txfreq); snprintf(s, sizeof(s), "TX %s", fq); c = TFT_YELLOW; }
    }
    line(s, -70, f, c, 150);                                  // narrow pad: clears the TX ring
}
// Top row: mode button (left) and VFO A/B/SPLIT button (right)
#define BTN_FILL      0x18E3        // dark grey
#define TOP_BTN_DY    (-40)
#define TOP_BTN_W     74
#define TOP_BTN_H     30
#define MODE_BTN_DX   (-42)
#define VFO_BTN_DX    42

static void draw_button(int dx, int dy, int w, int h, const char *label, uint16_t fg)
{
    auto &d = M5.Display;
    int x = d.width() / 2 + dx - w / 2, y = d.height() / 2 + dy - h / 2;
    d.fillRoundRect(x, y, w, h, 8, BTN_FILL);
    d.drawRoundRect(x, y, w, h, 8, TFT_DARKGREY);
    // long labels (e.g. DIGI-R, SPLIT) and short buttons use the smaller font so they fit
    d.setFont(&fonts::FreeSansBold12pt7b);
    const lgfx::IFont *f = (d.textWidth(label) > w - 8 || h <= 24)
        ? (const lgfx::IFont *)&fonts::FreeSansBold9pt7b
        : (const lgfx::IFont *)&fonts::FreeSansBold12pt7b;
    text_at(label, dx, dy, f, fg, 0, BTN_FILL);
}

static bool button_hit(int x, int y, int dx, int dy, int w, int h)
{
    auto &d = M5.Display;
    int bx = d.width() / 2 + dx, by = d.height() / 2 + dy;
    return abs(x - bx) <= w / 2 + 6 && abs(y - by) <= h / 2 + 8;
}

static void vfo_mode()
{
    draw_button(MODE_BTN_DX, TOP_BTN_DY, TOP_BTN_W, TOP_BTN_H,
                mode ? mode_name(mode) : "--", TFT_CYAN);
}
static bool mode_tap(int x, int y)
{
    return button_hit(x, y, MODE_BTN_DX, TOP_BTN_DY, TOP_BTN_W, TOP_BTN_H);
}

static void vfo_ab()
{
    const char *label = split ? "SPLIT" : (vfo_rx == '1' ? "VFO B" : "VFO A");
    uint16_t fg = split ? TFT_YELLOW : (vfo_rx == '1' ? TFT_ORANGE : TFT_WHITE);
    draw_button(VFO_BTN_DX, TOP_BTN_DY, TOP_BTN_W, TOP_BTN_H, label, fg);
}
static bool vfo_tap(int x, int y)
{
    return button_hit(x, y, VFO_BTN_DX, TOP_BTN_DY, TOP_BTN_W, TOP_BTN_H);
}
// Screen position of each digit of the frequency readout, for tap-to-select-step
static int dig_x0[12], dig_x1[12];
static uint32_t dig_val[12];
static int ndig = 0;

static void vfo_freq()
{
    auto &d = M5.Display;
    int cx = d.width() / 2, cy = d.height() / 2;
    // Big readout = whatever the knob tunes: RX normally, TX (yellow) in split TX-tune
    uint32_t shown = tx_target() ? txfreq : freq;
    uint16_t col = tx_target() ? TFT_YELLOW : TFT_GREEN;
    char s[20];
    fmt_freq(s, sizeof(s), shown);
    line(s, 0, &fonts::FreeSansBold18pt7b, col, 216);

    // Work out where each digit landed (proportional font, so measure prefixes)
    d.setFont(&fonts::FreeSansBold18pt7b);
    int left = cx - d.textWidth(s) / 2;
    int len = strlen(s);
    char pre[20];
    uint32_t place = 1;
    ndig = 0;
    for (int i = len - 1; i >= 0 && ndig < 12; i--) {
        if (s[i] < '0' || s[i] > '9') continue;
        memcpy(pre, s, i);     pre[i] = 0;     int x0 = left + d.textWidth(pre);
        memcpy(pre, s, i + 1); pre[i + 1] = 0; int x1 = left + d.textWidth(pre);
        dig_x0[ndig] = x0; dig_x1[ndig] = x1; dig_val[ndig] = place;
        ndig++;
        place *= 10;
    }

    // Underline the digit that matches the current step
    int uy = cy + 17;
    d.fillRect(cx - 110, uy, 220, 3, TFT_BLACK);
    for (int i = 0; i < ndig; i++)
        if (dig_val[i] == step)
            d.fillRect(dig_x0[i] + 1, uy, dig_x1[i] - dig_x0[i] - 2, 3, col);
}
// Bottom row: band button (left) and RIT button (right)
#define BOT_BTN_DY    42
#define BOT_BTN_W     68
#define BOT_BTN_H     30
#define BAND_BTN_DX   (-42)
#define RIT_BTN_DX    42

static void vfo_info()
{
    int b = band_of(freq);
    draw_button(BAND_BTN_DX, BOT_BTN_DY, BOT_BTN_W, BOT_BTN_H,
                b >= 0 ? bands[b].name : "--", TFT_WHITE);
}
static bool band_tap(int x, int y)
{
    return button_hit(x, y, BAND_BTN_DX, BOT_BTN_DY, BOT_BTN_W, BOT_BTN_H);
}

// RIT: off -> grey "RIT"; on -> orange offset, e.g. "R+120"; editing -> yellow outline
static bool rit_on = false;
static int  rit_ofs = 0;            // Hz
static bool rit_edit = false;       // knob is adjusting the RIT offset
static uint32_t rit_edit_t = 0;     // last activity while editing (auto-exit after 5 s)
#define RIT_STEP      10            // Hz per knob click
#define RIT_MAX       9990

static void vfo_rit()
{
    char s[24];
    uint16_t fg;
    if (rit_on || rit_edit) { snprintf(s, sizeof(s), "R%+d", rit_ofs); fg = TFT_ORANGE; }
    else                    { snprintf(s, sizeof(s), "RIT");           fg = TFT_DARKGREY; }
    draw_button(RIT_BTN_DX, BOT_BTN_DY, BOT_BTN_W, BOT_BTN_H, s, fg);
    if (rit_edit) {
        auto &d = M5.Display;
        int x = d.width() / 2 + RIT_BTN_DX - BOT_BTN_W / 2;
        int y = d.height() / 2 + BOT_BTN_DY - BOT_BTN_H / 2;
        d.drawRoundRect(x, y, BOT_BTN_W, BOT_BTN_H, 8, TFT_YELLOW);
        d.drawRoundRect(x + 1, y + 1, BOT_BTN_W - 2, BOT_BTN_H - 2, 7, TFT_YELLOW);
    }
}
static bool rit_tap(int x, int y)
{
    return button_hit(x, y, RIT_BTN_DX, BOT_BTN_DY, BOT_BTN_W, BOT_BTN_H);
}

// ----- INFO / splash screen -----
static int bscan_state = 0;          // band read: 0 not started, 1 running, 2 done (defined here
                                     // so the splash can show progress)
// INFO screen rows (offsets from centre)
#define INFO_Y_RADIO  (-74)
#define INFO_Y_WIFI1  (-48)
#define INFO_Y_WIFI2  (-28)
#define INFO_Y_USB    (-6)
#define INFO_Y_BTN    22                    // PASS / BOOST button
#define INFO_Y_AUD1   48
#define INFO_Y_AUD2   68
#define INFO_PAD1     176                   // cleared width: must stay inside the TX ring
#define INFO_PAD2     160
#define INFO_BTN_W    84
#define INFO_BTN_H    22

static void info_status()
{
    char s[40];
    if (connected && bscan_state == 2 && n_radio_bands > 0) {
        int hi = radio_bands[0], lo = radio_bands[0];       // in metres
        for (int k = 1; k < n_radio_bands; k++) {
            if (radio_bands[k] > hi) hi = radio_bands[k];
            if (radio_bands[k] < lo) lo = radio_bands[k];
        }
        snprintf(s, sizeof(s), "%s %d-%d", R().name, hi, lo);
        line(s, INFO_Y_RADIO, &fonts::FreeSansBold12pt7b, TFT_GREEN, 180);
    } else if (connected && bscan_state == 2) {
        line(R().name, INFO_Y_RADIO, &fonts::FreeSansBold12pt7b, TFT_GREEN, 180);
    } else if (connected) {
        line("identifying...", INFO_Y_RADIO, &fonts::FreeSans9pt7b, TFT_YELLOW, 180);
    } else {
        line("waiting for radio", INFO_Y_RADIO, &fonts::FreeSans9pt7b, TFT_ORANGE, 180);
    }
    if (seen_vid) snprintf(s, sizeof(s), "USB %04X:%04X  if %d", seen_vid, seen_pid,
                           connected ? open_if : cdc_if);
    else          snprintf(s, sizeof(s), "USB --");
    line(s, INFO_Y_USB, &fonts::FreeSans9pt7b, TFT_DARKGREY, 190);
}
static void info_wifi()
{
    char a[48], b[48];
    uint16_t c = TFT_DARKGREY;
    switch (wifi_state) {
        case WS_STA:
            snprintf(a, sizeof(a), "WiFi %s", sta_ssid);
            snprintf(b, sizeof(b), "%s%s", wifi_ip,
                     !rig_client ? "" : (int32_t)(ms() - vban_last_t) < 1000 ? " CAT+AUD" : " CAT");
            c = rig_client ? TFT_GREEN : TFT_LIGHTGREY;
            break;
        case WS_AP:
            snprintf(a, sizeof(a), "AP %s", AP_SSID);
            snprintf(b, sizeof(b), "192.168.4.1%s",
                     !rig_client ? "" : (int32_t)(ms() - vban_last_t) < 1000 ? " CAT+AUD" : " CAT");
            c = rig_client ? TFT_GREEN : TFT_CYAN;
            break;
        case WS_JOINING:
            snprintf(a, sizeof(a), "joining %s", join_ssid);
            snprintf(b, sizeof(b), "...");
            break;
        case WS_CONNECTING:
            snprintf(a, sizeof(a), "WiFi %s", sta_ssid);
            snprintf(b, sizeof(b), "connecting...");
            break;
        default:
            snprintf(a, sizeof(a), "WiFi off");
            b[0] = 0;
            break;
    }
    line(a, INFO_Y_WIFI1, &fonts::FreeSans9pt7b, c, 180);
    line(b, INFO_Y_WIFI2, &fonts::FreeSans9pt7b, c, 200);
}
// What the Dial is receiving from VBAN Talkie (TX audio)
static const char *play_state()
{
    static char b[24];
    if (spk) {
        snprintf(b, sizeof(b), "%ddB", play_peak_db);
        return b;
    }
    if (!spk_seen)      return "none";                       // no playback interface reported
    snprintf(b, sizeof(b), "ERR%d/%x f%d", spk_step, spk_err & 0xffff, spk_fmt);
    return b;
}
// Two lines while a CAT client is connected (the second replaces the footer):
//   "in 16/48k got 47.9k"      format, and the rate actually arriving (should match)
//   "out -1dB gaps 3"          level to the QMX, buffer underruns
static void info_txaudio()
{
    char a[48] = "", b[48] = "";
    uint16_t c = TFT_DARKGREY;
    if (rig_client && vban_any_t && (int32_t)(ms() - vban_any_t) < 2000) {
        static const char *type[] = {"8", "16", "24", "32", "fl", "f64", "12", "10"};
        snprintf(a, sizeof(a), "in %s/%dk got %d.%dk", type[vban_any_fmt & 7], vban_any_rate / 1000,
                 vban_sps / 1000, (vban_sps % 1000) / 100);
        c = vban_any_ok ? TFT_GREEN : TFT_ORANGE;
    } else if (rig_client) {
        snprintf(a, sizeof(a), "no TX audio");
    }
    if (cat_ptt) {                                           // WSJT-X is transmitting
        if (tx_regen) snprintf(a, sizeof(a), "PC %dHz %ddB g%lu", tx_freq_meas, play_peak_db,
                               (unsigned long)(play_underruns % 1000));
        else          snprintf(a, sizeof(a), "PC pass %ddB g%lu", play_peak_db,
                               (unsigned long)(play_underruns % 1000));
        snprintf(b, sizeof(b), "QMX %s  %d.%d W", qmx_tx ? "TX" : "RX",
                 tx_pwr >= 0 ? tx_pwr / 10 : 0, tx_pwr >= 0 ? tx_pwr % 10 : 0);
        line(a, INFO_Y_AUD1, &fonts::FreeSans9pt7b, TFT_YELLOW, INFO_PAD1);
        line(b, INFO_Y_AUD2, &fonts::FreeSans9pt7b, qmx_tx ? TFT_YELLOW : TFT_ORANGE, INFO_PAD2);
        return;
    }
    if (test_tone) {
        snprintf(a, sizeof(a), "TEST 1500 Hz");
        if (tx_pwr >= 0) snprintf(b, sizeof(b), "QMX %s  %d.%d W", qmx_tx ? "TX" : "RX", tx_pwr / 10, tx_pwr % 10);
        else             snprintf(b, sizeof(b), "QMX %s", qmx_tx ? "TX" : "RX");
        line(a, INFO_Y_AUD1, &fonts::FreeSans9pt7b, TFT_YELLOW, INFO_PAD1);
        line(b, INFO_Y_AUD2, &fonts::FreeSans9pt7b, TFT_YELLOW, INFO_PAD2);
        return;
    }
    if (rig_client && tx_stop && (int32_t)(ms() - tx_stop_t) < 10000) {
        snprintf(b, sizeof(b), "TX ended %s", tx_stop);
        line(a, INFO_Y_AUD1, &fonts::FreeSans9pt7b, c, INFO_PAD1);
        line(b, INFO_Y_AUD2, &fonts::FreeSans9pt7b, TFT_ORANGE, INFO_PAD2);
        return;
    }
    if (rig_client) {
        if (spk) snprintf(b, sizeof(b), "out %ddB gaps %lu", play_peak_db,
                          (unsigned long)(play_underruns % 1000));
        else     snprintf(b, sizeof(b), "out %s", play_state());
        line(a, INFO_Y_AUD1, &fonts::FreeSans9pt7b, c, INFO_PAD1);
        line(b, INFO_Y_AUD2, &fonts::FreeSans9pt7b, c, INFO_PAD2);
    } else {
        line("", INFO_Y_AUD1, &fonts::FreeSans9pt7b, c, INFO_PAD1);
        line("QMX Dial by AH6K", INFO_Y_AUD2, &fonts::FreeSans9pt7b, TFT_LIGHTGREY, INFO_PAD2);
    }
}
// DIGI transmit audio handling: PASS = passthrough, BOOST = clean regenerated tone
static void info_btn()
{
    draw_button(0, INFO_Y_BTN, INFO_BTN_W, INFO_BTN_H, tx_regen ? "BOOST" : "PASS", TFT_CYAN);
}
static bool info_btn_hit(int x, int y)
{
    return button_hit(x, y, 0, INFO_Y_BTN, INFO_BTN_W, INFO_BTN_H);
}
static void info_draw()
{
    info_wifi();
    info_status();
    info_btn();
    info_txaudio();
}

// ---------------- CW screen ----------------
// Keyer speed: KS (standard CAT, not stored in the QMX's EEPROM).
// Keyer mode, CW center and passband are QMX menu items, read/written with MM.
// Setting CW center makes the QMX move the CW offset and sidetone to match (Auto-offset/tone).
#define WPM_MIN     5
#define WPM_MAX     50
#define CTR_STEP   50
#define CTR_MIN    500
#define CTR_MAX    900

static int  cw_wpm = 0;                     // 0 = unknown
static int  cw_ctr = 0;                    // Hz, 0 = unknown
static char cw_keyer[24] = "";
static uint32_t wpm_t = 0, ctr_set_t = 0;  // when WE last changed them (ignore stale replies)
static bool ctr_dirty = false;             // center changed here, not yet sent
static uint32_t ctr_dirty_t = 0;
static uint32_t cw_poll_t = 0;

static const char *path_keyer = "CW|CW Keyer|Keyer mode";
static char path_ctr[64] = "";             // found by the CW menu scan, e.g. "CW|CW center"

// CW filters. "CW|Choose filters" has one item per filter width, addressed by index:
//   MMCW|Choose filters|i?;  -> "MM7|6|50;"   (name = width in Hz)
//   MMCW|Choose filters|i;   -> "MMENABLED;" / "MMDISABLED;"
// The item that selects the active filter is found by scanning the CW menu for a name
// containing "passband" or "bandwidth".
#define MAX_FILT 16
static int  all_w[MAX_FILT], all_n = 0;     // every filter width the radio offers
static int  filt_w[MAX_FILT], filt_n = 0;   // the enabled ones = choices on the CW screen
static char path_bw[64] = "";               // e.g. "CW|CW passband"; empty = not found
enum { FS_START, FS_NAMES, FS_ENABLED, FS_BWPATH, FS_DONE };
static int  fscan = FS_START, fscan_i = 0;
static int  cw_bw = 0;                      // active filter width, 0 = unknown
static bool bw_dirty = false;
static uint32_t bw_dirty_t = 0, bw_set_t = 0;
static int  fscan_retry = 0;                // retries of the current scan step
static int  fscan_items = 0;                // CW menu items seen (diagnostics)
static uint32_t conn_t = 0;                 // when the radio connected (scan starts later)
static int  cw_poll_n = 0;                  // rotates center / keyer / filter reads

// One MM request in flight at a time, so we know what each reply belongs to
static int bscan_i = 0;
enum { MM_IDLE, MM_BAND_NAME, MM_GET_KEYER, MM_GET_CTR, MM_GET_COMP, MM_GET_STV, MM_GET_BW,
       MM_FILT_NAME, MM_FILT_EN, MM_CW_ITEM, MM_GET_SRX, MM_GET_STX, MM_SET };
static int mm_state = MM_IDLE;
static uint32_t mm_t = 0;

static void mm_send(int state, const char *cmd)
{
    cat_send(cmd);
    mm_state = state;
    mm_t = ms();
}

static bool icontains(const char *h, const char *n)
{
    size_t ln = strlen(n);
    for (; *h; h++) {
        size_t i = 0;
        while (i < ln && h[i] && tolower((unsigned char)h[i]) == tolower((unsigned char)n[i])) i++;
        if (i == ln) return true;
    }
    return false;
}

// Text after the last '|' of an MM reply, without the ';'
static void mm_name(const char *r, char *out, size_t n)
{
    const char *p = strrchr(r, '|');
    p = p ? p + 1 : r + 2;
    strncpy(out, p, n - 1);
    out[n - 1] = 0;
    char *semi = strchr(out, ';');
    if (semi) *semi = 0;
}

// ----- CW screen drawing -----
#define CW_BTN_W    42
#define CW_BTN_H    30
#define CW_BTN_DX   70
#define CW_SPD_DY   (-58)
#define CW_CTR_DY   (-22)
#define CW_BW_DY    14
#define CW_STV_DY   50                      // sidetone volume
#define CW_TXT_PAD  92                      // label width between the - and + buttons
static void cw_stv_draw();                  // sidetone row (state lives with the menu items below)
static void stv_adj(int d);

static void cw_speed()
{
    char s[24];
    if (cw_wpm) snprintf(s, sizeof(s), "%d wpm", cw_wpm);
    else        snprintf(s, sizeof(s), "-- wpm");
    text_at(s, 0, CW_SPD_DY, &fonts::FreeSans9pt7b, TFT_WHITE, CW_TXT_PAD);
}
static void cw_ctr_draw()
{
    char s[24];
    if (fscan == FS_DONE && !path_ctr[0]) snprintf(s, sizeof(s), "Center n/a");
    else if (cw_ctr) snprintf(s, sizeof(s), "Center %d", cw_ctr);
    else             snprintf(s, sizeof(s), "Center --");
    text_at(s, 0, CW_CTR_DY, &fonts::FreeSans9pt7b,
            ctr_dirty ? TFT_YELLOW : TFT_WHITE, CW_TXT_PAD);
}
static void cw_keyer_draw()
{
    char s[40];
    snprintf(s, sizeof(s), "Keyer: %s", cw_keyer[0] ? cw_keyer : "--");
    text_at(s, 0, 78, &fonts::FreeSans9pt7b, TFT_CYAN, 170);
}
static void cw_bw_draw()
{
    char s[24];
    if (fscan != FS_DONE)            snprintf(s, sizeof(s), "Filter ...");
    else if (!path_bw[0] || !filt_n) snprintf(s, sizeof(s), "Filter n/a");
    else if (cw_bw)                  snprintf(s, sizeof(s), "Filter %d", cw_bw);
    else                             snprintf(s, sizeof(s), "Filter --");
    text_at(s, 0, CW_BW_DY, &fonts::FreeSans9pt7b,
            bw_dirty ? TFT_YELLOW : TFT_WHITE, CW_TXT_PAD);

    // Diagnostics while something is missing: filters found/enabled, CW menu items seen
    char dg[40] = "";
    if (fscan == FS_DONE && (!path_bw[0] || !path_ctr[0] || !filt_n))
        snprintf(dg, sizeof(dg), "f%d/%d m%d %c%c", all_n, filt_n, fscan_items,
                 path_bw[0] ? 'P' : '-', path_ctr[0] ? 'C' : '-');
    text_at(dg, 0, 94, &fonts::FreeSans9pt7b, TFT_DARKGREY, 130);
}
static void cw_draw()
{
    line("CW", -88, &fonts::FreeSans9pt7b, TFT_DARKGREY, 60);
    const int rows[] = {CW_SPD_DY, CW_CTR_DY, CW_BW_DY, CW_STV_DY};
    for (int i = 0; i < 4; i++) {
        draw_button(-CW_BTN_DX, rows[i], CW_BTN_W, CW_BTN_H, "-", TFT_WHITE);
        draw_button( CW_BTN_DX, rows[i], CW_BTN_W, CW_BTN_H, "+", TFT_WHITE);
    }
    cw_speed();
    cw_ctr_draw();
    cw_bw_draw();
    cw_stv_draw();
    cw_keyer_draw();
}

// ----- CW actions -----
static void cw_speed_adj(int d)
{
    if (cw_wpm == 0 || d == 0) return;
    cw_wpm += d;
    if (cw_wpm < WPM_MIN) cw_wpm = WPM_MIN;
    if (cw_wpm > WPM_MAX) cw_wpm = WPM_MAX;
    char c[24];
    snprintf(c, sizeof(c), "KS%03d;", cw_wpm);
    cat_send(c);
    wpm_t = ms();
    cw_speed();
}

// CW center is a menu item stored in the QMX's EEPROM, so send it only once you stop pressing
static void cw_ctr_adj(int d)
{
    if (cw_ctr == 0 || !path_ctr[0]) return;
    cw_ctr = ((cw_ctr + CTR_STEP / 2) / CTR_STEP) * CTR_STEP;   // onto the 50 Hz grid
    cw_ctr += d * CTR_STEP;
    if (cw_ctr < CTR_MIN) cw_ctr = CTR_MIN;
    if (cw_ctr > CTR_MAX) cw_ctr = CTR_MAX;
    ctr_dirty = true;
    ctr_dirty_t = ms();
    cw_ctr_draw();
}

// Step through the enabled filter widths; written to the radio once you stop pressing
static void cw_bw_adj(int d)
{
    if (fscan != FS_DONE || !path_bw[0] || filt_n == 0) return;
    int i = 0;
    while (i < filt_n && filt_w[i] != cw_bw) i++;
    if (i == filt_n) i = (d > 0) ? -1 : filt_n;      // current width not in list
    i += d;
    if (i < 0)       i = 0;
    if (i >= filt_n) i = filt_n - 1;
    if (filt_w[i] == cw_bw) return;
    cw_bw = filt_w[i];
    bw_dirty = true;
    bw_dirty_t = ms();
    cw_bw_draw();
}

static void cw_tap(int x, int y)
{
    if      (button_hit(x, y, -CW_BTN_DX, CW_SPD_DY,  CW_BTN_W, CW_BTN_H)) cw_speed_adj(-1);
    else if (button_hit(x, y,  CW_BTN_DX, CW_SPD_DY,  CW_BTN_W, CW_BTN_H)) cw_speed_adj(+1);
    else if (button_hit(x, y, -CW_BTN_DX, CW_CTR_DY, CW_BTN_W, CW_BTN_H)) cw_ctr_adj(-1);
    else if (button_hit(x, y,  CW_BTN_DX, CW_CTR_DY, CW_BTN_W, CW_BTN_H)) cw_ctr_adj(+1);
    else if (button_hit(x, y, -CW_BTN_DX, CW_BW_DY,   CW_BTN_W, CW_BTN_H)) cw_bw_adj(-1);
    else if (button_hit(x, y,  CW_BTN_DX, CW_BW_DY,   CW_BTN_W, CW_BTN_H)) cw_bw_adj(+1);
    else if (button_hit(x, y, -CW_BTN_DX, CW_STV_DY,  CW_BTN_W, CW_BTN_H)) stv_adj(-1);
    else if (button_hit(x, y,  CW_BTN_DX, CW_STV_DY,  CW_BTN_W, CW_BTN_H)) stv_adj(+1);
}

// ---------------- AUDIO screen ----------------
// Volume: AG (AF gain, 0.25 dB units, 0-799).  RF gain: RG (dB, applies to the current band).
// Compression: QMX menu item SSB|Microphone|Compression (dB), via MM; SSB transmit only.
// Sidetone volume (shown on the CW screen): QMX menu item CW|Sidetone volume, via MM.
#define AF_STEP     4               // 1 dB per click
#define AFG_MAX      799
#define RF_MAX      99              // range not documented
#define COMP_MAX    30              // manual allows more, but calls very high values silly

static int  af_gain = -1, rf_gain = -1, comp = -1;     // -1 = unknown
static bool comp_na = false;                           // radio rejected the menu path
static uint32_t af_t = 0, rf_t = 0, comp_set_t = 0;    // when WE last changed them
static bool comp_dirty = false;                        // changed here, not yet sent
static uint32_t comp_dirty_t = 0;
static uint32_t au_poll_t = 0;
static const char *path_comp = "SSB|Microphone|Compression";

// Sidetone volume: QMX menu item CW|Sidetone volume (default 70; range not documented)
#define STV_STEP    5
#define STV_MAX     100
static int  stv = -1;                                  // -1 = unknown
static bool stv_na = false;
static bool stv_dirty = false;
static uint32_t stv_dirty_t = 0, stv_set_t = 0;
static const char *path_stv = "CW|Sidetone volume";

#define AU_BTN_W    42
#define AU_BTN_H    30
#define AU_BTN_DX   70
#define AU_VOL_DY   (-44)
#define AU_RF_DY    (-4)
#define AU_COMP_DY  36
#define AU_TXT_PAD  92

static void au_af()
{
    char s[24];
    if (af_gain < 0) snprintf(s, sizeof(s), "Vol --");
    else             snprintf(s, sizeof(s), "Vol %d dB", (af_gain + 2) / 4);
    text_at(s, 0, AU_VOL_DY, &fonts::FreeSans9pt7b, TFT_WHITE, AU_TXT_PAD);
}
static void au_rf()
{
    char s[24];
    if (rf_gain < 0) snprintf(s, sizeof(s), "RF --");
    else             snprintf(s, sizeof(s), "RF %d dB", rf_gain);
    text_at(s, 0, AU_RF_DY, &fonts::FreeSans9pt7b, TFT_WHITE, AU_TXT_PAD);
}
static void au_comp()
{
    char s[24];
    if (comp_na)       snprintf(s, sizeof(s), "Comp n/a");
    else if (comp < 0) snprintf(s, sizeof(s), "Comp --");
    else               snprintf(s, sizeof(s), "Comp %d", comp);
    text_at(s, 0, AU_COMP_DY, &fonts::FreeSans9pt7b,
            comp_dirty ? TFT_YELLOW : TFT_WHITE, AU_TXT_PAD);
}
static void cw_stv_draw()
{
    char s[24];
    if (stv_na)       snprintf(s, sizeof(s), "Side n/a");
    else if (stv < 0) snprintf(s, sizeof(s), "Side --");
    else              snprintf(s, sizeof(s), "Side %d", stv);
    text_at(s, 0, CW_STV_DY, &fonts::FreeSans9pt7b,
            stv_dirty ? TFT_YELLOW : TFT_WHITE, CW_TXT_PAD);
}
static void au_draw()
{
    line("AUDIO", -80, &fonts::FreeSans9pt7b, TFT_DARKGREY, 70);
    const int rows[] = {AU_VOL_DY, AU_RF_DY, AU_COMP_DY};
    for (int i = 0; i < 3; i++) {
        draw_button(-AU_BTN_DX, rows[i], AU_BTN_W, AU_BTN_H, "-", TFT_WHITE);
        draw_button( AU_BTN_DX, rows[i], AU_BTN_W, AU_BTN_H, "+", TFT_WHITE);
    }
    au_af();
    au_rf();
    au_comp();
}

static void af_adj(int d)
{
    if (af_gain < 0 || d == 0) return;
    af_gain += d * AF_STEP;
    if (af_gain < 0)      af_gain = 0;
    if (af_gain > AFG_MAX) af_gain = AFG_MAX;
    char c[24];
    snprintf(c, sizeof(c), "AG0%03d;", af_gain);
    cat_send(c);
    af_t = ms();
    au_af();
}
static void rf_adj(int d)
{
    if (rf_gain < 0 || d == 0) return;
    rf_gain += d;
    if (rf_gain < 0)      rf_gain = 0;
    if (rf_gain > RF_MAX) rf_gain = RF_MAX;
    char c[24];
    snprintf(c, sizeof(c), "RG%d;", rf_gain);
    cat_send(c);
    rf_t = ms();
    au_rf();
}
// Menu item: written once you stop pressing (see cw_service)
static void comp_adj(int d)
{
    if (comp < 0 || d == 0) return;
    comp += d;
    if (comp < 0)        comp = 0;
    if (comp > COMP_MAX) comp = COMP_MAX;
    comp_dirty = true;
    comp_dirty_t = ms();
    au_comp();
}
// Menu item: written once you stop pressing (see cw_service)
static void stv_adj(int d)
{
    if (stv < 0 || d == 0) return;
    stv += d * STV_STEP;
    if (stv < 0)       stv = 0;
    if (stv > STV_MAX) stv = STV_MAX;
    stv_dirty = true;
    stv_dirty_t = ms();
    cw_stv_draw();
}

static void au_tap(int x, int y)
{
    if      (button_hit(x, y, -AU_BTN_DX, AU_VOL_DY,  AU_BTN_W, AU_BTN_H)) af_adj(-1);
    else if (button_hit(x, y,  AU_BTN_DX, AU_VOL_DY,  AU_BTN_W, AU_BTN_H)) af_adj(+1);
    else if (button_hit(x, y, -AU_BTN_DX, AU_RF_DY,   AU_BTN_W, AU_BTN_H)) rf_adj(-1);
    else if (button_hit(x, y,  AU_BTN_DX, AU_RF_DY,   AU_BTN_W, AU_BTN_H)) rf_adj(+1);
    else if (button_hit(x, y, -AU_BTN_DX, AU_COMP_DY, AU_BTN_W, AU_BTN_H)) comp_adj(-1);
    else if (button_hit(x, y,  AU_BTN_DX, AU_COMP_DY, AU_BTN_W, AU_BTN_H)) comp_adj(+1);
}

// ---------------- SSB screen ----------------
// Shown only in LSB / USB. Frequency readout (knob tunes) plus the QMX menu items
// SSB|Filter RX and SSB|Filter TX (list: 2500 / 2700 / 2900 / 3200 Hz), via MM.
static const int ssb_fw[] = {2500, 2700, 2900, 3200};
#define SSB_NFW     4
#define SSB_FREQ_DY (-36)
#define SSB_RX_DY   10
#define SSB_TX_DY   48
static const char *path_srx = "SSB|Filter RX";
static const char *path_stx = "SSB|Filter TX";
static int  ssb_rx = -1, ssb_tx = -1;                  // Hz, -1 = unknown
static bool srx_na = false, stx_na = false;
static bool srx_dirty = false, stx_dirty = false;
static uint32_t srx_dirty_t = 0, stx_dirty_t = 0, srx_set_t = 0, stx_set_t = 0;
static uint32_t ssb_poll_t = 0;
static int  ssb_poll_n = 0;

static void ssb_title()
{
    char s[24];
    snprintf(s, sizeof(s), "SSB  %s", mode ? mode_name(mode) : "--");
    line(s, -86, &fonts::FreeSans9pt7b, TFT_CYAN, 110);
}
// Which VFO, then the big frequency (whatever the knob tunes), then the other one in split
static void ssb_freq()
{
    const char *v = split ? (tune_tx ? "SPLIT  tuning TX" : "SPLIT  tuning RX")
                          : (vfo_rx == '1' ? "VFO B" : "VFO A");
    line(v, -64, &fonts::FreeSans9pt7b,
         split ? TFT_YELLOW : (vfo_rx == '1' ? TFT_ORANGE : TFT_LIGHTGREY), 170);
    char s[20];
    fmt_freq(s, sizeof(s), tx_target() ? txfreq : freq);
    line(s, SSB_FREQ_DY, &fonts::FreeSansBold18pt7b, tx_target() ? TFT_YELLOW : TFT_GREEN, 190);
    char o[32] = "";
    if (split) {
        char f2[20];
        fmt_freq(f2, sizeof(f2), tx_target() ? freq : txfreq);
        snprintf(o, sizeof(o), "%s %s", tx_target() ? "RX" : "TX", f2);
    }
    line(o, 78, &fonts::FreeSans9pt7b, TFT_YELLOW, 140);
}
static void ssb_filt_draw(bool txrow)
{
    char s[24];
    int v = txrow ? ssb_tx : ssb_rx;
    bool na = txrow ? stx_na : srx_na;
    const char *nm = txrow ? "TX" : "RX";
    if (na)         snprintf(s, sizeof(s), "%s n/a", nm);
    else if (v < 0) snprintf(s, sizeof(s), "%s --", nm);
    else            snprintf(s, sizeof(s), "%s %d", nm, v);
    bool dirty = txrow ? stx_dirty : srx_dirty;
    text_at(s, 0, txrow ? SSB_TX_DY : SSB_RX_DY, &fonts::FreeSans9pt7b,
            dirty ? TFT_YELLOW : TFT_WHITE, CW_TXT_PAD);
}
static void ssb_draw()
{
    ssb_title();
    ssb_freq();
    const int rows[] = {SSB_RX_DY, SSB_TX_DY};
    for (int i = 0; i < 2; i++) {
        draw_button(-CW_BTN_DX, rows[i], CW_BTN_W, CW_BTN_H, "-", TFT_WHITE);
        draw_button( CW_BTN_DX, rows[i], CW_BTN_W, CW_BTN_H, "+", TFT_WHITE);
    }
    ssb_filt_draw(false);
    ssb_filt_draw(true);
}

// Knob on the SSB screen: tune like the VFO screen, but redraw this screen
static void ssb_tune(int d)
{
    if (d == 0) return;
    if (tx_target()) {
        if (txfreq == 0) return;
        txfreq = step_freq(txfreq, d);
        send_tx();
    } else {
        if (freq == 0) return;
        freq = step_freq(freq, d);
        send_freq();
    }
    ssb_freq();
}

// Step through the four widths; written to the radio once you stop pressing
static void ssb_filt_adj(bool txrow, int d)
{
    int &v = txrow ? ssb_tx : ssb_rx;
    if (v < 0 || (txrow ? stx_na : srx_na)) return;
    int i = 0;
    while (i < SSB_NFW && ssb_fw[i] != v) i++;
    if (i == SSB_NFW) i = (d > 0) ? -1 : SSB_NFW;    // current value not in the list
    i += d;
    if (i < 0)        i = 0;
    if (i >= SSB_NFW) i = SSB_NFW - 1;
    if (ssb_fw[i] == v) return;
    v = ssb_fw[i];
    if (txrow) { stx_dirty = true; stx_dirty_t = ms(); }
    else       { srx_dirty = true; srx_dirty_t = ms(); }
    ssb_filt_draw(txrow);
}

static void ssb_tap(int x, int y)
{
    if      (button_hit(x, y, -CW_BTN_DX, SSB_RX_DY, CW_BTN_W, CW_BTN_H)) ssb_filt_adj(false, -1);
    else if (button_hit(x, y,  CW_BTN_DX, SSB_RX_DY, CW_BTN_W, CW_BTN_H)) ssb_filt_adj(false, +1);
    else if (button_hit(x, y, -CW_BTN_DX, SSB_TX_DY, CW_BTN_W, CW_BTN_H)) ssb_filt_adj(true, -1);
    else if (button_hit(x, y,  CW_BTN_DX, SSB_TX_DY, CW_BTN_W, CW_BTN_H)) ssb_filt_adj(true, +1);
}

// Reply to MMSSB|Filter RX; / TX;  ("MM2700;")
static void ssb_filt_reply(bool txrow, bool ok, const char *r)
{
    bool &na = txrow ? stx_na : srx_na;
    int  &v  = txrow ? ssb_tx : ssb_rx;
    bool dirty = txrow ? stx_dirty : srx_dirty;
    uint32_t set_t = txrow ? stx_set_t : srx_set_t;
    if (!ok) {
        if (!na) { na = true; if (screen == SCR_SSB) ssb_filt_draw(txrow); }
        return;
    }
    if (dirty || ms() - set_t <= 1500) return;     // our own change is still on its way
    int w = atoi(r + 2);
    if (w <= 0) return;
    if (na || w != v) {
        na = false;
        v = w;
        if (screen == SCR_SSB) ssb_filt_draw(txrow);
    }
}

// Filter scan: called when a level ends ("?;" reply or no answer)
static void fscan_end()
{
    fscan_i = 0;
    if (fscan == FS_NAMES)        fscan = all_n ? FS_ENABLED : FS_BWPATH;
    else if (fscan == FS_ENABLED) fscan = FS_BWPATH;
    else                          fscan = FS_DONE;
    if (fscan == FS_DONE && screen == SCR_CW) { cw_bw_draw(); cw_ctr_draw(); }
}

static void fscan_step()
{
    char cmd[64];
    switch (fscan) {
        case FS_NAMES:
            snprintf(cmd, sizeof(cmd), "MMCW|Choose filters|%d?;", fscan_i);
            mm_send(MM_FILT_NAME, cmd);
            break;
        case FS_ENABLED:
            if (fscan_i >= all_n) { fscan_end(); return; }
            snprintf(cmd, sizeof(cmd), "MMCW|Choose filters|%d;", fscan_i);
            mm_send(MM_FILT_EN, cmd);
            break;
        case FS_BWPATH:
            if (fscan_i > 40) { fscan_end(); return; }
            snprintf(cmd, sizeof(cmd), "MMCW|%d?;", fscan_i);
            mm_send(MM_CW_ITEM, cmd);
            break;
    }
}

// MM replies, routed here while a request is outstanding
static void mm_reply(const char *r)
{
    int st = mm_state;
    fscan_retry = 0;
    mm_state = MM_IDLE;
    bool ok = strncmp(r, "MM", 2) == 0;
    switch (st) {
        case MM_GET_KEYER:
            if (ok) {
                strncpy(cw_keyer, r + 2, sizeof(cw_keyer) - 1);
                cw_keyer[sizeof(cw_keyer) - 1] = 0;
                char *semi = strchr(cw_keyer, ';');
                if (semi) *semi = 0;
                if (screen == SCR_CW) cw_keyer_draw();
            }
            break;
        case MM_GET_CTR:
            if (ok && !ctr_dirty && ms() - ctr_set_t > 1500) {
                int t = atoi(r + 2);
                if (t > 0 && t != cw_ctr) {
                    cw_ctr = t;
                    if (screen == SCR_CW) cw_ctr_draw();
                }
            }
            break;
        case MM_GET_COMP:
            if (!ok) {
                if (!comp_na) { comp_na = true; if (screen == SCR_AUDIO) au_comp(); }
            } else if (!comp_dirty && ms() - comp_set_t > 1500) {
                int v = atoi(r + 2);
                comp_na = false;
                if (v != comp) {
                    comp = v;
                    if (screen == SCR_AUDIO) au_comp();
                }
            }
            break;
        case MM_BAND_NAME:                  // "MM20;" = 20 m; 0 or "?;" = no more bands
            {
                int m = ok ? atoi(r + 2) : 0;
                if (m > 0 && n_radio_bands < 16) radio_bands[n_radio_bands++] = m;
                if (!ok || ++bscan_i >= 16) {
                    bscan_state = 2;
                    if (screen == SCR_INFO) info_status();
                    if (screen == SCR_VFO)  vfo_info();
                }
            }
            break;
        case MM_GET_STV:
            if (!ok) {
                if (!stv_na) { stv_na = true; if (screen == SCR_CW) cw_stv_draw(); }
            } else if (!stv_dirty && ms() - stv_set_t > 1500) {
                int v = atoi(r + 2);
                stv_na = false;
                if (v != stv) {
                    stv = v;
                    if (screen == SCR_CW) cw_stv_draw();
                }
            }
            break;
        case MM_FILT_NAME:                  // "MM7|6|50;" -> width 50
            if (!ok || all_n >= MAX_FILT) { fscan_end(); break; }
            {
                char nm[16];
                mm_name(r, nm, sizeof(nm));
                all_w[all_n++] = atoi(nm);
                fscan_i++;
            }
            break;
        case MM_FILT_EN:                    // "MMENABLED;" / "MMDISABLED;"
            if (ok && strstr(r, "ENABLED") && !strstr(r, "DISABLED") && filt_n < MAX_FILT)
                filt_w[filt_n++] = all_w[fscan_i];
            fscan_i++;
            break;
        case MM_CW_ITEM:                    // looking for "CW passband" and "CW center"
            if (!ok) { fscan_end(); cw_poll_t = 0; break; }
            {
                char nm[40];
                mm_name(r, nm, sizeof(nm));
                fscan_items++;
                if (!icontains(nm, "choose") &&
                    (icontains(nm, "passband") || icontains(nm, "bandwidth")))
                    snprintf(path_bw, sizeof(path_bw), "CW|%s", nm);
                else if (icontains(nm, "center") || icontains(nm, "centre")) {
                    // QMX reports this one as "CW center(": drop anything from '('
                    // and trailing spaces; "CW|CW center" is the path that works
                    char *paren = strchr(nm, '(');
                    if (paren) *paren = 0;
                    size_t L = strlen(nm);
                    while (L && nm[L - 1] == ' ') nm[--L] = 0;
                    snprintf(path_ctr, sizeof(path_ctr), "CW|%s", nm);
                }
                fscan_i++;
                if (path_bw[0] && path_ctr[0]) { fscan_end(); cw_poll_t = 0; }   // found both
            }
            break;
        case MM_GET_BW:
            if (ok && !bw_dirty && ms() - bw_set_t > 1500) {
                int w = atoi(r + 2);
                if (w > 0 && w != cw_bw) {
                    cw_bw = w;
                    if (screen == SCR_CW) cw_bw_draw();
                }
            }
            break;
        case MM_GET_SRX: ssb_filt_reply(false, ok, r); break;
        case MM_GET_STX: ssb_filt_reply(true,  ok, r); break;
        default:
            break;                          // MM_SET: nothing to do with the reply
    }
}

// Runs every loop: deferred menu writes, and polling while the CW or AUDIO screen is up
static void cw_service(uint32_t now)
{
    if (!connected) {
        mm_state = MM_IDLE;
        bscan_state = 0;                    // re-read the bands on the next connection
        if (fscan != FS_START) {            // rescan filters on the next connection
            fscan = FS_START;
            all_n = filt_n = 0;
            path_bw[0] = 0;
            path_ctr[0] = 0;
            cw_bw = 0;
            cw_ctr = 0;
        }
        return;
    }
    if (mm_state != MM_IDLE) {              // waiting for a reply
        if (now - mm_t > 1000) {
            int st = mm_state;
            mm_state = MM_IDLE;
            bool scan = (st == MM_FILT_NAME || st == MM_FILT_EN || st == MM_CW_ITEM ||
                         st == MM_BAND_NAME);
            if (scan && ++fscan_retry > 2) {     // no answer 3 times: skip on
                fscan_retry = 0;
                if (st == MM_BAND_NAME) {
                    bscan_state = 2;
                    if (screen == SCR_INFO) info_status();
                }
                else if (st == MM_FILT_EN) fscan_i++;
                else                       fscan_end();
            }
            // otherwise fscan_step() repeats the same request on the next pass
        }
        return;
    }

    if (bw_dirty && now - bw_dirty_t > 800) {
        char cmd[96];
        snprintf(cmd, sizeof(cmd), "MM%s=%d;", path_bw, cw_bw);
        mm_send(MM_SET, cmd);
        cat_send("MU;");
        bw_dirty = false;
        bw_set_t = now;
        if (screen == SCR_CW) cw_bw_draw();
        return;
    }

    // Bands: read "Band name (m)" from each column of the Band config. table, once per connection
    if (bscan_state != 2) {
        if (now - conn_t < 800) return;     // let the radio settle after connecting
        if (bscan_state == 0) {
            bscan_state = 1;
            bscan_i = 0;
            n_radio_bands = 0;
            fscan_retry = 0;
        }
        char cmd[64];
        snprintf(cmd, sizeof(cmd), "MMBand config.|Band name (m)[%d];", bscan_i);
        mm_send(MM_BAND_NAME, cmd);
        return;
    }

    if (fscan == FS_START) {                // read the filter list once per connection
        if (now - conn_t < 1500) return;    // let the radio settle after connecting
        fscan = FS_NAMES;
        fscan_retry = fscan_items = 0;
        fscan_i = 0;
        all_n = filt_n = 0;
        path_bw[0] = 0;
        path_ctr[0] = 0;
        if (screen == SCR_CW) { cw_bw_draw(); cw_ctr_draw(); }
    }
    if (fscan != FS_DONE) {
        fscan_step();
        return;
    }

    if (ctr_dirty && now - ctr_dirty_t > 800) {
        char cmd[160];
        snprintf(cmd, sizeof(cmd), "MM%s=%d;", path_ctr, cw_ctr);
        mm_send(MM_SET, cmd);
        cat_send("MU;");                    // make the menu change take effect now
        ctr_dirty = false;
        ctr_set_t = now;
        if (screen == SCR_CW) cw_ctr_draw();
        return;
    }

    if (comp_dirty && now - comp_dirty_t > 800) {
        char cmd[96];
        snprintf(cmd, sizeof(cmd), "MM%s=%d;", path_comp, comp);
        mm_send(MM_SET, cmd);
        cat_send("MU;");
        comp_dirty = false;
        comp_set_t = now;
        if (screen == SCR_AUDIO) au_comp();
        return;
    }

    if (stv_dirty && now - stv_dirty_t > 800) {
        char cmd[96];
        snprintf(cmd, sizeof(cmd), "MM%s=%d;", path_stv, stv);
        mm_send(MM_SET, cmd);
        cat_send("MU;");
        stv_dirty = false;
        stv_set_t = now;
        if (screen == SCR_CW) cw_stv_draw();
        return;
    }

    if (srx_dirty && now - srx_dirty_t > 800) {
        char cmd[64];
        snprintf(cmd, sizeof(cmd), "MM%s=%d;", path_srx, ssb_rx);
        mm_send(MM_SET, cmd);
        cat_send("MU;");
        srx_dirty = false;
        srx_set_t = now;
        if (screen == SCR_SSB) ssb_filt_draw(false);
        return;
    }
    if (stx_dirty && now - stx_dirty_t > 800) {
        char cmd[64];
        snprintf(cmd, sizeof(cmd), "MM%s=%d;", path_stx, ssb_tx);
        mm_send(MM_SET, cmd);
        cat_send("MU;");
        stx_dirty = false;
        stx_set_t = now;
        if (screen == SCR_SSB) ssb_filt_draw(true);
        return;
    }

    if (screen == SCR_SSB && now - ssb_poll_t > 1500) {
        ssb_poll_t = now;
        char cmd[64];
        bool txrow = (ssb_poll_n++ & 1);
        snprintf(cmd, sizeof(cmd), "MM%s;", txrow ? path_stx : path_srx);
        mm_send(txrow ? MM_GET_STX : MM_GET_SRX, cmd);
        return;
    }

    if (screen == SCR_AUDIO && now - au_poll_t > 1500) {
        au_poll_t = now;
        char cmd[96];
        if (now - af_t > 800) cat_send("AG0;");
        if (now - rf_t > 800) cat_send("RG;");
        snprintf(cmd, sizeof(cmd), "MM%s;", path_comp);
        mm_send(MM_GET_COMP, cmd);
        return;
    }

    if (screen == SCR_CW && now - cw_poll_t > 1500) {
        cw_poll_t = now;
        if (now - wpm_t > 800) cat_send("KS;");
        char cmd[160];
        int which = cw_poll_n++ % 4;
        if (which == 2 && !path_bw[0])  which = 1;
        if (which == 0 && !path_ctr[0]) which = 1;
        if (which == 3) {
            snprintf(cmd, sizeof(cmd), "MM%s;", path_stv);
            mm_send(MM_GET_STV, cmd);
        } else if (which == 0) {
            snprintf(cmd, sizeof(cmd), "MM%s;", path_ctr);
            mm_send(MM_GET_CTR, cmd);
        } else if (which == 1) {
            snprintf(cmd, sizeof(cmd), "MM%s;", path_keyer);
            mm_send(MM_GET_KEYER, cmd);
        } else {
            snprintf(cmd, sizeof(cmd), "MM%s;", path_bw);
            mm_send(MM_GET_BW, cmd);
        }
    }
}

// ---------------- PAN screen ----------------
#define PAN_Y      74                       // spectrum area top (screen y)
#define PAN_H      84                       // spectrum area height
#define PAN_RANGE  50.0f                    // dB shown top to bottom
static M5Canvas *pan_spr = nullptr;
static float pan_floor = -120;              // auto-tracked noise floor (dB)

static float pan_hz_per_px() { return (float)pan_span / PAN_W; }
// Sprites are created when their screen is shown and freed when it is left (RAM is tight)
static M5Canvas *make_sprite(int w, int h, int depth)
{
    M5Canvas *c = new M5Canvas(&M5.Display);
    c->setColorDepth(depth);
    if (!c->createSprite(w, h)) { delete c; return nullptr; }
    return c;
}
static void free_sprite(M5Canvas *&c)
{
    if (c) { c->deleteSprite(); delete c; c = nullptr; }
}

static bool spec_screen(int s) { return s == SCR_PAN; }

// View toggle button at the top of the PAN screen: shows the current view, tap to switch
#define VIEW_BTN_DY   (-100)
#define VIEW_BTN_W    60
#define VIEW_BTN_H    20
static void view_btn()
{
    const char *lbl = pan_3d ? "3D" : "PAN";
    uint16_t c = pan_audio_ok ? TFT_CYAN : TFT_ORANGE;      // orange: no audio from the QMX
    draw_button(0, VIEW_BTN_DY, VIEW_BTN_W, VIEW_BTN_H, lbl, c);
}
static bool view_btn_hit(int x, int y)
{
    return button_hit(x, y, 0, VIEW_BTN_DY, VIEW_BTN_W, VIEW_BTN_H);
}

// Frequency and mode at the top of the PAN and 3D screens
static void pan_header()
{
    char f[20];
    fmt_freq(f, sizeof(f), freq);
    text_at(f, 0, -78, &fonts::FreeSansBold12pt7b, TFT_GREEN, 200);
    text_at(mode_name(mode), 0, -56, &fonts::FreeSans9pt7b, TFT_CYAN, 100);
}

// Edge labels relative to the dial frequency, e.g. "-36k" ... "+12k"
// Tap the left label to narrow the range, the right one to widen it (both views).
#define SPAN_LBL_DX_PAN 78
#define SPAN_LBL_DY_PAN 48
#define SPAN_LBL_DX_3D  70
#define SPAN_LBL_DY_3D  74
#define SPAN_LBL_W      50                  // tap area
#define SPAN_LBL_H      30
static void span_labels(int dx, int dy)
{
    char s[12];
    int k = pan_span / 2000;
    bool lo_end = pan_span <= PAN_SPAN_STEP, hi_end = pan_span >= PAN_SPAN_STEP * PAN_SPAN_LEVELS;
    snprintf(s, sizeof(s), "-%dk", k);
    text_at(s, -dx, dy, &fonts::FreeSans9pt7b, lo_end ? TFT_DARKGREY : TFT_LIGHTGREY, 44);
    snprintf(s, sizeof(s), "+%dk", k);
    text_at(s,  dx, dy, &fonts::FreeSans9pt7b, hi_end ? TFT_DARKGREY : TFT_LIGHTGREY, 44);
}
static void pan_scale() { span_labels(SPAN_LBL_DX_PAN, SPAN_LBL_DY_PAN); }

// Returns -1 (narrower) / +1 (wider) if a range label was tapped, else 0
static int span_label_hit(int x, int y)
{
    int dx = pan_3d ? SPAN_LBL_DX_3D : SPAN_LBL_DX_PAN;
    int dy = pan_3d ? SPAN_LBL_DY_3D : SPAN_LBL_DY_PAN;
    if (button_hit(x, y, -dx, dy, SPAN_LBL_W, SPAN_LBL_H)) return -1;
    if (button_hit(x, y,  dx, dy, SPAN_LBL_W, SPAN_LBL_H)) return +1;
    return 0;
}

// The dial frequency is always the centre column (the view is dial +/- pan_span/2)
static int pan_marker_x() { return PAN_W / 2; }

// Take the latest spectrum and update the auto noise floor; returns the dB level at the bottom
static float pan_take(float *px)
{
    memcpy(px, pan_px, sizeof(float) * PAN_W);
    pan_ready = false;
    float sorted[PAN_W];                             // floor = 20th-percentile column
    memcpy(sorted, px, sizeof(sorted));
    int k = PAN_W / 5;
    for (int i = 0; i <= k; i++)                     // partial selection sort
        for (int j = i + 1; j < PAN_W; j++)
            if (sorted[j] < sorted[i]) { float t = sorted[i]; sorted[i] = sorted[j]; sorted[j] = t; }
    float nf = sorted[k];
    pan_floor = (pan_floor < -119) ? nf : pan_floor * 0.9f + nf * 0.1f;
    return pan_floor - 5;
}

static void pan_draw_spectrum()
{
    if (!pan_spr) pan_spr = make_sprite(PAN_W, PAN_H, 8);   // retry if memory was short
    if (!pan_spr) { pan_ready = false; return; }
    float px[PAN_W];
    float bottom = pan_take(px);

    auto &c = *pan_spr;
    c.fillSprite(TFT_BLACK);
    for (int g = 1; g < 5; g++) c.drawFastHLine(0, g * PAN_H / 5, PAN_W, 0x4208);   // 10 dB grid
    int mx = pan_marker_x();
    c.drawFastVLine(mx, 0, PAN_H, 0x7800);                                           // tuned freq
    int prev_y = -1;
    for (int x = 0; x < PAN_W; x++) {
        float v = (px[x] - bottom) / PAN_RANGE;
        if (v < 0) v = 0;
        if (v > 1) v = 1;
        int y = PAN_H - 1 - (int)(v * (PAN_H - 1));
        c.drawFastVLine(x, y, PAN_H - y, 0x0320);                                    // fill
        if (prev_y >= 0) c.drawLine(x - 1, prev_y, x, y, TFT_GREEN);                 // trace
        prev_y = y;
    }
    c.pushSprite(0, PAN_Y);
}

static void pan_draw()
{
    if (!pan_spr) pan_spr = make_sprite(PAN_W, PAN_H, 8);    // 8-bit: ~20 KB
    view_btn();
    pan_header();
    pan_scale();
    pan_ready = false;
}

// Entering / leaving the spectrum screens (PAN, 3D): IQ mode on / off
static void pan_enter()
{
    pan_floor = -120;
    pan_active = true;
    cat_send("Q91;");                         // IQ mode on (not saved by the QMX)
}

static void pan_leave()
{
    pan_active = false;
    cat_send("Q90;");                         // back to normal audio
}

static void pan_tune(int d)
{
    if (freq == 0 || d == 0) return;
    freq = step_freq(freq, d);
    send_freq();
    pan_header();
}

// Tap on the spectrum: tune there (rounded to the step)
static void pan_tap(int x, int y)
{
    if (freq == 0 || y < PAN_Y || y >= PAN_Y + PAN_H) return;
    int64_t f = (int64_t)freq + (int64_t)lroundf((x - pan_marker_x()) * pan_hz_per_px());
    int64_t st = step;
    f = ((f + st / 2) / st) * st;
    if (f < 100000) return;
    freq = (uint32_t)f;
    send_freq();
    pan_header();
}

// ---------------- 3D waterfall screen ----------------
// Each new spectrum becomes the front row; older rows shrink towards a horizon, like a
// perspective view of the band receding into the distance. Drawn back to front, with each
// row blanking what lies behind it.
#define W3D_ROWS   36                       // history depth (~2.4 s at 15 updates/s)
#define W3D_Y      72                       // area top (screen y)
#define W3D_H      112                      // area height
#define W3D_FRONT  0.86f                    // front row width (fraction of 240 px)
#define W3D_BACK   0.50f                    // back row width (fraction of 240 px)
#define W3D_AMP    70.0f                    // front row peak height, px
#define W3D_GRID   0x6B6D                   // grid colour (mid grey)
#define W3D_GRID_HZ (pan_span <= 6000 ? 1000 : 2000)   // floor lines every 1 or 2 kHz
#define W3D_GRID_ROWS 6                     // depth lines / wall posts every 6 rows
#define W3D_DECIM_MAX 8                     // slowest setting: 8 spectra merged per row

static M5Canvas *w3d_spr = nullptr;
static uint8_t  *w3d_hist = nullptr;        // W3D_ROWS x PAN_W levels, 0..255
static int w3d_head = 0, w3d_n = 0;
static uint8_t w3d_merge[PAN_W];            // peak-hold of the spectra going into the next row
static int w3d_merged = 0;
static int w3d_decim = 2;                   // spectra merged per row: 1 = fastest flow (knob sets it)
static bool w3d_edit = false;               // speed button active: knob sets the speed
static uint32_t w3d_edit_t = 0;             // last speed change (edit ends after 2 s idle)
#define W3D_BTN_DY  78                      // speed button, below the waterfall
#define W3D_BTN_W   64
#define W3D_BTN_H   24

// Level 0..255 -> blue / cyan / yellow / red, dimmed by bright (0..1)
static uint16_t w3d_color(int lv, float bright)
{
    float r, g, b, t = lv / 255.0f;
    if (t < 0.33f)      { float u = t / 0.33f;          r = 0;     g = u;     b = 0.5f + 0.5f * u; }
    else if (t < 0.66f) { float u = (t - 0.33f) / 0.33f; r = u;     g = 1;     b = 1 - u; }
    else                { float u = (t - 0.66f) / 0.34f; r = 1;     g = 1 - u; b = 0; }
    return M5.Display.color565((uint8_t)(r * 255 * bright), (uint8_t)(g * 255 * bright),
                               (uint8_t)(b * 255 * bright));
}

static void w3d_frame()
{
    if (!w3d_hist) { w3d_hist = (uint8_t *)calloc(W3D_ROWS, PAN_W); w3d_head = w3d_n = w3d_merged = 0; }
    if (!w3d_spr) w3d_spr = make_sprite(PAN_W, W3D_H, 8);     // retry if memory was short
    if (!w3d_spr || !w3d_hist) { pan_ready = false; return; }
    float px[PAN_W];
    float bottom = pan_take(px);

    // Merge w3d_decim spectra into one row (peak hold, so short signals aren't lost)
    for (int x = 0; x < PAN_W; x++) {
        float v = (px[x] - bottom) / PAN_RANGE;
        uint8_t lv = (uint8_t)(v < 0 ? 0 : v > 1 ? 255 : v * 255);
        if (w3d_merged == 0 || lv > w3d_merge[x]) w3d_merge[x] = lv;
    }
    if (++w3d_merged < w3d_decim) return;    // not a new row yet
    w3d_merged = 0;

    memcpy(w3d_hist + w3d_head * PAN_W, w3d_merge, PAN_W);   // newest row
    w3d_head = (w3d_head + 1) % W3D_ROWS;
    if (w3d_n < W3D_ROWS) w3d_n++;

    auto &c = *w3d_spr;
    c.fillSprite(TFT_BLACK);
    const int cx = PAN_W / 2, base_front = W3D_H - 5;
    const int horizon = (int)(W3D_AMP * W3D_BACK / W3D_FRONT) + 2;   // back-row peaks stay in view
    const float px_per_grid = (float)W3D_GRID_HZ / pan_hz_per_px();
    const int ngrid = (int)((PAN_W / 2) / px_per_grid);      // frequency lines each side of centre

    // Row geometry: scale p, baseline y, peak height
    auto geom = [&](int r, float &p, int &base, float &amp) {
        float t = (float)r / (W3D_ROWS - 1);                   // 0 front .. 1 back
        p = W3D_FRONT / (1 + t * (W3D_FRONT / W3D_BACK - 1));
        base = horizon + (int)((base_front - horizon) * (p - W3D_BACK) / (W3D_FRONT - W3D_BACK));
        amp = W3D_AMP * p / W3D_FRONT;
    };

    // Back to front: each row is drawn, then the grid between it and the next row forward,
    // so nearer peaks hide the grid and the rows behind them.
    for (int r = W3D_ROWS - 1; r >= 0; r--) {
        float p, amp;
        int base;
        geom(r, p, base, amp);
        int half = (int)(PAN_W / 2 * p);
        bool post = (r % W3D_GRID_ROWS == 0) || r == W3D_ROWS - 1;

        // side walls: posts at this depth
        if (post) {
            c.drawFastVLine(cx - half, base - (int)amp, (int)amp, W3D_GRID);
            c.drawFastVLine(cx + half, base - (int)amp, (int)amp, W3D_GRID);
            c.drawFastHLine(cx - half, base, 2 * half + 1, W3D_GRID);      // floor depth line
        }

        if (r < w3d_n) {                                        // data row
            const uint8_t *src = w3d_hist + ((w3d_head - 1 - r + 2 * W3D_ROWS) % W3D_ROWS) * PAN_W;
            float t = (float)r / (W3D_ROWS - 1);
            float bright = 0.35f + 0.65f * (1 - t);
            int prev_y = -1;
            for (int xs = cx - half; xs <= cx + half; xs++) {
                int sx = cx + (int)((xs - cx) / p);
                if (sx < 0) sx = 0;
                if (sx >= PAN_W) sx = PAN_W - 1;
                int lv = src[sx];
                int y = base - (int)(lv * amp / 255);
                if (base > y) c.drawFastVLine(xs, y, base - y, TFT_BLACK);    // hide rows behind
                uint16_t col = w3d_color(lv, bright);
                if (prev_y >= 0) c.drawLine(xs - 1, prev_y, xs, y, col);
                else             c.drawPixel(xs, y, col);
                prev_y = y;
            }
        }

        // grid from this row forward to the next one: floor frequency lines and wall top edges
        if (r > 0) {
            float p2, amp2;
            int base2;
            geom(r - 1, p2, base2, amp2);
            int half2 = (int)(PAN_W / 2 * p2);
            for (int k = -ngrid; k <= ngrid; k++) {
                int x1 = cx + (int)(k * px_per_grid * p), x2 = cx + (int)(k * px_per_grid * p2);
                c.drawLine(x1, base, x2, base2, k == 0 ? 0xB000 : W3D_GRID);   // centre line red
            }
            c.drawLine(cx - half, base, cx - half2, base2, W3D_GRID);          // floor edges
            c.drawLine(cx + half, base, cx + half2, base2, W3D_GRID);
            c.drawLine(cx - half, base - (int)amp, cx - half2, base2 - (int)amp2, W3D_GRID);  // wall tops
            c.drawLine(cx + half, base - (int)amp, cx + half2, base2 - (int)amp2, W3D_GRID);
        }
    }
    c.drawFastVLine(cx, base_front + 1, 4, TFT_RED);       // dial frequency marker
    c.pushSprite(0, W3D_Y);
}

static void w3d_btn();
static void w3d_draw()
{
    if (!w3d_hist) {
        w3d_hist = (uint8_t *)calloc(W3D_ROWS, PAN_W);
        w3d_head = w3d_n = w3d_merged = 0;
    }
    if (!w3d_spr) w3d_spr = make_sprite(PAN_W, W3D_H, 8);
    view_btn();
    pan_header();
    span_labels(SPAN_LBL_DX_3D, SPAN_LBL_DY_3D);
    w3d_edit = false;
    w3d_btn();
    pan_ready = false;
}

// Speed button: shows the flow speed ("MAX", "1/2" ... "1/8"); yellow outline while editing
static void w3d_btn()
{
    char s[12];
    if (w3d_decim == 1) snprintf(s, sizeof(s), "MAX");
    else                snprintf(s, sizeof(s), "1/%d", w3d_decim);
    draw_button(0, W3D_BTN_DY, W3D_BTN_W, W3D_BTN_H, s, w3d_edit ? TFT_YELLOW : TFT_LIGHTGREY);
    if (w3d_edit) {
        auto &d = M5.Display;
        int x = d.width() / 2 - W3D_BTN_W / 2, y = d.height() / 2 + W3D_BTN_DY - W3D_BTN_H / 2;
        d.drawRoundRect(x, y, W3D_BTN_W, W3D_BTN_H, 8, TFT_YELLOW);
    }
}
static bool w3d_btn_hit(int x, int y)
{
    return button_hit(x, y, 0, W3D_BTN_DY, W3D_BTN_W, W3D_BTN_H);
}

// Knob while editing: flow speed. Clockwise = faster (fewer spectra merged per row).
static void w3d_speed(int d)
{
    w3d_decim -= d;
    if (w3d_decim < 1) w3d_decim = 1;
    if (w3d_decim > W3D_DECIM_MAX) w3d_decim = W3D_DECIM_MAX;
    w3d_edit_t = ms();
    w3d_btn();
}

// Tap anywhere on the 3D area: tune using the front (newest) row's frequency scale
static void w3d_tap(int x, int y)
{
    if (freq == 0 || y < W3D_Y || y >= W3D_Y + W3D_H) return;
    float col = PAN_W / 2 + (x - PAN_W / 2) / W3D_FRONT;     // front row -> spectrum column
    if (col < 0 || col >= PAN_W) return;                       // outside the front row
    int64_t f = (int64_t)freq + (int64_t)lroundf((col - PAN_W / 2) * pan_hz_per_px());
    int64_t st = step;
    f = ((f + st / 2) / st) * st;
    if (f < 100000) return;
    freq = (uint32_t)f;
    send_freq();
    pan_header();
}

static void w3d_free()
{
    free_sprite(w3d_spr);
    if (w3d_hist) { free(w3d_hist); w3d_hist = nullptr; }
}

// Range label tapped: step +/-3 kHz between +/-3 and +/-12 kHz (saved)
static void draw_screen();
static void pan_span_adj(int d)
{
    int s = pan_span + d * PAN_SPAN_STEP;
    if (s < PAN_SPAN_STEP) s = PAN_SPAN_STEP;
    if (s > PAN_SPAN_STEP * PAN_SPAN_LEVELS) s = PAN_SPAN_STEP * PAN_SPAN_LEVELS;
    if (s == pan_span) return;
    pan_span = s;
    settings_save_u8("panspan", (uint8_t)(s / PAN_SPAN_STEP - 1));
    w3d_n = w3d_head = w3d_merged = 0;      // old waterfall rows were at the other scale
    pan_ready = false;
    draw_screen();
}

static void draw_screen()
{
    M5.Display.fillScreen(TFT_BLACK);
    switch (screen) {
        case SCR_VFO:
            vfo_status(); vfo_mode(); vfo_ab(); vfo_freq(); vfo_info(); vfo_rit();
            break;
        case SCR_PAN:
            if (pan_3d) w3d_draw();
            else        pan_draw();
            break;
        case SCR_CW:
            cw_draw();
            break;
        case SCR_SSB:
            ssb_draw();
            break;
        case SCR_AUDIO:
            au_draw();
            break;
        case SCR_INFO:
            info_draw();
            break;
    }
    draw_page_dots();
    draw_tx_ring();
}

static void goto_screen(int s)
{
    int prev = screen;
    splash_auto = false;
    screen = (s + NSCR) % NSCR;
    if (spec_screen(prev) && !spec_screen(screen)) pan_leave();
    if (!spec_screen(prev) && spec_screen(screen)) pan_enter();
    if (prev == SCR_PAN && screen != SCR_PAN) { free_sprite(pan_spr); w3d_free(); }
    rit_edit = false;
    if (screen == SCR_CW) {
        cw_poll_t = 0;                          // refresh values straight away
        if (fscan == FS_DONE && (!path_bw[0] || !path_ctr[0] || !filt_n))
            fscan = FS_START;                   // last scan came up short: try again
    }
    if (screen == SCR_AUDIO) au_poll_t = 0;
    if (screen == SCR_SSB) { ssb_poll_t = 0; ssb_poll_n = 0; }
    draw_screen();
}

// Swipe / long-press: next or previous screen, skipping the ones hidden in this mode
static void step_screen(int dir)
{
    int s = screen;
    for (int i = 0; i < NSCR; i++) {
        s = (s + dir + NSCR) % NSCR;
        if (screen_visible(s)) break;
    }
    goto_screen(s);
}

// After a mode change: leave a screen that is now hidden (CW <-> SSB swap places), and
// redraw the page dots when their number changes
static void check_screen_visibility()
{
    static int shown_mask = -1;
    int mask = 0;
    for (int i = 0; i < NSCR; i++) if (screen_visible(i)) mask |= 1 << i;
    if (mask == shown_mask) return;
    shown_mask = mask;
    if (!screen_visible(screen)) {
        if (screen == SCR_CW && screen_visible(SCR_SSB))      goto_screen(SCR_SSB);
        else if (screen == SCR_SSB && screen_visible(SCR_CW)) goto_screen(SCR_CW);
        else                                                  goto_screen(SCR_VFO);
    } else {
        draw_page_dots();
    }
}

// ---------------- actions ----------------
// Tune on the step grid: the first click from an off-grid frequency lands on the grid
static uint32_t step_freq(uint32_t f0, int delta)
{
    int64_t st = step;
    int64_t f = f0;
    int64_t base = (delta > 0) ? (f / st) * st : ((f + st - 1) / st) * st;
    f = base + (int64_t)delta * st;
    if (f < 100000)   f = 100000;
    if (f > 60000000) f = 60000000;
    return (uint32_t)f;
}

static void tune(int delta)
{
    if (delta == 0) return;
    if (tx_target()) {                              // split: tuning the TX frequency
        if (txfreq == 0) return;
        txfreq = step_freq(txfreq, delta);
        send_tx();
        vfo_freq();
        return;
    }
    if (freq == 0) return;
    int old_band = band_of(freq);
    freq = step_freq(freq, delta);
    send_freq();
    vfo_freq();
    if (band_of(freq) != old_band) vfo_info();
    if (split) vfo_status();
}

// Set the step; when it gets bigger (up to ROUND_MAX_STEP), round the frequency to it
static void set_step(uint32_t st)
{
    uint32_t old = step;
    step = st;
    if (st > old && st <= ROUND_MAX_STEP) {
        if (tx_target()) {
            if (txfreq != 0) {
                uint32_t f = ((txfreq + st / 2) / st) * st;
                if (f != txfreq) { txfreq = f; send_tx(); }
            }
        } else if (freq != 0) {
            uint32_t f = ((freq + st / 2) / st) * st;
            if (f != freq) { freq = f; send_freq(); }
        }
    }
    vfo_freq();        // also moves the underline
    vfo_info();
}

// Knob press: next preset above the current step, wrapping to the smallest
static void next_step()
{
    for (int i = 0; i < NSTEPS; i++)
        if (steps[i] > step) { set_step(steps[i]); return; }
    set_step(steps[0]);
}

// Tap on the frequency readout: the nearest digit becomes the step. Returns false if
// the tap wasn't on the readout.
static bool freq_tap(int x, int y)
{
    int cy = M5.Display.height() / 2;
    if (ndig == 0 || y < cy - 24 || y > cy + 26) return false;
    int best = -1, bd = 1 << 30;
    for (int i = 0; i < ndig; i++) {
        int dd = abs(x - (dig_x0[i] + dig_x1[i]) / 2);
        if (dd < bd) { bd = dd; best = i; }
    }
    if (best < 0 || bd > 30) return false;
    set_step(dig_val[best]);
    return true;
}

static void cycle_mode()
{
    const char *list = R().modes;
    int n = strlen(list);
    if (n < 2 || mode == 0) return;
    const char *p = strchr(list, mode);
    char next = p ? list[((p - list) + 1) % n] : list[0];
    char cmd[8];
    snprintf(cmd, sizeof(cmd), "MD%c;", next);
    cat_send(cmd);
    mode = next;
    last_tune = ms();
    vfo_mode();
}

// VFO button: A -> B -> SPLIT -> A   (QMX: FR0 / FR1 / FR2)
// 0 = VFO A, 1 = VFO B, 2 = split (RX A / TX B)   (QMX: FR0 / FR1 / FR2)
static void set_vfo_state(int next)
{
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "FR%d;", next);
    cat_send(cmd);
    vfo_rx = (next == 1) ? '1' : '0';
    split = (next == 2);
    txfreq = 0;
    tune_tx = split;                    // entering split: knob tunes TX
    last_tune = ms();
    if (split) {                        // fetch the TX frequency right away
        expect_fb = true;
        cat_send("FB;");
    }
    if (screen == SCR_VFO) { vfo_ab(); vfo_status(); vfo_freq(); }
}

static void cycle_vfo()
{
    int state = split ? 2 : (vfo_rx == '1' ? 1 : 0);
    set_vfo_state((state + 1) % 3);
}


// INFO-screen test transmission with the Dial's own tone (no PC / Wi-Fi involved)
static uint32_t test_start_t = 0;
static void test_stop()
{
    test_tone = false;
    cat_send("RX;");
    tx = false;
    tx_pwr = -1;
    draw_tx_ring();
}

// Carry out requests from the CAT server (runs in the main loop)
static void rig_service()
{
    rig_req_t q;
    while (rig_q && xQueueReceive(rig_q, &q, 0) == pdTRUE) {
        switch (q.type) {
            case RQ_FREQ:
                freq = q.val;
                send_freq();
                if (screen == SCR_VFO) { vfo_freq(); vfo_info(); }
                if (screen == SCR_SSB) ssb_freq();
                if (spec_screen(screen)) pan_header();
                break;
            case RQ_TXFREQ:
                txfreq = q.val;
                send_tx();
                if (screen == SCR_VFO) { vfo_status(); vfo_freq(); }
                if (screen == SCR_SSB) ssb_freq();
                break;
            case RQ_MODE: {
                char c[8];
                snprintf(c, sizeof(c), "MD%c;", (char)q.val);
                cat_send(c);
                mode = (char)q.val;
                last_tune = ms();
                if (screen == SCR_VFO) vfo_mode();
                if (screen == SCR_SSB) ssb_title();
                if (spec_screen(screen)) pan_header();
                break;
            }
            case RQ_PTT:
                cat_send(q.val ? "TX;" : "RX;");
                tx = q.val != 0;
                cat_ptt = tx;
                cat_ptt_t = ms();
                if (!tx) {
                    tx_pwr = -1;
                    tx_stop = "by PC";
                    tx_stop_t = ms();
                    if (screen == SCR_VFO) vfo_status();
                }
                draw_tx_ring();
                break;
            case RQ_SPLIT:
                if (q.val && !split)      set_vfo_state(2);
                else if (!q.val && split) set_vfo_state(0);
                break;
        }
        rig_done = q.seq;
    }
}

// Knob press in split: swap the knob between TX and RX
static void toggle_tune_target()
{
    tune_tx = !tune_tx;
    vfo_freq();
    vfo_status();
}

// ----- RIT -----
// Needs QMX System Config "CAT RU and RD" = Absolute, so RUnnn;/RDnnn; set the exact offset
static void send_rit_ofs()
{
    char c[24];
    if (rit_ofs >= 0) snprintf(c, sizeof(c), "RU%d;", rit_ofs);
    else              snprintf(c, sizeof(c), "RD%d;", -rit_ofs);
    cat_send(c);
    last_tune = ms();
}

static void rit_toggle()                 // tap: RIT on/off, offset kept
{
    rit_on = !rit_on;
    cat_send(rit_on ? "RT1;" : "RT0;");
    last_tune = ms();
    vfo_rit();
}

static void rit_edit_begin()             // long-press: knob adjusts the offset
{
    rit_edit = true;
    rit_edit_t = ms();
    if (!rit_on) {
        rit_on = true;
        send_rit_ofs();
        cat_send("RT1;");
    }
    vfo_rit();
}

static void rit_edit_end()
{
    rit_edit = false;
    vfo_rit();
}

static void rit_adjust(int delta)
{
    rit_ofs += delta * RIT_STEP;
    if (rit_ofs >  RIT_MAX) rit_ofs =  RIT_MAX;
    if (rit_ofs < -RIT_MAX) rit_ofs = -RIT_MAX;
    send_rit_ofs();
    rit_edit_t = ms();
    vfo_rit();
}

static void rit_zero()                   // long-press while editing
{
    rit_ofs = 0;
    send_rit_ofs();
    rit_edit_t = ms();
    vfo_rit();
}

// Band button: jump to the next band up (wrapping), restoring its last-used frequency
static void next_band()
{
    if (freq == 0) return;
    int b = band_of(freq);
    if (b < 0) {                                    // between bands: next band above us
        b = NBANDS - 1;
        for (int i = 0; i < NBANDS; i++)
            if (bands[i].lo > freq) { b = (i + NBANDS - 1) % NBANDS; break; }
    }
    int nb = b;
    do { nb = (nb + 1) % NBANDS; } while (!band_visible(nb) && nb != b);
    freq = band_last[nb];
    send_freq();
    if (split) {                        // keep TX on the same band: start it on the RX frequency
        txfreq = freq;
        send_tx();
        vfo_status();
    }
    vfo_freq();
    vfo_info();
}


// ---------------- CAT replies ----------------
static void handle_reply(const char *r)
{
    size_t n = strlen(r);

    if (strncmp(r, "PC", 2) == 0 && n >= 4) {               // output power, 0.1 W units
        int p = atoi(r + 2);
        if (tx && p != tx_pwr) {
            tx_pwr = p;
            if (screen == SCR_VFO) vfo_status();
        }
        return;
    }

    // Menu (MM) replies, and "?;" errors, belong to the outstanding MM request
    if (mm_state != MM_IDLE && (strncmp(r, "MM", 2) == 0 || strcmp(r, "?;") == 0)) {
        mm_reply(r);
        return;
    }
    if (strncmp(r, "AG", 2) == 0 && n >= 5) {          // e.g. "AG0091;" = 22.75 dB
        int v = atoi(r + 3);
        if (ms() - af_t > 800 && v != af_gain) {
            af_gain = v;
            if (screen == SCR_AUDIO) au_af();
        }
        return;
    }
    if (strncmp(r, "RG", 2) == 0 && n >= 4) {          // e.g. "RG063;" = 63 dB
        int v = atoi(r + 2);
        if (ms() - rf_t > 800 && v != rf_gain) {
            rf_gain = v;
            if (screen == SCR_AUDIO) au_rf();
        }
        return;
    }
    if (strncmp(r, "KS", 2) == 0 && n >= 4) {
        int w = atoi(r + 2);
        if (w > 0 && ms() - wpm_t > 800 && w != cw_wpm) {
            cw_wpm = w;
            if (screen == SCR_CW) cw_speed();
        }
        return;
    }
    uint32_t now = ms();
    bool hold = (now - last_tune) < 500;   // ignore stale echoes right after we changed something

    if (strncmp(r, "IF", 2) == 0 && n >= 34) {
        char fbuf[12];
        memcpy(fbuf, r + 2, 11);
        fbuf[11] = 0;
        uint32_t f = strtoul(fbuf, nullptr, 10);
        bool t  = (r[28] == '1');
        char m  = r[29];
        char v  = r[30];
        bool sp = (r[32] == '1');
        char rb[6];
        memcpy(rb, r + 18, 5);             // RIT offset, e.g. "+0120"
        rb[5] = 0;
        int  ro  = atoi(rb);
        bool ron = (r[23] == '1');

        if (!hold && !rit_edit && (ro != rit_ofs || ron != rit_on)) {
            rit_ofs = ro;
            rit_on = ron;
            if (screen == SCR_VFO) vfo_rit();
        }

        // While the CAT client has keyed the radio, ignore RX reports: in DIGI the QMX is only
        // "armed" until it hears the tone, and dropping PTT here made WSJT-X abort.
        qmx_tx = t;
        if (cat_ptt && !t) t = true;
        if (t != tx) {
            tx = t;
            draw_tx_ring();
            if (!tx) {
                if (cat_ptt) { tx_stop = "by radio"; tx_stop_t = now; }   // QMX ended it
                tx_pwr = -1;
                if (screen == SCR_VFO) vfo_status();
            }
        }
        if (!hold) {
            if (f != freq) {
                int old_band = band_of(freq);
                freq = f;
                int b = band_of(freq);
                if (b >= 0) band_last[b] = freq;
                if (spec_screen(screen)) pan_header();
                if (screen == SCR_SSB) ssb_freq();
                if (screen == SCR_VFO) {
                    if (tx_target()) vfo_status(); else vfo_freq();   // RX is on the small line
                    if (b != old_band) vfo_info();
                }
            }
            if (m != mode) {
                mode = m;
                if (spec_screen(screen)) pan_header();
                if (screen == SCR_VFO) vfo_mode();
                if (screen == SCR_SSB) ssb_title();
            }
            if (v != vfo_rx || sp != split) {
                bool entering = sp && !split;
                vfo_rx = v; split = sp;
                if (entering) tune_tx = true;           // split set on the radio itself
                if (!split) { txfreq = 0; tune_tx = false; }
                if (screen == SCR_VFO) { vfo_ab(); vfo_status(); vfo_freq(); }
                if (screen == SCR_SSB) ssb_freq();
            }
        }
    } else if ((strncmp(r, "FB", 2) == 0 || (expect_fb && strncmp(r, "FA", 2) == 0)) && n >= 14) {
        // VFO B reply (the manual shows FB; answering with an "FA" prefix, so accept both)
        expect_fb = false;
        uint32_t f = strtoul(r + 2, nullptr, 10);
        bool stale = hold && tx_target() && txfreq != 0;   // we just tuned TX ourselves
        if (split && !stale && f != txfreq) {
            txfreq = f;
            if (screen == SCR_VFO) { if (tune_tx) vfo_freq(); else vfo_status(); }
            if (screen == SCR_SSB) ssb_freq();
        }
    }
}

// ---------------- main ----------------
extern "C" void app_main(void)
{
    auto cfg = M5.config();
    M5.begin(cfg);

    settings_load();
    tx_regen = tx_regen_saved;
    pan_span = (pan_span_saved + 1) * PAN_SPAN_STEP;
    for (int i = 0; i < NBANDS; i++) band_last[i] = bands[i].def;

    rxq = xQueueCreate(8, sizeof(reply_t));
    encoder_init();
    usb_init();
    pan_audio_init();
    wifi_init();

    int last_det = detents();
    uint32_t last_poll = 0;
    bool shown_conn = false;
    uint16_t shown_vid = 0;

    draw_screen();

    while (true) {
        M5.update();
        uint32_t now = ms();

        // Connection state changed -> refresh status lines
        if (connected != shown_conn || seen_vid != shown_vid) {
            shown_conn = connected;
            shown_vid = seen_vid;
            if (connected) {
                cat_send("IF;"); cat_send("KS;"); conn_t = now;
                cat_send(spec_screen(screen) ? "Q91;" : "Q90;");   // IQ mode matches the screen
            }
            if (screen == SCR_VFO)   vfo_status();
            if (screen == SCR_INFO) info_status();
        }

        // ---- input ----
        int d = detents() - last_det;
        last_det += d;

        auto t = M5.Touch.getDetail();
        bool tap = false, longtap = false;
        if (t.wasFlicked()) {
            int dx = t.distanceX();
            if (dx < -30)      step_screen(+1);
            else if (dx > 30)  step_screen(-1);
        } else if (t.wasHold()) {
            longtap = true;
        } else if (t.wasClicked()) {
            tap = true;
        }

        bool click = M5.BtnA.wasClicked();
        if (M5.BtnA.wasHold()) step_screen(+1);

        switch (screen) {
            case SCR_VFO:
                if (rit_edit && now - rit_edit_t > 5000) rit_edit_end();   // idle timeout

                if (d) {
                    if (rit_edit) rit_adjust(d);
                    else          tune(d);
                }
                if (click) {
                    if (rit_edit)   rit_edit_end();          // done editing RIT
                    else if (split) toggle_tune_target();    // split: swap knob between TX and RX
                    else            next_step();             // otherwise: next step preset
                }
                if (longtap && rit_tap(t.x, t.y)) {
                    if (rit_edit) rit_zero();                // long-press again: zero the offset
                    else          rit_edit_begin();
                }
                if (tap) {
                    if (rit_tap(t.x, t.y)) {
                        if (rit_edit) rit_edit_end();
                        else          rit_toggle();
                    }
                    else if (band_tap(t.x, t.y))  next_band();
                    else if (mode_tap(t.x, t.y))  cycle_mode();
                    else if (vfo_tap(t.x, t.y))   cycle_vfo();
                    else                          freq_tap(t.x, t.y);   // digit = step; elsewhere ignored
                }
                break;
            case SCR_PAN:
                if (tap) {                             // range labels: narrower / wider
                    int sd = span_label_hit(t.x, t.y);
                    if (sd) { pan_span_adj(sd); break; }
                }
                if (tap && view_btn_hit(t.x, t.y)) {   // toggle spectrum <-> 3D waterfall
                    pan_3d = !pan_3d;                  // both buffers stay until leaving the screen
                    w3d_edit = false;
                    draw_screen();
                    break;
                }
                {
                    static bool shown_audio = true;
                    if (pan_audio_ok != shown_audio) { shown_audio = pan_audio_ok; view_btn(); }
                }
                if (!pan_3d) {
                    if (d)     pan_tune(d);            // knob = tune (current step)
                    if (tap)   pan_tap(t.x, t.y);      // tap spectrum = tune there
                    if (pan_ready) pan_draw_spectrum();
                } else {
                    if (d) {
                        if (w3d_edit) w3d_speed(d);    // speed button active: knob = speed
                        else          pan_tune(d);     // otherwise: knob = tune
                    }
                    if (w3d_edit && now - w3d_edit_t > 2000) { w3d_edit = false; w3d_btn(); }
                    if (tap) {
                        if (w3d_btn_hit(t.x, t.y)) {   // speed button: start / stop editing
                            w3d_edit = !w3d_edit;
                            w3d_edit_t = now;
                            w3d_btn();
                        } else {
                            w3d_tap(t.x, t.y);         // tap waterfall = tune there
                        }
                    }
                    if (pan_ready) w3d_frame();
                }
                break;
            case SCR_CW:
                if (d)   cw_speed_adj(d);              // knob = keyer speed
                if (tap) cw_tap(t.x, t.y);
                break;
            case SCR_SSB:
                if (d)   ssb_tune(d);                  // knob = tune
                if (tap) ssb_tap(t.x, t.y);
                break;
            case SCR_AUDIO:
                if (d)   af_adj(d);                    // knob = volume
                if (tap) au_tap(t.x, t.y);
                break;
            case SCR_INFO:
                if (longtap) setup_req = true;         // long touch: Wi-Fi setup (access point)
                if (tap && info_btn_hit(t.x, t.y)) {   // PASS <-> BOOST (saved)
                    tx_regen = !tx_regen;
                    settings_save_u8("txboost", tx_regen ? 1 : 0);
                    info_btn();
                    info_txaudio();
                }
                if (click && connected) {              // knob press: 10 s test transmission
                    if (!test_tone) {
                        test_tone = true;
                        test_start_t = now;
                        cat_send("TX;");
                        tx = true;
                        draw_tx_ring();
                    } else {
                        test_stop();
                    }
                    info_txaudio();
                }
                break;
        }

        cw_service(now);
        rig_service();
        check_screen_visibility();
        if (test_tone && (int32_t)(now - test_start_t) > 10000) { test_stop(); if (screen == SCR_INFO) info_txaudio(); }
        tx_digi = (mode == '6' || mode == '9');

        // Safety: transmitting for the PC but its audio has stopped arriving -> receive
        // (signed differences: these times are written by other tasks and may be newer than 'now')
        if (cat_ptt && tx && (int32_t)(now - cat_ptt_t) > 1500 &&
            (int32_t)(now - vban_rx_last_t) > 1000) {
            cat_send("RX;");
            tx = false;
            cat_ptt = false;
            tx_pwr = -1;
            tx_stop = "- no audio";
            tx_stop_t = now;
            draw_tx_ring();
            if (screen == SCR_VFO) vfo_status();
        }
        if (!tx) cat_ptt = false;

        {   // refresh the Wi-Fi line on the INFO screen when its state changes
            static int shown_w = -1;
            static bool shown_c = false, shown_a = false;
            static uint32_t shown_tx_t = 0;
            bool aud = rig_client && (int32_t)(now - vban_last_t) < 1000;
            if (wifi_state != shown_w || rig_client != shown_c || aud != shown_a) {
                shown_w = wifi_state;
                shown_c = rig_client;
                shown_a = aud;
                if (screen == SCR_INFO) info_wifi();
            }
            if (screen == SCR_INFO && now - shown_tx_t > 500) {      // TX audio line, twice a second
                shown_tx_t = now;
                info_txaudio();
            }
        }

        // Splash: once the radio is identified, show it for 3 s, then go to the VFO screen
        if (splash_auto && screen == SCR_INFO && connected && bscan_state == 2) {
            if (!splash_ready_t) { splash_ready_t = now; info_status(); }
            else if (now - splash_ready_t >= 3000) goto_screen(SCR_VFO);
        }

        // ---- poll the radio ----
        if (connected && now - last_poll > 300 && now - last_tune > 500) {
            cat_send("IF;");
            if (split) {                       // also fetch the TX (VFO B) frequency
                expect_fb = true;
                cat_send("FB;");
            }
            if (tx) cat_send("PC;");           // output power while transmitting
            last_poll = now;
        }

        reply_t r;
        while (xQueueReceive(rxq, &r, 0) == pdTRUE) handle_reply(r.s);

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}