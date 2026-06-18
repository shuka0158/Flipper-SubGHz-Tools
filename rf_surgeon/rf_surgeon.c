/**
 * rf_surgeon.c — SubGHz Raw Signal Capture / Edit / Replay for Flipper Zero
 *
 * Capture → Edit pulses (µs precision) → Replay.
 * Save/load .sub files, configurable repeat count.
 *
 * Build:  ufbt build  (inside rf_surgeon/)
 * Install: copy .fap to SD:/apps/Sub-GHz/
 */

#include <furi.h>
#include <furi_hal.h>
#include <gui/gui.h>
#include <gui/view.h>
#include <gui/view_dispatcher.h>
#include <gui/scene_manager.h>
#include <gui/modules/submenu.h>
#include <gui/modules/popup.h>
#include <gui/modules/number_input.h>
#include <notification/notification.h>
#include <notification/notification_messages.h>
#include <lib/subghz/devices/devices.h>
#include <lib/subghz/devices/cc1101_int/cc1101_int_interconnect.h>
#include <storage/storage.h>
#include <flipper_format/flipper_format.h>

#define TAG "RFSurgeon"

/* ── Capture buffer ─────────────────────────────────────────────────────── */

#define CAP_MAX_PULSES  2048u
#define NOISE_FLOOR_US  100u
#define SILENCE_US      80000u
#define MIN_REAL_PULSES 10u
#define CAP_WARMUP_MS   80u

typedef struct {
    uint32_t         buf[CAP_MAX_PULSES];
    volatile uint16_t count;
    volatile bool    active;
    volatile bool    done;
} RawBuf;

/* ── Save dir ───────────────────────────────────────────────────────────── */

#define SAVE_DIR   "/ext/subghz/rf_surgeon"
#define SAVE_EXT   ".sub"

/* ── Scenes / views ─────────────────────────────────────────────────────── */

typedef enum {
    SceneMain    = 0,
    SceneFreqSel,
    SceneCapture,
    SceneEdit,
    SceneTx,
    SceneRepeat,
    SceneLoadList,
    SceneCount,
} SurgeonScene;

typedef enum {
    ViewMain    = 0,
    ViewFreqSel,
    ViewCapture,
    ViewEdit,
    ViewTx,
    ViewRepeat,
    ViewLoadList,
} SurgeonView;

typedef enum {
    EvtTick          = 0,
    EvtBack          = 1,
    EvtCaptureStop   = 2,
    EvtTxDone        = 3,
    EvtFreqSel       = 100,
    EvtMainSel       = 200,
    EvtRepeatSet     = 300,
    EvtLoadSel       = 400,
} SurgeonEvt;

/* Main menu items */
typedef enum {
    MainCapture = 0,
    MainEdit,
    MainTx,
    MainSave,
    MainLoad,
    MainSetRepeat,
    MainCount,
} MainItem;

/* ── App state ──────────────────────────────────────────────────────────── */

typedef struct {
    Gui*                 gui;
    ViewDispatcher*      vd;
    SceneManager*        sm;
    Submenu*             menu;
    Submenu*             freq_menu;
    Submenu*             load_menu;
    View*                cap_view;
    View*                edit_view;
    View*                tx_view;
    NumberInput*         num_input;
    NotificationApp*     notif;
    FuriTimer*           cap_timer;
    FuriTimer*           tx_timer;
    const SubGhzDevice*  radio;
    Storage*             storage;

    uint32_t  freq_hz;
    RawBuf    raw;
    bool      rx_running;
    bool      hw_on;
    uint8_t   tx_repeat;
    uint8_t   tx_repeat_done;
    uint32_t  tx_gap_ms;

    /* saved file list for load scene */
    FuriString* file_list[32];
    uint8_t     file_count;
} SurgeonApp;

/* ── Frequencies ────────────────────────────────────────────────────────── */

static const struct { const char* label; uint32_t hz; } FREQS[] = {
    {"303.00 MHz", 303000000UL},
    {"315.00 MHz", 315000000UL},
    {"418.00 MHz", 418000000UL},
    {"433.92 MHz", 433920000UL},
    {"868.35 MHz", 868350000UL},
    {"915.00 MHz", 915000000UL},
};
#define FREQ_COUNT (sizeof(FREQS)/sizeof(FREQS[0]))

/* ── Notifications ──────────────────────────────────────────────────────── */

static const NotificationMessage _s_on  = {.type=NotificationMessageTypeSoundOn, .data.sound={.frequency=880.0f,.volume=0.6f}};
static const NotificationMessage _s_w   = {.type=NotificationMessageTypeDelay,   .data.delay.length=60};
static const NotificationMessage _s_off = {.type=NotificationMessageTypeSoundOff};
static const NotificationSequence SND_DONE = {&_s_on, &_s_w, &_s_off, NULL};

static const NotificationMessage _b_on  = {.type=NotificationMessageTypeSoundOn, .data.sound={.frequency=1400.0f,.volume=0.4f}};
static const NotificationMessage _b_w   = {.type=NotificationMessageTypeDelay,   .data.delay.length=30};
static const NotificationMessage _b_off = {.type=NotificationMessageTypeSoundOff};
static const NotificationSequence SND_BEEP = {&_b_on, &_b_w, &_b_off, NULL};

/* ── ISR: RX capture ────────────────────────────────────────────────────── */

static void capture_isr(bool level, uint32_t dur, void* ctx) {
    SurgeonApp* app = ctx;
    RawBuf* rb = &app->raw;
    if(!rb->active || rb->done) return;

    uint16_t idx = rb->count;
    if(idx == 0 && !level) return;
    if(dur < NOISE_FLOOR_US) return;

    if(!level && dur >= SILENCE_US) {
        if(idx >= MIN_REAL_PULSES) rb->done = true;
        return;
    }

    if(idx >= CAP_MAX_PULSES) { rb->done = true; return; }
    rb->buf[idx] = dur;
    rb->count = idx + 1;
}

/* ── ISR: TX ────────────────────────────────────────────────────────────── */

typedef struct {
    SurgeonApp* app;
    uint16_t    idx;
} TxCtx;

static TxCtx g_tx_ctx;

static LevelDuration tx_isr(void* ctx) {
    TxCtx* tc = ctx;
    RawBuf* rb = &tc->app->raw;
    if(tc->idx >= rb->count) return level_duration_reset();
    uint32_t dur = rb->buf[tc->idx];
    bool level = (tc->idx % 2 == 0);
    tc->idx++;
    return level_duration_make(level, dur);
}

/* ── Hardware helpers ───────────────────────────────────────────────────── */

static void hw_start_rx(SurgeonApp* app) {
    subghz_devices_reset(app->radio);
    subghz_devices_load_preset(app->radio, FuriHalSubGhzPresetOok650Async, NULL);
    subghz_devices_set_frequency(app->radio, app->freq_hz);
    furi_delay_ms(CAP_WARMUP_MS);
    subghz_devices_set_rx(app->radio);
    app->hw_on = true;
}

static void hw_start_tx(SurgeonApp* app) {
    subghz_devices_reset(app->radio);
    subghz_devices_load_preset(app->radio, FuriHalSubGhzPresetOok650Async, NULL);
    subghz_devices_set_frequency(app->radio, app->freq_hz);
    app->hw_on = true;
}

static void hw_stop(SurgeonApp* app) {
    if(!app->hw_on) return;
    subghz_devices_idle(app->radio);
    subghz_devices_sleep(app->radio);
    app->hw_on = false;
}

static void capture_stop(SurgeonApp* app) {
    if(app->rx_running) {
        subghz_devices_stop_async_rx(app->radio);
        app->rx_running = false;
    }
    hw_stop(app);
}

/* ── Save / load ────────────────────────────────────────────────────────── */

static bool save_sub(SurgeonApp* app, const char* path) {
    FlipperFormat* ff = flipper_format_file_alloc(app->storage);
    bool ok = false;
    do {
        if(!flipper_format_file_open_always(ff, path)) break;
        if(!flipper_format_write_header_cstr(ff, "Flipper SubGhz RAW File", 1)) break;
        if(!flipper_format_write_string_cstr(ff, "Protocol", "RAW")) break;
        char freq_str[24];
        snprintf(freq_str, sizeof(freq_str), "%lu", (unsigned long)app->freq_hz);
        if(!flipper_format_write_string_cstr(ff, "Frequency", freq_str)) break;
        if(!flipper_format_write_string_cstr(ff, "Preset", "FuriHalSubGhzPresetOok650Async")) break;

        int32_t* signed_buf = malloc(app->raw.count * sizeof(int32_t));
        if(!signed_buf) break;
        for(uint16_t i = 0; i < app->raw.count; i++)
            signed_buf[i] = (i % 2 == 0) ? (int32_t)app->raw.buf[i] : -(int32_t)app->raw.buf[i];
        bool wrote = flipper_format_write_int32(ff, "RAW_Data", signed_buf, app->raw.count);
        free(signed_buf);
        if(!wrote) break;
        ok = true;
    } while(0);
    flipper_format_free(ff);
    return ok;
}

static bool load_sub(SurgeonApp* app, const char* path) {
    FlipperFormat* ff = flipper_format_file_alloc(app->storage);
    bool ok = false;
    do {
        if(!flipper_format_file_open_existing(ff, path)) break;
        FuriString* hdr = furi_string_alloc();
        uint32_t version;
        if(!flipper_format_read_header(ff, hdr, &version)) { furi_string_free(hdr); break; }
        furi_string_free(hdr);

        uint32_t count = 0;
        if(!flipper_format_get_value_count(ff, "RAW_Data", &count)) break;
        if(count == 0 || count > CAP_MAX_PULSES) break;

        int32_t* signed_buf = malloc(count * sizeof(int32_t));
        if(!signed_buf) break;
        if(!flipper_format_read_int32(ff, "RAW_Data", signed_buf, count)) {
            free(signed_buf);
            break;
        }

        app->raw.count = (uint16_t)count;
        for(uint32_t i = 0; i < count; i++)
            app->raw.buf[i] = (uint32_t)(signed_buf[i] < 0 ? -signed_buf[i] : signed_buf[i]);
        free(signed_buf);

        FuriString* freq_str = furi_string_alloc();
        if(flipper_format_read_string(ff, "Frequency", freq_str)) {
            long f = strtol(furi_string_get_cstr(freq_str), NULL, 10);
            if(f > 0) app->freq_hz = (uint32_t)f;
        }
        furi_string_free(freq_str);
        ok = true;
    } while(0);
    flipper_format_free(ff);
    return ok;
}

static void build_auto_save_path(char* out, size_t out_len, uint16_t n) {
    snprintf(out, out_len, SAVE_DIR "/capture_%03u" SAVE_EXT, n);
}

static uint16_t next_save_index(SurgeonApp* app) {
    for(uint16_t n = 1; n < 1000; n++) {
        char path[80];
        build_auto_save_path(path, sizeof(path), n);
        if(!storage_common_stat(app->storage, path, NULL)) return n;
    }
    return 999;
}

static void refresh_file_list(SurgeonApp* app) {
    for(uint8_t i = 0; i < app->file_count; i++) furi_string_free(app->file_list[i]);
    app->file_count = 0;

    File* dir = storage_file_alloc(app->storage);
    if(!storage_dir_open(dir, SAVE_DIR)) { storage_file_free(dir); return; }

    FileInfo info;
    char name[64];
    while(app->file_count < 32 && storage_dir_read(dir, &info, name, sizeof(name))) {
        if(!file_info_is_dir(&info)) {
            size_t nl = strlen(name);
            if(nl > 4 && strcmp(name + nl - 4, SAVE_EXT) == 0)
                app->file_list[app->file_count++] = furi_string_alloc_set_str(name);
        }
    }
    storage_dir_close(dir);
    storage_file_free(dir);
}

/* ── Capture view ───────────────────────────────────────────────────────── */

typedef struct { uint16_t count; bool active; bool done; bool stopped; } CapModel;

static void cap_draw_cb(Canvas* canvas, void* mdl) {
    CapModel* m = mdl;
    canvas_clear(canvas);
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str_aligned(canvas, 64, 2, AlignCenter, AlignTop, "RF SURGEON");
    canvas_set_font(canvas, FontSecondary);
    if(m->stopped) {
        char buf[32];
        snprintf(buf, sizeof(buf), "Captured: %u pulses", m->count);
        canvas_draw_str_aligned(canvas, 64, 22, AlignCenter, AlignTop, buf);
        canvas_draw_str_aligned(canvas, 64, 36, AlignCenter, AlignTop,
            m->count >= MIN_REAL_PULSES ? "[OK]:confirm  [BACK]:retry" : "Too few pulses! [BACK]");
    } else if(m->active) {
        char buf[32];
        snprintf(buf, sizeof(buf), "Listening... %u", m->count);
        canvas_draw_str_aligned(canvas, 64, 22, AlignCenter, AlignTop, buf);
        canvas_draw_str_aligned(canvas, 64, 36, AlignCenter, AlignTop, "[OK] stop  [BACK] cancel");
    } else {
        canvas_draw_str_aligned(canvas, 64, 22, AlignCenter, AlignTop, "Initialising...");
    }
}

static bool cap_input_cb(InputEvent* ev, void* ctx) {
    SurgeonApp* app = ctx;
    if(ev->type != InputTypeShort) return false;
    if(ev->key == InputKeyOk)   { view_dispatcher_send_custom_event(app->vd, EvtCaptureStop); return true; }
    if(ev->key == InputKeyBack) { view_dispatcher_send_custom_event(app->vd, EvtBack);         return true; }
    return false;
}

/* ── Edit view ──────────────────────────────────────────────────────────── */

#define EDIT_ROWS 6

typedef struct {
    uint32_t buf[CAP_MAX_PULSES];
    uint16_t count;
    uint16_t top;
    uint16_t cursor;
} EditModel;

static void edit_draw_cb(Canvas* canvas, void* mdl) {
    EditModel* m = mdl;
    canvas_clear(canvas);
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str_aligned(canvas, 64, 0, AlignCenter, AlignTop, "EDIT PULSES");
    canvas_set_font(canvas, FontSecondary);

    if(m->count == 0) {
        canvas_draw_str_aligned(canvas, 64, 28, AlignCenter, AlignTop, "No capture data");
        return;
    }

    for(uint8_t row = 0; row < EDIT_ROWS; row++) {
        uint16_t idx = m->top + row;
        if(idx >= m->count) break;
        uint8_t y = 11 + row * 9;
        bool sel = (idx == m->cursor);
        if(sel) {
            canvas_draw_box(canvas, 0, y - 1, 128, 9);
            canvas_set_color(canvas, ColorWhite);
        }
        char line[40];
        snprintf(line, sizeof(line), "#%u %s %luus",
            idx, (idx % 2 == 0) ? "HI" : "LO", (unsigned long)m->buf[idx]);
        canvas_draw_str(canvas, 2, y + 7, line);
        if(sel) canvas_set_color(canvas, ColorBlack);
    }
    canvas_draw_str_aligned(canvas, 64, 63, AlignCenter, AlignTop,
        "L/R:±50  hold:±500  LP:del  BACK:done");
}

static bool edit_input_cb(InputEvent* ev, void* ctx) {
    SurgeonApp* app = ctx;
    if(ev->key == InputKeyBack && ev->type == InputTypeShort) {
        view_dispatcher_send_custom_event(app->vd, EvtBack);
        return true;
    }

    /* Long-press OK → delete pulse at cursor */
    if(ev->key == InputKeyOk && ev->type == InputTypeLong) {
        with_view_model(app->edit_view, EditModel* m, {
            if(m->count > 2) {
                uint16_t idx = m->cursor;
                for(uint16_t i = idx; i < m->count - 1; i++) m->buf[i] = m->buf[i + 1];
                m->count--;
                if(m->cursor >= m->count) m->cursor = m->count - 1;
                app->raw.count = m->count;
                for(uint16_t i = 0; i < m->count; i++) app->raw.buf[i] = m->buf[i];
            }
        }, true);
        notification_message(app->notif, &SND_BEEP);
        return true;
    }

    if(ev->type != InputTypeShort && ev->type != InputTypeRepeat) return false;

    if(ev->key == InputKeyUp) {
        with_view_model(app->edit_view, EditModel* m, {
            if(m->cursor > 0) { m->cursor--; if(m->cursor < m->top) m->top = m->cursor; }
        }, true);
    } else if(ev->key == InputKeyDown) {
        with_view_model(app->edit_view, EditModel* m, {
            if(m->cursor + 1 < m->count) {
                m->cursor++;
                if(m->cursor >= m->top + EDIT_ROWS) m->top = m->cursor - EDIT_ROWS + 1;
            }
        }, true);
    } else if(ev->key == InputKeyLeft || ev->key == InputKeyRight) {
        bool right = (ev->key == InputKeyRight);
        bool hold  = (ev->type == InputTypeRepeat);
        int32_t delta = hold ? 500 : 50;
        if(!right) delta = -delta;
        with_view_model(app->edit_view, EditModel* m, {
            int32_t v = (int32_t)m->buf[m->cursor] + delta;
            if(v < 50) v = 50;
            if(v > 999999) v = 999999;
            m->buf[m->cursor] = (uint32_t)v;
            app->raw.buf[m->cursor] = (uint32_t)v;
        }, true);
    }
    return true;
}

/* ── TX view ────────────────────────────────────────────────────────────── */

typedef struct { uint32_t total_us; uint8_t repeat; uint8_t repeat_total; bool done; } TxModel;

static void tx_draw_cb(Canvas* canvas, void* mdl) {
    TxModel* m = mdl;
    canvas_clear(canvas);
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str_aligned(canvas, 64, 2, AlignCenter, AlignTop, "TRANSMITTING");
    canvas_set_font(canvas, FontSecondary);

    char buf[40];
    snprintf(buf, sizeof(buf), "Pass %u / %u", m->repeat, m->repeat_total);
    canvas_draw_str_aligned(canvas, 64, 16, AlignCenter, AlignTop, buf);

    if(m->done) {
        canvas_draw_str_aligned(canvas, 64, 36, AlignCenter, AlignTop, "Done!");
        canvas_draw_str_aligned(canvas, 64, 48, AlignCenter, AlignTop, "[OK/BACK] return");
    } else {
        canvas_draw_str_aligned(canvas, 64, 36, AlignCenter, AlignTop, "Sending...");
    }
}

static bool tx_input_cb(InputEvent* ev, void* ctx) {
    SurgeonApp* app = ctx;
    if(ev->type != InputTypeShort) return false;
    if(ev->key == InputKeyOk || ev->key == InputKeyBack) {
        view_dispatcher_send_custom_event(app->vd, EvtBack);
        return true;
    }
    return false;
}

/* ── TX timer callback ──────────────────────────────────────────────────── */

static uint32_t calc_total_us(SurgeonApp* app) {
    uint32_t total = 0;
    for(uint16_t i = 0; i < app->raw.count; i++) total += app->raw.buf[i];
    return total;
}

static void tx_timer_cb(void* ctx);

static void start_tx_pass(SurgeonApp* app) {
    g_tx_ctx.app = app;
    g_tx_ctx.idx = 0;
    app->tx_repeat_done++;

    with_view_model(app->tx_view, TxModel* m, {
        m->repeat = app->tx_repeat_done;
    }, true);

    hw_start_tx(app);
    subghz_devices_start_async_tx(app->radio, tx_isr, &g_tx_ctx);

    uint32_t timeout_ms = (calc_total_us(app) / 1000) + 500;
    furi_timer_start(app->tx_timer, timeout_ms);
}

static void tx_timer_cb(void* ctx) {
    SurgeonApp* app = ctx;
    if(subghz_devices_is_async_complete_tx(app->radio))
        subghz_devices_stop_async_tx(app->radio);
    hw_stop(app);

    if(app->tx_repeat_done < app->tx_repeat) {
        furi_delay_ms(app->tx_gap_ms);
        start_tx_pass(app);
    } else {
        with_view_model(app->tx_view, TxModel* m, { m->done = true; }, true);
        notification_message(app->notif, &SND_DONE);
    }
}

/* ── Cap polling timer ──────────────────────────────────────────────────── */

static void cap_poll_cb(void* ctx) {
    SurgeonApp* app = ctx;
    if(app->raw.done) {
        view_dispatcher_send_custom_event(app->vd, EvtCaptureStop);
    } else {
        with_view_model(app->cap_view, CapModel* m, {
            m->count  = app->raw.count;
            m->active = app->raw.active;
        }, true);
    }
}

/* ── Scene: Main ────────────────────────────────────────────────────────── */

static void main_item_cb(void* ctx, uint32_t idx) {
    view_dispatcher_send_custom_event(((SurgeonApp*)ctx)->vd, EvtMainSel + idx);
}

static void scene_main_on_enter(void* ctx) {
    SurgeonApp* app = ctx;
    submenu_reset(app->menu);
    submenu_set_header(app->menu, "RF Surgeon");
    submenu_add_item(app->menu, "Capture",    MainCapture,    main_item_cb, app);
    submenu_add_item(app->menu, "Edit",       MainEdit,       main_item_cb, app);
    submenu_add_item(app->menu, "Transmit",   MainTx,         main_item_cb, app);
    submenu_add_item(app->menu, "Save .sub",  MainSave,       main_item_cb, app);
    submenu_add_item(app->menu, "Load .sub",  MainLoad,       main_item_cb, app);
    char lbl[32];
    snprintf(lbl, sizeof(lbl), "Repeat: %u  Gap: %lums", app->tx_repeat, (unsigned long)app->tx_gap_ms);
    submenu_add_item(app->menu, lbl, MainSetRepeat, main_item_cb, app);
    view_dispatcher_switch_to_view(app->vd, ViewMain);
}

static bool scene_main_on_event(void* ctx, SceneManagerEvent ev) {
    SurgeonApp* app = ctx;
    if(ev.type != SceneManagerEventTypeCustom) return false;
    uint32_t item = ev.event - EvtMainSel;
    if(item >= (uint32_t)MainCount) return false;
    switch((MainItem)item) {
    case MainCapture:   scene_manager_next_scene(app->sm, SceneFreqSel);  return true;
    case MainEdit:      scene_manager_next_scene(app->sm, SceneEdit);     return true;
    case MainTx:        scene_manager_next_scene(app->sm, SceneTx);       return true;
    case MainSave: {
        storage_common_mkdir(app->storage, SAVE_DIR);
        uint16_t n = next_save_index(app);
        char path[80];
        build_auto_save_path(path, sizeof(path), n);
        bool ok = save_sub(app, path);
        notification_message(app->notif, ok ? &SND_DONE : &SND_BEEP);
        return true;
    }
    case MainLoad:
        refresh_file_list(app);
        scene_manager_next_scene(app->sm, SceneLoadList);
        return true;
    case MainSetRepeat: scene_manager_next_scene(app->sm, SceneRepeat);   return true;
    default: break;
    }
    return false;
}

static void scene_main_on_exit(void* ctx) {
    submenu_reset(((SurgeonApp*)ctx)->menu);
}

/* ── Scene: FreqSel ─────────────────────────────────────────────────────── */

static void freq_item_cb(void* ctx, uint32_t idx) {
    view_dispatcher_send_custom_event(((SurgeonApp*)ctx)->vd, EvtFreqSel + idx);
}

static void scene_freq_on_enter(void* ctx) {
    SurgeonApp* app = ctx;
    submenu_reset(app->freq_menu);
    submenu_set_header(app->freq_menu, "Select Frequency");
    for(size_t i = 0; i < FREQ_COUNT; i++)
        submenu_add_item(app->freq_menu, FREQS[i].label, (uint32_t)i, freq_item_cb, app);
    view_dispatcher_switch_to_view(app->vd, ViewFreqSel);
}

static bool scene_freq_on_event(void* ctx, SceneManagerEvent ev) {
    SurgeonApp* app = ctx;
    if(ev.type != SceneManagerEventTypeCustom) return false;
    if(ev.event < EvtFreqSel || ev.event >= EvtFreqSel + FREQ_COUNT) return false;
    app->freq_hz = FREQS[ev.event - EvtFreqSel].hz;
    scene_manager_next_scene(app->sm, SceneCapture);
    return true;
}

static void scene_freq_on_exit(void* ctx) {
    submenu_reset(((SurgeonApp*)ctx)->freq_menu);
}

/* ── Scene: Capture ─────────────────────────────────────────────────────── */

static void scene_capture_on_enter(void* ctx) {
    SurgeonApp* app = ctx;
    app->raw.count  = 0;
    app->raw.active = false;
    app->raw.done   = false;

    with_view_model(app->cap_view, CapModel* m, {
        m->count=0; m->active=false; m->done=false; m->stopped=false;
    }, false);

    hw_start_rx(app);
    app->raw.active = true;
    subghz_devices_start_async_rx(app->radio, capture_isr, app);
    app->rx_running = true;

    furi_timer_start(app->cap_timer, 100);
    view_dispatcher_switch_to_view(app->vd, ViewCapture);
}

static bool scene_capture_on_event(void* ctx, SceneManagerEvent ev) {
    SurgeonApp* app = ctx;
    if(ev.type != SceneManagerEventTypeCustom) return false;

    if(ev.event == EvtCaptureStop) {
        furi_timer_stop(app->cap_timer);
        capture_stop(app);
        bool ok = (app->raw.count >= MIN_REAL_PULSES);
        with_view_model(app->cap_view, CapModel* m, {
            m->count=app->raw.count; m->active=false; m->done=true; m->stopped=true;
        }, true);
        if(ok) notification_message(app->notif, &SND_DONE);
        return true;
    }

    if(ev.event == EvtBack) {
        furi_timer_stop(app->cap_timer);
        capture_stop(app);
        scene_manager_previous_scene(app->sm);
        return true;
    }
    return false;
}

static void scene_capture_on_exit(void* ctx) {
    SurgeonApp* app = ctx;
    furi_timer_stop(app->cap_timer);
    capture_stop(app);
}

/* ── Scene: Edit ────────────────────────────────────────────────────────── */

static void scene_edit_on_enter(void* ctx) {
    SurgeonApp* app = ctx;
    with_view_model(app->edit_view, EditModel* m, {
        m->count  = app->raw.count;
        m->top    = 0;
        m->cursor = 0;
        for(uint16_t i = 0; i < app->raw.count; i++) m->buf[i] = app->raw.buf[i];
    }, true);
    view_dispatcher_switch_to_view(app->vd, ViewEdit);
}

static bool scene_edit_on_event(void* ctx, SceneManagerEvent ev) {
    SurgeonApp* app = ctx;
    if(ev.type != SceneManagerEventTypeCustom) return false;
    if(ev.event == EvtBack) {
        with_view_model(app->edit_view, EditModel* m, {
            app->raw.count = m->count;
            for(uint16_t i = 0; i < m->count; i++) app->raw.buf[i] = m->buf[i];
        }, false);
        scene_manager_previous_scene(app->sm);
        return true;
    }
    return false;
}

static void scene_edit_on_exit(void* ctx) { UNUSED(ctx); }

/* ── Scene: Tx ──────────────────────────────────────────────────────────── */

static void scene_tx_on_enter(void* ctx) {
    SurgeonApp* app = ctx;
    if(app->raw.count == 0) { scene_manager_previous_scene(app->sm); return; }

    with_view_model(app->tx_view, TxModel* m, {
        m->total_us     = calc_total_us(app);
        m->repeat       = 0;
        m->repeat_total = app->tx_repeat;
        m->done         = false;
    }, false);

    app->tx_repeat_done = 0;
    start_tx_pass(app);
    view_dispatcher_switch_to_view(app->vd, ViewTx);
}

static bool scene_tx_on_event(void* ctx, SceneManagerEvent ev) {
    SurgeonApp* app = ctx;
    if(ev.type != SceneManagerEventTypeCustom) return false;
    if(ev.event == EvtBack) {
        furi_timer_stop(app->tx_timer);
        if(subghz_devices_is_async_complete_tx(app->radio))
            subghz_devices_stop_async_tx(app->radio);
        hw_stop(app);
        scene_manager_previous_scene(app->sm);
        return true;
    }
    return false;
}

static void scene_tx_on_exit(void* ctx) {
    SurgeonApp* app = ctx;
    furi_timer_stop(app->tx_timer);
    if(app->hw_on) {
        if(subghz_devices_is_async_complete_tx(app->radio))
            subghz_devices_stop_async_tx(app->radio);
        hw_stop(app);
    }
}

/* ── Scene: Repeat ──────────────────────────────────────────────────────── */

static void repeat_cb(void* ctx, int32_t value) {
    SurgeonApp* app = ctx;
    app->tx_repeat = (uint8_t)value;
    view_dispatcher_send_custom_event(app->vd, EvtRepeatSet);
}

static void scene_repeat_on_enter(void* ctx) {
    SurgeonApp* app = ctx;
    number_input_set_header_text(app->num_input, "Repeat count (1-10)");
    number_input_set_result_callback(app->num_input, repeat_cb, app, app->tx_repeat, 1, 10);
    view_dispatcher_switch_to_view(app->vd, ViewRepeat);
}

static bool scene_repeat_on_event(void* ctx, SceneManagerEvent ev) {
    SurgeonApp* app = ctx;
    if(ev.type == SceneManagerEventTypeCustom && ev.event == EvtRepeatSet) {
        scene_manager_previous_scene(app->sm);
        return true;
    }
    return false;
}

static void scene_repeat_on_exit(void* ctx) { UNUSED(ctx); }

/* ── Scene: LoadList ────────────────────────────────────────────────────── */

static void load_item_cb(void* ctx, uint32_t idx) {
    view_dispatcher_send_custom_event(((SurgeonApp*)ctx)->vd, EvtLoadSel + idx);
}

static void scene_load_on_enter(void* ctx) {
    SurgeonApp* app = ctx;
    submenu_reset(app->load_menu);
    submenu_set_header(app->load_menu, "Load Capture");
    if(app->file_count == 0) {
        submenu_add_item(app->load_menu, "(no files)", 0, NULL, app);
    } else {
        for(uint8_t i = 0; i < app->file_count; i++)
            submenu_add_item(app->load_menu,
                furi_string_get_cstr(app->file_list[i]), i, load_item_cb, app);
    }
    view_dispatcher_switch_to_view(app->vd, ViewLoadList);
}

static bool scene_load_on_event(void* ctx, SceneManagerEvent ev) {
    SurgeonApp* app = ctx;
    if(ev.type != SceneManagerEventTypeCustom) return false;
    if(ev.event >= EvtLoadSel && ev.event < (uint32_t)(EvtLoadSel + app->file_count)) {
        uint32_t idx = ev.event - EvtLoadSel;
        char path[128];
        snprintf(path, sizeof(path), SAVE_DIR "/%s",
            furi_string_get_cstr(app->file_list[idx]));
        bool ok = load_sub(app, path);
        notification_message(app->notif, ok ? &SND_DONE : &SND_BEEP);
        scene_manager_previous_scene(app->sm);
        return true;
    }
    return false;
}

static void scene_load_on_exit(void* ctx) {
    submenu_reset(((SurgeonApp*)ctx)->load_menu);
}

/* ── Scene tables ───────────────────────────────────────────────────────── */

static const AppSceneOnEnterCallback ON_ENTER[SceneCount] = {
    [SceneMain]     = scene_main_on_enter,
    [SceneFreqSel]  = scene_freq_on_enter,
    [SceneCapture]  = scene_capture_on_enter,
    [SceneEdit]     = scene_edit_on_enter,
    [SceneTx]       = scene_tx_on_enter,
    [SceneRepeat]   = scene_repeat_on_enter,
    [SceneLoadList] = scene_load_on_enter,
};
static const AppSceneOnEventCallback ON_EVENT[SceneCount] = {
    [SceneMain]     = scene_main_on_event,
    [SceneFreqSel]  = scene_freq_on_event,
    [SceneCapture]  = scene_capture_on_event,
    [SceneEdit]     = scene_edit_on_event,
    [SceneTx]       = scene_tx_on_event,
    [SceneRepeat]   = scene_repeat_on_event,
    [SceneLoadList] = scene_load_on_event,
};
static const AppSceneOnExitCallback ON_EXIT[SceneCount] = {
    [SceneMain]     = scene_main_on_exit,
    [SceneFreqSel]  = scene_freq_on_exit,
    [SceneCapture]  = scene_capture_on_exit,
    [SceneEdit]     = scene_edit_on_exit,
    [SceneTx]       = scene_tx_on_exit,
    [SceneRepeat]   = scene_repeat_on_exit,
    [SceneLoadList] = scene_load_on_exit,
};
static const SceneManagerHandlers SM_HANDLERS = {
    .on_enter_handlers = ON_ENTER,
    .on_event_handlers = ON_EVENT,
    .on_exit_handlers  = ON_EXIT,
    .scene_num         = SceneCount,
};

/* ── ViewDispatcher callbacks ───────────────────────────────────────────── */

static bool vd_nav_cb(void* ctx) {
    return scene_manager_handle_back_event(((SurgeonApp*)ctx)->sm);
}
static bool vd_custom_cb(void* ctx, uint32_t ev) {
    return scene_manager_handle_custom_event(((SurgeonApp*)ctx)->sm, ev);
}

/* ── App lifecycle ──────────────────────────────────────────────────────── */

static SurgeonApp* surgeon_alloc(void) {
    SurgeonApp* app = malloc(sizeof(SurgeonApp));
    furi_check(app);
    memset(app, 0, sizeof(*app));

    app->tx_repeat = 1;
    app->tx_gap_ms = 200;
    app->freq_hz   = 433920000UL;

    app->notif   = furi_record_open(RECORD_NOTIFICATION);
    app->gui     = furi_record_open(RECORD_GUI);
    app->storage = furi_record_open(RECORD_STORAGE);

    subghz_devices_init();
    app->radio = subghz_devices_get_by_name(SUBGHZ_DEVICE_CC1101_INT_NAME);
    subghz_devices_begin(app->radio);

    app->vd = view_dispatcher_alloc();
    view_dispatcher_set_event_callback_context(app->vd, app);
    view_dispatcher_set_custom_event_callback(app->vd, vd_custom_cb);
    view_dispatcher_set_navigation_event_callback(app->vd, vd_nav_cb);

    app->sm = scene_manager_alloc(&SM_HANDLERS, app);

    app->menu = submenu_alloc();
    view_dispatcher_add_view(app->vd, ViewMain, submenu_get_view(app->menu));

    app->freq_menu = submenu_alloc();
    view_dispatcher_add_view(app->vd, ViewFreqSel, submenu_get_view(app->freq_menu));

    app->load_menu = submenu_alloc();
    view_dispatcher_add_view(app->vd, ViewLoadList, submenu_get_view(app->load_menu));

    app->cap_view = view_alloc();
    view_set_draw_callback(app->cap_view, cap_draw_cb);
    view_set_input_callback(app->cap_view, cap_input_cb);
    view_set_context(app->cap_view, app);
    view_allocate_model(app->cap_view, ViewModelTypeLockFree, sizeof(CapModel));
    view_dispatcher_add_view(app->vd, ViewCapture, app->cap_view);

    app->edit_view = view_alloc();
    view_set_draw_callback(app->edit_view, edit_draw_cb);
    view_set_input_callback(app->edit_view, edit_input_cb);
    view_set_context(app->edit_view, app);
    view_allocate_model(app->edit_view, ViewModelTypeLockFree, sizeof(EditModel));
    view_dispatcher_add_view(app->vd, ViewEdit, app->edit_view);

    app->tx_view = view_alloc();
    view_set_draw_callback(app->tx_view, tx_draw_cb);
    view_set_input_callback(app->tx_view, tx_input_cb);
    view_set_context(app->tx_view, app);
    view_allocate_model(app->tx_view, ViewModelTypeLockFree, sizeof(TxModel));
    view_dispatcher_add_view(app->vd, ViewTx, app->tx_view);

    app->num_input = number_input_alloc();
    view_dispatcher_add_view(app->vd, ViewRepeat, number_input_get_view(app->num_input));

    app->cap_timer = furi_timer_alloc(cap_poll_cb,  FuriTimerTypePeriodic, app);
    app->tx_timer  = furi_timer_alloc(tx_timer_cb,  FuriTimerTypeOnce,     app);

    view_dispatcher_attach_to_gui(app->vd, app->gui, ViewDispatcherTypeFullscreen);
    return app;
}

static void surgeon_free(SurgeonApp* app) {
    furi_timer_stop(app->cap_timer);
    furi_timer_stop(app->tx_timer);
    furi_timer_free(app->cap_timer);
    furi_timer_free(app->tx_timer);

    view_dispatcher_remove_view(app->vd, ViewMain);
    view_dispatcher_remove_view(app->vd, ViewFreqSel);
    view_dispatcher_remove_view(app->vd, ViewCapture);
    view_dispatcher_remove_view(app->vd, ViewEdit);
    view_dispatcher_remove_view(app->vd, ViewTx);
    view_dispatcher_remove_view(app->vd, ViewRepeat);
    view_dispatcher_remove_view(app->vd, ViewLoadList);
    submenu_free(app->menu);
    submenu_free(app->freq_menu);
    submenu_free(app->load_menu);
    view_free(app->cap_view);
    view_free(app->edit_view);
    view_free(app->tx_view);
    number_input_free(app->num_input);

    for(uint8_t i = 0; i < app->file_count; i++) furi_string_free(app->file_list[i]);

    scene_manager_free(app->sm);
    view_dispatcher_free(app->vd);

    subghz_devices_end(app->radio);
    subghz_devices_deinit();

    furi_record_close(RECORD_STORAGE);
    furi_record_close(RECORD_GUI);
    furi_record_close(RECORD_NOTIFICATION);
    free(app);
}

/* ── Entry point ─────────────────────────────────────────────────────────── */

int32_t rf_surgeon_app(void* p) {
    UNUSED(p);
    SurgeonApp* app = surgeon_alloc();
    scene_manager_next_scene(app->sm, SceneMain);
    view_dispatcher_run(app->vd);
    hw_stop(app);
    surgeon_free(app);
    return 0;
}
