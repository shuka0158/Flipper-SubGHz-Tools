/**
 * rf_surgeon.c — SubGHz Raw Signal Bit Editor for Flipper Zero
 *
 * Flow:
 *   Main Menu → Frequency Select → Capture (async RX, auto-stop on silence)
 *             → Edit (scroll + adjust individual pulse durations)
 *             → Transmit (replay on same frequency)
 *
 * Pulse format: alternating HIGH/LOW durations in microseconds.
 * Even index = HIGH (carrier), odd index = LOW (silence).
 *
 * Build:  ufbt build  (inside rf_surgeon/)
 * Install: ufbt launch  or copy .fap to SD:/apps/Sub-GHz/
 */

#include <furi.h>
#include <furi_hal.h>
#include <gui/gui.h>
#include <gui/view.h>
#include <gui/view_dispatcher.h>
#include <gui/scene_manager.h>
#include <gui/modules/submenu.h>
#include <notification/notification.h>
#include <notification/notification_messages.h>
#include <lib/subghz/devices/devices.h>
#include <lib/subghz/devices/cc1101_int/cc1101_int_interconnect.h>
#include <toolbox/level_duration.h>
#include <string.h>

#define TAG "RFSurgeon"

/* ── Config ───────────────────────────────────────────────────────────────── */
#define MAX_PULSES      2048u   /* max pulse-edge pairs stored */
#define EDIT_ROWS       6u      /* visible rows in editor */
#define STEP_FINE       50u     /* µs per single press */
#define STEP_COARSE     500u    /* µs per held press */
#define GAP_AUTO_STOP   80000u  /* µs silence → auto-stop capture */
#define NOISE_FLOOR_US  100u    /* µs — shorter edges discarded (OOK noise floor) */
#define CAP_WARMUP_MS   80u     /* ms — wait after RX init before capturing */
#define MIN_REAL_PULSES 10u     /* minimum pulses to consider signal real */
#define CAP_POLL_MS     120u    /* capture-status poll interval */
#define MAX_DURATION_US 100000u /* editor clamp ceiling */

/* ── Frequencies ──────────────────────────────────────────────────────────── */
static const struct {
    const char* label;
    uint32_t    hz;
} FREQS[] = {
    {"315.00 MHz",  315000000UL},
    {"433.92 MHz",  433920000UL},
    {"868.35 MHz",  868350000UL},
    {"915.00 MHz",  915000000UL},
};
#define FREQ_COUNT (sizeof(FREQS) / sizeof(FREQS[0]))

/* ── Scenes / views ───────────────────────────────────────────────────────── */
typedef enum {
    SceneMain    = 0,
    SceneFreqSel,
    SceneCapture,
    SceneEdit,
    SceneTx,
    SceneCount,
} SurgScene;

typedef enum {
    ViewMain    = 0,
    ViewFreq,
    ViewCapture,
    ViewEdit,
    ViewTx,
} SurgView;

typedef enum {
    EvtCaptureTick  = 0,
    EvtCaptureStop  = 1,
    EvtTxTick       = 2,
    EvtEditTx       = 3,
    EvtBack         = 4,
    EvtMainItem     = 100, /* +index into main menu */
    EvtFreqItem     = 200, /* +index into freq list  */
} SurgEvt;

/* ── Main-menu items ──────────────────────────────────────────────────────── */
typedef enum {
    MenuCapture = 0,
    MenuExit    = 1,
} MainItem;

/* ── Raw-signal buffer (shared between ISR and main) ─────────────────────── */
typedef struct {
    uint32_t          buf[MAX_PULSES];
    volatile uint16_t count;   /* ISR writes, main reads */
    volatile bool     active;  /* set true before capture starts */
    volatile bool     done;    /* ISR sets true on silence/overflow */
} RawBuf;

/* ── View models ──────────────────────────────────────────────────────────── */
typedef struct {
    uint32_t freq_hz;
    uint16_t count;
    bool     done;
} CaptureViewModel;

typedef struct {
    uint16_t total;
    size_t   cursor;
    size_t   scroll;
    uint32_t durations[EDIT_ROWS];
    bool     high[EDIT_ROWS];   /* true = HIGH pulse (even index) */
} EditViewModel;

typedef struct {
    uint16_t total;
    uint16_t sent;
    bool     done;
    bool     allowed;  /* TX allowed by region? */
} TxViewModel;

/* ── App state ────────────────────────────────────────────────────────────── */
typedef struct {
    Gui*                gui;
    ViewDispatcher*     vd;
    SceneManager*       sm;
    Submenu*            main_menu;
    Submenu*            freq_menu;
    View*               capture_view;
    View*               edit_view;
    View*               tx_view;
    NotificationApp*    notif;
    FuriTimer*          cap_timer;
    FuriTimer*          tx_timer;
    const SubGhzDevice* radio;

    uint32_t freq_hz;
    RawBuf   raw;

    size_t          edit_cursor;
    size_t          edit_scroll;

    volatile size_t tx_idx;
    volatile bool   tx_done;
    bool            hw_on;
    bool            rx_running; /* guard against double-stop */
} SurgeonApp;

/* ── Notification sequences ───────────────────────────────────────────────── */
static const NotificationMessage _done_lo    = {.type = NotificationMessageTypeSoundOn,  .data.sound = {.frequency = 880.0f,  .volume = 1.0f}};
static const NotificationMessage _done_w1    = {.type = NotificationMessageTypeDelay,    .data.delay.length = 80};
static const NotificationMessage _done_hi    = {.type = NotificationMessageTypeSoundOn,  .data.sound = {.frequency = 1760.0f, .volume = 1.0f}};
static const NotificationMessage _done_w2    = {.type = NotificationMessageTypeDelay,    .data.delay.length = 80};
static const NotificationMessage _done_off   = {.type = NotificationMessageTypeSoundOff};

static const NotificationSequence SEQ_DONE = {&_done_lo, &_done_w1, &_done_hi, &_done_w2, &_done_off, NULL};

/* ── Hardware helpers ─────────────────────────────────────────────────────── */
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

static void hw_rx_start(SurgeonApp* app) {
    subghz_devices_reset(app->radio);
    subghz_devices_load_preset(app->radio, FuriHalSubGhzPresetOok650Async, NULL);
    subghz_devices_set_frequency(app->radio, app->freq_hz);
    subghz_devices_set_rx(app->radio);
    app->hw_on = true;
}

/* ── Capture ISR callback (runs in IRQ context!) ─────────────────────────── */
static void capture_isr(bool level, uint32_t dur, void* ctx) {
    RawBuf* raw = ctx;

    if(!raw->active) return;
    if(dur < NOISE_FLOOR_US) return;

    uint16_t idx = raw->count;

    if(dur >= GAP_AUTO_STOP) {
        /* Long silence: end of signal only if we have enough real pulses */
        if(idx >= MIN_REAL_PULSES) {
            raw->done   = true;
            raw->active = false;
        }
        return;
    }

    /* Start recording only on first HIGH (carrier burst), not noise low */
    if(idx == 0 && !level) return;

    if(idx >= MAX_PULSES) {
        raw->done   = true;
        raw->active = false;
        return;
    }
    raw->buf[idx] = dur;
    raw->count    = (uint16_t)(idx + 1);
}

/* ── TX ISR callback ──────────────────────────────────────────────────────── */
static LevelDuration tx_isr(void* ctx) {
    SurgeonApp* app = ctx;
    size_t idx = app->tx_idx;
    if(idx >= app->raw.count) {
        app->tx_done = true;
        return level_duration_reset();
    }
    app->tx_idx  = idx + 1;
    bool     lvl = (idx % 2 == 0); /* even = HIGH carrier */
    uint32_t dur = app->raw.buf[idx];
    return level_duration_make(lvl, dur);
}

/* ── Edit model helper ────────────────────────────────────────────────────── */
static void refresh_edit_model(SurgeonApp* app) {
    with_view_model(
        app->edit_view,
        EditViewModel* model,
        {
            model->total  = app->raw.count;
            model->cursor = app->edit_cursor;
            model->scroll = app->edit_scroll;
            for(size_t i = 0; i < EDIT_ROWS; i++) {
                size_t abs = app->edit_scroll + i;
                if(abs < app->raw.count) {
                    model->durations[i] = app->raw.buf[abs];
                    model->high[i]      = (abs % 2 == 0);
                } else {
                    model->durations[i] = 0;
                    model->high[i]      = false;
                }
            }
        },
        true);
}

/* ── Timer callbacks ──────────────────────────────────────────────────────── */
static void cap_timer_cb(void* ctx) {
    SurgeonApp* app = ctx;
    if(app->raw.done || !app->raw.active)
        view_dispatcher_send_custom_event(app->vd, EvtCaptureStop);
    else
        view_dispatcher_send_custom_event(app->vd, EvtCaptureTick);
}

static void tx_timer_cb(void* ctx) {
    SurgeonApp* app = ctx;
    view_dispatcher_send_custom_event(app->vd, EvtTxTick);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  View: Capture
 * ═══════════════════════════════════════════════════════════════════════════ */
static void capture_draw_cb(Canvas* canvas, void* mdl) {
    CaptureViewModel* m = mdl;
    char buf[48];
    canvas_clear(canvas);

    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str_aligned(canvas, 64, 1, AlignCenter, AlignTop, "RF SURGEON");

    canvas_set_font(canvas, FontSecondary);
    float cap_mhz = (float)m->freq_hz / 1000000.0f;
    snprintf(buf, sizeof(buf), "Capture  %.2f MHz", (double)cap_mhz);
    canvas_draw_str_aligned(canvas, 64, 13, AlignCenter, AlignTop, buf);

    if(m->done) {
        canvas_set_font(canvas, FontPrimary);
        if(m->count >= MIN_REAL_PULSES) {
            snprintf(buf, sizeof(buf), "Got %u pulses", (unsigned)m->count);
            canvas_draw_str_aligned(canvas, 64, 30, AlignCenter, AlignTop, buf);
            canvas_set_font(canvas, FontSecondary);
            canvas_draw_str_aligned(canvas, 64, 48, AlignCenter, AlignTop, "[OK] Edit  [BACK] Retry");
        } else {
            canvas_draw_str_aligned(canvas, 64, 28, AlignCenter, AlignTop, "No signal");
            canvas_set_font(canvas, FontSecondary);
            snprintf(buf, sizeof(buf), "(%u pulses, need %u+)", (unsigned)m->count, MIN_REAL_PULSES);
            canvas_draw_str_aligned(canvas, 64, 42, AlignCenter, AlignTop, buf);
            canvas_draw_str_aligned(canvas, 64, 54, AlignCenter, AlignTop, "[BACK] Retry");
        }
    } else {
        /* Animated dots */
        const char* dots = "...";
        canvas_set_font(canvas, FontPrimary);
        snprintf(buf, sizeof(buf), "Pulses: %u", (unsigned)m->count);
        canvas_draw_str_aligned(canvas, 64, 27, AlignCenter, AlignTop, buf);
        canvas_set_font(canvas, FontSecondary);
        canvas_draw_str_aligned(canvas, 64, 42, AlignCenter, AlignTop, "Listening");
        canvas_draw_str_aligned(canvas, 93, 42, AlignCenter, AlignTop, dots);
        canvas_draw_str_aligned(canvas, 64, 54, AlignCenter, AlignTop, "[OK] Stop  [BACK] Cancel");
    }
}

static bool capture_input_cb(InputEvent* ev, void* ctx) {
    SurgeonApp* app = ctx;
    if(ev->type != InputTypeShort) return false;
    if(ev->key == InputKeyOk) {
        /* Manual stop or "go to edit" */
        if(app->raw.done) {
            view_dispatcher_send_custom_event(app->vd, EvtEditTx);
        } else {
            app->raw.done   = true;
            app->raw.active = false;
        }
        return true;
    }
    if(ev->key == InputKeyBack) {
        app->raw.done   = true;
        app->raw.active = false;
        view_dispatcher_send_custom_event(app->vd, EvtBack);
        return true;
    }
    return false;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  View: Edit
 * ═══════════════════════════════════════════════════════════════════════════ */
static void edit_draw_cb(Canvas* canvas, void* mdl) {
    EditViewModel* m = mdl;
    char buf[32];
    canvas_clear(canvas);

    /* Header */
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str_aligned(canvas, 64, 1, AlignCenter, AlignTop, "RF SURGEON");
    canvas_set_font(canvas, FontSecondary);
    snprintf(buf, sizeof(buf), "Edit  %u pulses", (unsigned)m->total);
    canvas_draw_str_aligned(canvas, 64, 12, AlignCenter, AlignTop, buf);

    /* Pulse list */
    const uint8_t ROW_H = 8;
    const uint8_t ROW_Y = 22;

    for(uint8_t i = 0; i < EDIT_ROWS; i++) {
        size_t abs_idx = m->scroll + i;
        if(abs_idx >= m->total) break;

        uint8_t y = ROW_Y + i * ROW_H;
        bool selected = (abs_idx == m->cursor);

        if(selected) {
            canvas_draw_box(canvas, 0, y - 1, 128, ROW_H + 1);
            canvas_set_color(canvas, ColorWhite);
        }

        snprintf(
            buf,
            sizeof(buf),
            "#%03u %c %5u us",
            (unsigned)(abs_idx + 1),
            m->high[i] ? 'H' : 'L',
            (unsigned)m->durations[i]);
        canvas_draw_str(canvas, 2, y + 6, buf);

        if(selected) canvas_set_color(canvas, ColorBlack);
    }

    /* Scrollbar */
    if(m->total > EDIT_ROWS) {
        uint8_t bar_h = (uint8_t)((EDIT_ROWS * EDIT_ROWS * ROW_H) / m->total);
        if(bar_h < 3) bar_h = 3;
        uint8_t bar_y = ROW_Y + (uint8_t)((m->scroll * (EDIT_ROWS * ROW_H)) / m->total);
        canvas_draw_box(canvas, 126, bar_y, 2, bar_h);
    }

    /* Footer */
    canvas_draw_str_aligned(
        canvas, 64, 63, AlignCenter, AlignTop, "[<][>]:+-  [OK]:TX  [B]:back");
}

static bool edit_input_cb(InputEvent* ev, void* ctx) {
    SurgeonApp* app = ctx;
    if(ev->type != InputTypeShort && ev->type != InputTypeRepeat) return false;

    bool upd = false;

    switch(ev->key) {
    case InputKeyUp:
        if(app->edit_cursor > 0) {
            app->edit_cursor--;
            if(app->edit_cursor < app->edit_scroll)
                app->edit_scroll = app->edit_cursor;
            upd = true;
        }
        break;

    case InputKeyDown:
        if(app->edit_cursor + 1 < app->raw.count) {
            app->edit_cursor++;
            if(app->edit_cursor >= app->edit_scroll + EDIT_ROWS)
                app->edit_scroll = app->edit_cursor - EDIT_ROWS + 1;
            upd = true;
        }
        break;

    case InputKeyLeft: {
        uint32_t step = (ev->type == InputTypeRepeat) ? STEP_COARSE : STEP_FINE;
        uint32_t* v   = &app->raw.buf[app->edit_cursor];
        *v = (*v > step) ? *v - step : STEP_FINE;
        upd = true;
        break;
    }

    case InputKeyRight: {
        uint32_t step = (ev->type == InputTypeRepeat) ? STEP_COARSE : STEP_FINE;
        uint32_t* v   = &app->raw.buf[app->edit_cursor];
        *v += step;
        if(*v > MAX_DURATION_US) *v = MAX_DURATION_US;
        upd = true;
        break;
    }

    case InputKeyOk:
        view_dispatcher_send_custom_event(app->vd, EvtEditTx);
        break;

    case InputKeyBack:
        view_dispatcher_send_custom_event(app->vd, EvtBack);
        break;

    default:
        return false;
    }

    if(upd) refresh_edit_model(app);
    return true;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  View: TX
 * ═══════════════════════════════════════════════════════════════════════════ */
static void tx_draw_cb(Canvas* canvas, void* mdl) {
    TxViewModel* m = mdl;
    char buf[40];
    canvas_clear(canvas);

    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str_aligned(canvas, 64, 1, AlignCenter, AlignTop, "RF SURGEON");
    canvas_set_font(canvas, FontSecondary);
    canvas_draw_str_aligned(canvas, 64, 13, AlignCenter, AlignTop, "Transmitting");

    if(!m->allowed) {
        canvas_set_font(canvas, FontPrimary);
        canvas_draw_str_aligned(canvas, 64, 30, AlignCenter, AlignTop, "TX NOT ALLOWED");
        canvas_set_font(canvas, FontSecondary);
        canvas_draw_str_aligned(canvas, 64, 44, AlignCenter, AlignTop, "Region lock active");
        canvas_draw_str_aligned(canvas, 64, 55, AlignCenter, AlignTop, "[BACK]");
        return;
    }

    if(m->done) {
        canvas_set_font(canvas, FontPrimary);
        canvas_draw_str_aligned(canvas, 64, 30, AlignCenter, AlignTop, "TX COMPLETE");
        canvas_set_font(canvas, FontSecondary);
        snprintf(buf, sizeof(buf), "%u pulses sent", (unsigned)m->total);
        canvas_draw_str_aligned(canvas, 64, 44, AlignCenter, AlignTop, buf);
        canvas_draw_str_aligned(canvas, 64, 55, AlignCenter, AlignTop, "[OK] Again  [BACK] Edit");
    } else {
        /* Progress bar */
        float pct = m->total ? ((float)m->sent / (float)m->total) : 0.0f;
        const uint8_t BX = 8, BY = 32, BW = 112, BH = 12;
        canvas_draw_frame(canvas, BX, BY, BW, BH);
        int fill = (int)(pct * (BW - 2));
        if(fill > 0) canvas_draw_box(canvas, BX + 1, BY + 1, (uint8_t)fill, BH - 2);

        snprintf(buf, sizeof(buf), "%u / %u", (unsigned)m->sent, (unsigned)m->total);
        canvas_draw_str_aligned(canvas, 64, 48, AlignCenter, AlignTop, buf);
        canvas_draw_str_aligned(canvas, 64, 58, AlignCenter, AlignTop, "[BACK] Abort");
    }
}

static bool tx_input_cb(InputEvent* ev, void* ctx) {
    SurgeonApp* app = ctx;
    if(ev->type != InputTypeShort) return false;
    if(ev->key == InputKeyBack) {
        view_dispatcher_send_custom_event(app->vd, EvtBack);
        return true;
    }
    if(ev->key == InputKeyOk) {
        /* Retransmit */
        view_dispatcher_send_custom_event(app->vd, EvtEditTx);
        return true;
    }
    return false;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Scenes
 * ═══════════════════════════════════════════════════════════════════════════ */

/* ── Main menu ────────────────────────────────────────────────────────────── */
static void main_item_cb(void* ctx, uint32_t idx) {
    SurgeonApp* app = ctx;
    view_dispatcher_send_custom_event(app->vd, EvtMainItem + idx);
}

static void scene_main_on_enter(void* ctx) {
    SurgeonApp* app = ctx;
    submenu_reset(app->main_menu);
    submenu_set_header(app->main_menu, "RF Surgeon");
    submenu_add_item(app->main_menu, "Capture Signal",   MenuCapture, main_item_cb, app);
    submenu_add_item(app->main_menu, "Exit",             MenuExit,    main_item_cb, app);
    view_dispatcher_switch_to_view(app->vd, ViewMain);
}

static bool scene_main_on_event(void* ctx, SceneManagerEvent ev) {
    SurgeonApp* app = ctx;
    if(ev.type != SceneManagerEventTypeCustom) return false;
    uint32_t item = ev.event - EvtMainItem;
    if(item == MenuCapture) {
        scene_manager_next_scene(app->sm, SceneFreqSel);
        return true;
    }
    if(item == MenuExit) {
        view_dispatcher_stop(app->vd);
        return true;
    }
    return false;
}

static void scene_main_on_exit(void* ctx) {
    SurgeonApp* app = ctx;
    submenu_reset(app->main_menu);
}

/* ── Frequency select ─────────────────────────────────────────────────────── */
static void freq_item_cb(void* ctx, uint32_t idx) {
    SurgeonApp* app = ctx;
    view_dispatcher_send_custom_event(app->vd, EvtFreqItem + idx);
}

static void scene_freq_on_enter(void* ctx) {
    SurgeonApp* app = ctx;
    submenu_reset(app->freq_menu);
    submenu_set_header(app->freq_menu, "Select Frequency");
    for(size_t i = 0; i < FREQ_COUNT; i++)
        submenu_add_item(app->freq_menu, FREQS[i].label, (uint32_t)i, freq_item_cb, app);
    view_dispatcher_switch_to_view(app->vd, ViewFreq);
}

static bool scene_freq_on_event(void* ctx, SceneManagerEvent ev) {
    SurgeonApp* app = ctx;
    if(ev.type != SceneManagerEventTypeCustom) return false;
    if(ev.event >= EvtFreqItem && ev.event < EvtFreqItem + FREQ_COUNT) {
        app->freq_hz = FREQS[ev.event - EvtFreqItem].hz;
        scene_manager_next_scene(app->sm, SceneCapture);
        return true;
    }
    return false;
}

static void scene_freq_on_exit(void* ctx) {
    SurgeonApp* app = ctx;
    submenu_reset(app->freq_menu);
}

/* ── Capture ──────────────────────────────────────────────────────────────── */
static void scene_capture_on_enter(void* ctx) {
    SurgeonApp* app = ctx;

    memset((void*)&app->raw, 0, sizeof(app->raw));
    app->raw.active = true;

    with_view_model(
        app->capture_view,
        CaptureViewModel* model,
        {
            model->freq_hz = app->freq_hz;
            model->count   = 0;
            model->done    = false;
        },
        false);

    hw_rx_start(app);
    furi_delay_ms(CAP_WARMUP_MS); /* let CC1101 settle before ISR fires */
    app->rx_running = true;
    subghz_devices_start_async_rx(app->radio, capture_isr, &app->raw);

    furi_timer_start(app->cap_timer, CAP_POLL_MS);
    view_dispatcher_switch_to_view(app->vd, ViewCapture);
}

static bool scene_capture_on_event(void* ctx, SceneManagerEvent ev) {
    SurgeonApp* app = ctx;
    if(ev.type != SceneManagerEventTypeCustom) return false;

    if(ev.event == EvtCaptureTick) {
        with_view_model(
            app->capture_view,
            CaptureViewModel* model,
            {
                model->count = app->raw.count;
                model->done  = app->raw.done;
            },
            true);
        return true;
    }

    if(ev.event == EvtCaptureStop) {
        furi_timer_stop(app->cap_timer);
        capture_stop(app);

        with_view_model(
            app->capture_view,
            CaptureViewModel* model,
            {
                model->count = app->raw.count;
                model->done  = true;
            },
            true);
        return true;
    }

    if(ev.event == EvtEditTx && app->raw.done && app->raw.count >= MIN_REAL_PULSES) {
        scene_manager_next_scene(app->sm, SceneEdit);
        return true;
    }

    if(ev.event == EvtBack) {
        scene_manager_previous_scene(app->sm);
        return true;
    }

    return false;
}

static void scene_capture_on_exit(void* ctx) {
    SurgeonApp* app = ctx;
    furi_timer_stop(app->cap_timer);
    app->raw.active = false;
    capture_stop(app); /* safe: checks rx_running before stopping */
}

/* ── Edit ─────────────────────────────────────────────────────────────────── */
static void scene_edit_on_enter(void* ctx) {
    SurgeonApp* app = ctx;
    app->edit_cursor = 0;
    app->edit_scroll = 0;
    refresh_edit_model(app);
    view_dispatcher_switch_to_view(app->vd, ViewEdit);
}

static bool scene_edit_on_event(void* ctx, SceneManagerEvent ev) {
    SurgeonApp* app = ctx;
    if(ev.type != SceneManagerEventTypeCustom) return false;

    if(ev.event == EvtEditTx) {
        scene_manager_next_scene(app->sm, SceneTx);
        return true;
    }
    if(ev.event == EvtBack) {
        scene_manager_previous_scene(app->sm);
        return true;
    }
    return false;
}

static void scene_edit_on_exit(void* ctx) {
    UNUSED(ctx);
}

/* ── TX ───────────────────────────────────────────────────────────────────── */
static void tx_hw_start(SurgeonApp* app) {
    subghz_devices_reset(app->radio);
    subghz_devices_load_preset(app->radio, FuriHalSubGhzPresetOok650Async, NULL);
    subghz_devices_set_frequency(app->radio, app->freq_hz);
    app->hw_on = true;
}

static void scene_tx_on_enter(void* ctx) {
    SurgeonApp* app = ctx;
    app->tx_idx  = 0;
    app->tx_done = false;

    tx_hw_start(app);

    bool allowed = subghz_devices_start_async_tx(app->radio, tx_isr, app);
    if(allowed) subghz_devices_set_tx(app->radio);

    /* Calculate total signal duration for timer */
    uint32_t total_us = 0;
    for(size_t i = 0; i < app->raw.count; i++)
        total_us += app->raw.buf[i];
    uint32_t wait_ms = (total_us / 1000) + 400;

    with_view_model(
        app->tx_view,
        TxViewModel* model,
        {
            model->total   = app->raw.count;
            model->sent    = 0;
            model->done    = false;
            model->allowed = allowed;
        },
        false);

    if(allowed)
        furi_timer_start(app->tx_timer, wait_ms);

    view_dispatcher_switch_to_view(app->vd, ViewTx);
}

static bool scene_tx_on_event(void* ctx, SceneManagerEvent ev) {
    SurgeonApp* app = ctx;
    if(ev.type != SceneManagerEventTypeCustom) return false;

    if(ev.event == EvtTxTick) {
        bool complete = subghz_devices_is_async_complete_tx(app->radio);
        if(complete || app->tx_done) {
            subghz_devices_stop_async_tx(app->radio);
            hw_stop(app);
            notification_message(app->notif, &SEQ_DONE);
            with_view_model(
                app->tx_view,
                TxViewModel* model,
                {
                    model->sent = app->raw.count;
                    model->done = true;
                },
                true);
        } else {
            /* Show progress */
            with_view_model(
                app->tx_view,
                TxViewModel* model,
                { model->sent = (uint16_t)app->tx_idx; },
                true);
        }
        return true;
    }

    if(ev.event == EvtEditTx) {
        /* Retransmit — re-enter this scene */
        subghz_devices_stop_async_tx(app->radio);
        hw_stop(app);
        scene_manager_next_scene(app->sm, SceneTx);
        return true;
    }

    if(ev.event == EvtBack) {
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
    subghz_devices_stop_async_tx(app->radio);
    hw_stop(app);
}

/* ── Scene handler tables ─────────────────────────────────────────────────── */
static const AppSceneOnEnterCallback ON_ENTER[SceneCount] = {
    [SceneMain]    = scene_main_on_enter,
    [SceneFreqSel] = scene_freq_on_enter,
    [SceneCapture] = scene_capture_on_enter,
    [SceneEdit]    = scene_edit_on_enter,
    [SceneTx]      = scene_tx_on_enter,
};
static const AppSceneOnEventCallback ON_EVENT[SceneCount] = {
    [SceneMain]    = scene_main_on_event,
    [SceneFreqSel] = scene_freq_on_event,
    [SceneCapture] = scene_capture_on_event,
    [SceneEdit]    = scene_edit_on_event,
    [SceneTx]      = scene_tx_on_event,
};
static const AppSceneOnExitCallback ON_EXIT[SceneCount] = {
    [SceneMain]    = scene_main_on_exit,
    [SceneFreqSel] = scene_freq_on_exit,
    [SceneCapture] = scene_capture_on_exit,
    [SceneEdit]    = scene_edit_on_exit,
    [SceneTx]      = scene_tx_on_exit,
};
static const SceneManagerHandlers SM_HANDLERS = {
    .on_enter_handlers = ON_ENTER,
    .on_event_handlers = ON_EVENT,
    .on_exit_handlers  = ON_EXIT,
    .scene_num         = SceneCount,
};

/* ── ViewDispatcher callbacks ─────────────────────────────────────────────── */
static bool vd_nav_cb(void* ctx) {
    SurgeonApp* app = ctx;
    return scene_manager_handle_back_event(app->sm);
}
static bool vd_custom_cb(void* ctx, uint32_t event) {
    SurgeonApp* app = ctx;
    return scene_manager_handle_custom_event(app->sm, event);
}

/* ── App lifecycle ────────────────────────────────────────────────────────── */
static SurgeonApp* surgeon_alloc(void) {
    SurgeonApp* app = malloc(sizeof(SurgeonApp));
    furi_check(app);
    memset(app, 0, sizeof(*app));

    app->notif = furi_record_open(RECORD_NOTIFICATION);
    app->gui   = furi_record_open(RECORD_GUI);

    subghz_devices_init();
    app->radio = subghz_devices_get_by_name(SUBGHZ_DEVICE_CC1101_INT_NAME);
    subghz_devices_begin(app->radio);

    app->vd = view_dispatcher_alloc();
    view_dispatcher_set_event_callback_context(app->vd, app);
    view_dispatcher_set_custom_event_callback(app->vd, vd_custom_cb);
    view_dispatcher_set_navigation_event_callback(app->vd, vd_nav_cb);

    app->sm = scene_manager_alloc(&SM_HANDLERS, app);

    /* Submenus */
    app->main_menu = submenu_alloc();
    view_dispatcher_add_view(app->vd, ViewMain, submenu_get_view(app->main_menu));

    app->freq_menu = submenu_alloc();
    view_dispatcher_add_view(app->vd, ViewFreq, submenu_get_view(app->freq_menu));

    /* Capture view */
    app->capture_view = view_alloc();
    view_set_draw_callback(app->capture_view, capture_draw_cb);
    view_set_input_callback(app->capture_view, capture_input_cb);
    view_set_context(app->capture_view, app);
    view_allocate_model(app->capture_view, ViewModelTypeLockFree, sizeof(CaptureViewModel));
    view_dispatcher_add_view(app->vd, ViewCapture, app->capture_view);

    /* Edit view */
    app->edit_view = view_alloc();
    view_set_draw_callback(app->edit_view, edit_draw_cb);
    view_set_input_callback(app->edit_view, edit_input_cb);
    view_set_context(app->edit_view, app);
    view_allocate_model(app->edit_view, ViewModelTypeLockFree, sizeof(EditViewModel));
    view_dispatcher_add_view(app->vd, ViewEdit, app->edit_view);

    /* TX view */
    app->tx_view = view_alloc();
    view_set_draw_callback(app->tx_view, tx_draw_cb);
    view_set_input_callback(app->tx_view, tx_input_cb);
    view_set_context(app->tx_view, app);
    view_allocate_model(app->tx_view, ViewModelTypeLockFree, sizeof(TxViewModel));
    view_dispatcher_add_view(app->vd, ViewTx, app->tx_view);

    /* Timers */
    app->cap_timer = furi_timer_alloc(cap_timer_cb, FuriTimerTypePeriodic, app);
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
    view_dispatcher_remove_view(app->vd, ViewFreq);
    view_dispatcher_remove_view(app->vd, ViewCapture);
    view_dispatcher_remove_view(app->vd, ViewEdit);
    view_dispatcher_remove_view(app->vd, ViewTx);

    submenu_free(app->main_menu);
    submenu_free(app->freq_menu);
    view_free(app->capture_view);
    view_free(app->edit_view);
    view_free(app->tx_view);

    scene_manager_free(app->sm);
    view_dispatcher_free(app->vd);

    subghz_devices_end(app->radio);
    subghz_devices_deinit();

    furi_record_close(RECORD_GUI);
    furi_record_close(RECORD_NOTIFICATION);
    free(app);
}

/* ── Entry point ──────────────────────────────────────────────────────────── */
int32_t rf_surgeon_app(void* p) {
    UNUSED(p);
    SurgeonApp* app = surgeon_alloc();
    scene_manager_next_scene(app->sm, SceneMain);
    view_dispatcher_run(app->vd);
    hw_stop(app);
    surgeon_free(app);
    return 0;
}
