/**
 * rf_tracker.c — RF Signal Proximity Finder for Flipper Zero
 *
 * Locks onto a SubGHz frequency and uses continuous RSSI polling as a
 * hot/cold proximity indicator.  The bar fills and beep rate increase as
 * the antenna approaches the target transmitter.
 *
 * Build:  ufbt build  (inside rf_tracker/)
 * Install: ufbt launch   or copy .fap to SD:/apps/Sub-GHz/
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

#define TAG        "RFTracker"
#define POLL_MS    150u    /* RSSI poll interval */
#define RSSI_FLOOR (-110.0f)
#define RSSI_CEIL  (-30.0f)

/* ── Frequency table ──────────────────────────────────────────────────────── */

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

/* ── Scene / view IDs ─────────────────────────────────────────────────────── */

typedef enum { SceneFreqMenu = 0, SceneTrack, SceneCount } TrackerScene;
typedef enum { ViewMenu = 0, ViewTrack }                   TrackerView;

typedef enum {
    EvtTick    = 0,
    EvtBack    = 1,
    EvtFreqSel = 100,  /* +index */
} TrackerEvt;

/* ── View model ───────────────────────────────────────────────────────────── */

typedef struct {
    float    rssi;
    uint32_t freq_hz;
} TrackModel;

/* ── App state ────────────────────────────────────────────────────────────── */

typedef struct {
    Gui*                  gui;
    ViewDispatcher*       vd;
    SceneManager*         sm;
    Submenu*              menu;
    View*                 track_view;
    NotificationApp*      notif;
    FuriTimer*            timer;
    const SubGhzDevice*   radio;

    uint32_t freq_hz;
    float    last_rssi;
    uint32_t tick_count;
    bool     hw_on;
} TrackerApp;

/* ── Beep notification sequence ───────────────────────────────────────────── */

static const NotificationMessage _beep_on  = {
    .type = NotificationMessageTypeSoundOn,
    .data.sound = {.frequency = 1200.0f, .volume = 0.5f}};
static const NotificationMessage _beep_wait = {
    .type = NotificationMessageTypeDelay, .data.delay.length = 14};
static const NotificationMessage _beep_off = {.type = NotificationMessageTypeSoundOff};

static const NotificationSequence BEEP = {&_beep_on, &_beep_wait, &_beep_off, NULL};

/* ── Hardware helpers ─────────────────────────────────────────────────────── */

static void hw_start(TrackerApp* app) {
    subghz_devices_reset(app->radio);
    subghz_devices_load_preset(app->radio, FuriHalSubGhzPresetOok650Async, NULL);
    subghz_devices_set_frequency(app->radio, app->freq_hz);
    subghz_devices_set_rx(app->radio);
    app->hw_on = true;
}

static void hw_stop(TrackerApp* app) {
    if(!app->hw_on) return;
    subghz_devices_idle(app->radio);
    subghz_devices_sleep(app->radio);
    app->hw_on = false;
}

/* ── Timer callback ───────────────────────────────────────────────────────── */

static void poll_timer_cb(void* ctx) {
    TrackerApp* app = ctx;
    app->last_rssi = subghz_devices_get_rssi(app->radio);
    app->tick_count++;
    view_dispatcher_send_custom_event(app->vd, EvtTick);
}

/* ── Track view: draw ─────────────────────────────────────────────────────── */

static void track_draw_cb(Canvas* canvas, void* mdl) {
    TrackModel* m = mdl;

    float pct = (m->rssi - RSSI_FLOOR) / (RSSI_CEIL - RSSI_FLOOR);
    if(pct < 0.0f) pct = 0.0f;
    if(pct > 1.0f) pct = 1.0f;

    char buf[40];
    canvas_clear(canvas);

    /* Title */
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str_aligned(canvas, 64, 1, AlignCenter, AlignTop, "RF TRACKER");

    /* Frequency */
    canvas_set_font(canvas, FontSecondary);
    float mhz = (float)m->freq_hz / 1000000.0f;
    snprintf(buf, sizeof(buf), "%.2f MHz", (double)mhz);
    canvas_draw_str_aligned(canvas, 64, 13, AlignCenter, AlignTop, buf);

    /* Bar outline (3..124 wide, 22..37 tall) */
    const uint8_t BX = 3, BY = 22, BW = 122, BH = 15;
    canvas_draw_frame(canvas, BX, BY, BW, BH);

    /* Bar fill */
    int fill = (int)(pct * (float)(BW - 2));
    if(fill > 0)
        canvas_draw_box(canvas, BX + 1, BY + 1, (uint8_t)fill, BH - 2);

    /* Percentage label — white on filled side, black on empty side */
    snprintf(buf, sizeof(buf), "%d%%", (int)(pct * 100.0f));
    if(fill > (BW - 2) / 2)
        canvas_set_color(canvas, ColorWhite);
    canvas_draw_str_aligned(canvas, 64, BY + 4, AlignCenter, AlignTop, buf);
    canvas_set_color(canvas, ColorBlack);

    /* dBm value */
    canvas_set_font(canvas, FontPrimary);
    snprintf(buf, sizeof(buf), "%.1f dBm", (double)m->rssi);
    canvas_draw_str_aligned(canvas, 64, 41, AlignCenter, AlignTop, buf);

    /* Signal-strength label */
    canvas_set_font(canvas, FontSecondary);
    const char* lbl;
    if     (m->rssi > -50.0f) lbl = "[ VERY STRONG ]";
    else if(m->rssi > -65.0f) lbl = "[  STRONG  ]";
    else if(m->rssi > -80.0f) lbl = "[  FAIR  ]";
    else if(m->rssi > -95.0f) lbl = "[  WEAK  ]";
    else                       lbl = "[  NO SIGNAL  ]";
    canvas_draw_str_aligned(canvas, 64, 53, AlignCenter, AlignTop, lbl);

    canvas_draw_str_aligned(canvas, 64, 63, AlignCenter, AlignTop, "[BACK] change freq");
}

/* ── Track view: input ────────────────────────────────────────────────────── */

static bool track_input_cb(InputEvent* ev, void* ctx) {
    TrackerApp* app = ctx;
    if(ev->type == InputTypeShort && ev->key == InputKeyBack) {
        view_dispatcher_send_custom_event(app->vd, EvtBack);
        return true;
    }
    return false;
}

/* ── Scene: FreqMenu ──────────────────────────────────────────────────────── */

static void freq_item_cb(void* ctx, uint32_t idx) {
    TrackerApp* app = ctx;
    view_dispatcher_send_custom_event(app->vd, EvtFreqSel + idx);
}

static void scene_freq_menu_on_enter(void* ctx) {
    TrackerApp* app = ctx;
    submenu_reset(app->menu);
    submenu_set_header(app->menu, "Select Frequency");
    for(size_t i = 0; i < FREQ_COUNT; i++)
        submenu_add_item(app->menu, FREQS[i].label, (uint32_t)i, freq_item_cb, app);
    view_dispatcher_switch_to_view(app->vd, ViewMenu);
}

static bool scene_freq_menu_on_event(void* ctx, SceneManagerEvent ev) {
    TrackerApp* app = ctx;
    if(ev.type == SceneManagerEventTypeCustom) {
        if(ev.event >= EvtFreqSel && ev.event < EvtFreqSel + FREQ_COUNT) {
            app->freq_hz = FREQS[ev.event - EvtFreqSel].hz;
            scene_manager_next_scene(app->sm, SceneTrack);
            return true;
        }
    }
    return false;
}

static void scene_freq_menu_on_exit(void* ctx) {
    TrackerApp* app = ctx;
    submenu_reset(app->menu);
}

/* ── Scene: Track ─────────────────────────────────────────────────────────── */

static void scene_track_on_enter(void* ctx) {
    TrackerApp* app = ctx;
    app->last_rssi  = RSSI_FLOOR;
    app->tick_count = 0;

    with_view_model(
        app->track_view,
        TrackModel* model,
        {
            model->rssi    = RSSI_FLOOR;
            model->freq_hz = app->freq_hz;
        },
        false);

    hw_start(app);
    furi_timer_start(app->timer, POLL_MS);
    view_dispatcher_switch_to_view(app->vd, ViewTrack);
}

static bool scene_track_on_event(void* ctx, SceneManagerEvent ev) {
    TrackerApp* app = ctx;
    if(ev.type != SceneManagerEventTypeCustom) return false;

    if(ev.event == EvtTick) {
        with_view_model(
            app->track_view,
            TrackModel* model,
            {
                model->rssi    = app->last_rssi;
                model->freq_hz = app->freq_hz;
            },
            true);

        /* Beep cadence: faster as signal is stronger */
        uint32_t interval = 0;
        float r = app->last_rssi;
        if     (r > -50.0f) interval = 1;
        else if(r > -65.0f) interval = 3;
        else if(r > -80.0f) interval = 7;

        if(interval && (app->tick_count % interval == 0))
            notification_message(app->notif, &BEEP);
        return true;
    }

    if(ev.event == EvtBack) {
        scene_manager_previous_scene(app->sm);
        return true;
    }
    return false;
}

static void scene_track_on_exit(void* ctx) {
    TrackerApp* app = ctx;
    furi_timer_stop(app->timer);
    hw_stop(app);
}

/* ── Scene handler tables ─────────────────────────────────────────────────── */

static const AppSceneOnEnterCallback ON_ENTER[SceneCount] = {
    [SceneFreqMenu] = scene_freq_menu_on_enter,
    [SceneTrack]    = scene_track_on_enter,
};
static const AppSceneOnEventCallback ON_EVENT[SceneCount] = {
    [SceneFreqMenu] = scene_freq_menu_on_event,
    [SceneTrack]    = scene_track_on_event,
};
static const AppSceneOnExitCallback ON_EXIT[SceneCount] = {
    [SceneFreqMenu] = scene_freq_menu_on_exit,
    [SceneTrack]    = scene_track_on_exit,
};
static const SceneManagerHandlers SM_HANDLERS = {
    .on_enter_handlers = ON_ENTER,
    .on_event_handlers = ON_EVENT,
    .on_exit_handlers  = ON_EXIT,
    .scene_num         = SceneCount,
};

/* ── ViewDispatcher callbacks ─────────────────────────────────────────────── */

static bool vd_nav_cb(void* ctx) {
    TrackerApp* app = ctx;
    return scene_manager_handle_back_event(app->sm);
}

static bool vd_custom_cb(void* ctx, uint32_t event) {
    TrackerApp* app = ctx;
    return scene_manager_handle_custom_event(app->sm, event);
}

/* ── App lifecycle ────────────────────────────────────────────────────────── */

static TrackerApp* tracker_alloc(void) {
    TrackerApp* app = malloc(sizeof(TrackerApp));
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

    /* Submenu */
    app->menu = submenu_alloc();
    view_dispatcher_add_view(app->vd, ViewMenu, submenu_get_view(app->menu));

    /* Track view */
    app->track_view = view_alloc();
    view_set_draw_callback(app->track_view, track_draw_cb);
    view_set_input_callback(app->track_view, track_input_cb);
    view_set_context(app->track_view, app);
    view_allocate_model(app->track_view, ViewModelTypeLockFree, sizeof(TrackModel));
    view_dispatcher_add_view(app->vd, ViewTrack, app->track_view);

    app->timer = furi_timer_alloc(poll_timer_cb, FuriTimerTypePeriodic, app);

    view_dispatcher_attach_to_gui(app->vd, app->gui, ViewDispatcherTypeFullscreen);
    return app;
}

static void tracker_free(TrackerApp* app) {
    furi_timer_stop(app->timer);
    furi_timer_free(app->timer);

    view_dispatcher_remove_view(app->vd, ViewMenu);
    view_dispatcher_remove_view(app->vd, ViewTrack);
    submenu_free(app->menu);
    view_free(app->track_view);

    scene_manager_free(app->sm);
    view_dispatcher_free(app->vd);

    subghz_devices_end(app->radio);
    subghz_devices_deinit();

    furi_record_close(RECORD_GUI);
    furi_record_close(RECORD_NOTIFICATION);
    free(app);
}

/* ── Entry point ──────────────────────────────────────────────────────────── */

int32_t rf_tracker_app(void* p) {
    UNUSED(p);
    TrackerApp* app = tracker_alloc();
    scene_manager_next_scene(app->sm, SceneFreqMenu);
    view_dispatcher_run(app->vd);
    hw_stop(app);
    tracker_free(app);
    return 0;
}
