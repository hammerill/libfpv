/*
 * examples/vita/bench.c - how much of a PS Vita's CPU libfpv takes.
 *
 * Headless like examples/minimal.c, on a world like a game's: a ground mesh
 * of 64 x 64 cells (8192 triangles) with hills, 5 m/s of wind, an armed
 * drone flying 2 m above the ground. It times the simulation (fpv_step, all
 * its inner loop steps) and the motor sound (fpv_audio_read) at 333 and
 * 444 MHz, on a thread of its own on one core, as a game runs them. The
 * results show in a dialog and go to ux0:data/libfpv-bench/results.txt.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later OR MIT
 */
#include <math.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <psp2/io/stat.h>
#include <psp2/kernel/clib.h>
#include <psp2/kernel/cpu.h>
#include <psp2/kernel/processmgr.h>
#include <psp2/kernel/threadmgr.h>
#include <psp2/message_dialog.h>
#include <psp2/power.h>
#include <vitaGL.h>

#include "libfpv.h"

unsigned int _newlib_heap_size_user = 192 * 1024 * 1024;

#define DATA_DIR "ux0:data/libfpv-bench"
#define FRAMES 600 /* 10 s of host frames at 60 Hz, per clock */

#ifndef BENCH_LOOP_HZ
#define BENCH_LOOP_HZ 8000
#endif

static char g_report[2048];
static volatile int g_done = 0;
static volatile int g_progress = 0; /* percent */

static void report(const char *fmt, ...) {
    size_t n = strlen(g_report);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(g_report + n, sizeof(g_report) - n, fmt, ap);
    va_end(ap);
}

static double now_us(void) { return (double)sceKernelGetProcessTimeWide(); }

static void log_cb(void *user, fpv_log_level level, const char *msg) {
    (void)user;
    if (level >= FPV_LOG_WARN) sceClibPrintf("[libfpv] %s\n", msg);
}

/* 64 x 64 cells over 128 m, gentle hills */
#define CELLS 64
static float g_pos[(CELLS + 1) * (CELLS + 1) * 3];
static uint32_t g_idx[CELLS * CELLS * 6];

static float ground_height(float x, float z) { return 1.5f * sinf(x * 0.11f) * cosf(z * 0.07f); }

static void load_world(void) {
    int v = 0, t = 0;
    for (int j = 0; j <= CELLS; j++)
        for (int i = 0; i <= CELLS; i++) {
            float x = -64.0f + 2.0f * i, z = -64.0f + 2.0f * j;
            g_pos[v++] = x;
            g_pos[v++] = ground_height(x, z);
            g_pos[v++] = z;
        }
    for (int j = 0; j < CELLS; j++)
        for (int i = 0; i < CELLS; i++) {
            uint32_t a = j * (CELLS + 1) + i, b = a + 1, c = a + CELLS + 1, d = c + 1;
            g_idx[t++] = a, g_idx[t++] = c, g_idx[t++] = b;
            g_idx[t++] = b, g_idx[t++] = c, g_idx[t++] = d;
        }
    fpv_mesh mesh;
    memset(&mesh, 0, sizeof(mesh));
    mesh.positions = g_pos;
    mesh.vertex_count = (CELLS + 1) * (CELLS + 1);
    mesh.indices = g_idx;
    mesh.triangle_count = CELLS * CELLS * 2;
    fpv_static_surfaces_load(&mesh, 1);

    fpv_wind wind;
    fpv_wind_defaults(&wind);
    wind.velocity[0] = 5.0f;
    fpv_wind_set(&wind);
}

/* AETR + AUX1..: hold 2 m above the ground on the throttle, arm on AUX1 */
static float g_ch[8] = {0, 0, -1, 0, -1, -1, -1, -1};
static float g_lastHeight = 0;

static void fly(fpv_drone *drone, fpv_frame *frame, int frames) {
    const float dt = 1.0f / 60.0f;
    for (int i = 0; i < frames; i++) {
        float h = frame->position[1] - ground_height(frame->position[0], frame->position[2]);
        float climb = (frame->position[1] - g_lastHeight) / dt;
        g_lastHeight = frame->position[1];
        if (g_ch[4] > 0) {
            float thr = -0.35f + 0.15f * (2.0f - h) - 0.1f * climb;
            g_ch[2] = thr < -1 ? -1 : thr > 0.6f ? 0.6f : thr;
        }
        fpv_input_set_channels(g_ch, 8);
        fpv_step(dt);
        fpv_drone_tick(drone, dt, frame);
    }
}

static void run_clock(fpv_drone *drone, fpv_frame *frame, int mhz, int pass, int passes) {
    scePowerSetArmClockFrequency(mhz);
    sceKernelDelayThread(200 * 1000);
    int actual = scePowerGetArmClockFrequency();

    /* the simulation: one host frame = 1/60 s of simulated time */
    double worst = 0, total = 0;
    for (int i = 0; i < FRAMES; i++) {
        double t0 = now_us();
        fly(drone, frame, 1);
        double us = now_us() - t0;
        total += us;
        if (us > worst) worst = us;
        g_progress = (pass * 100 + (i * 70) / FRAMES) / passes;
    }
    double perFrame = total / FRAMES;
    /* a share of one core: the time of 1/60 s simulated, over 1/60 s */
    report("ARM %d MHz\n", actual);
    report(" sim: %.0f us/ms simulated (%.0f%% of a core), worst frame %.1f ms\n", perFrame * 60 / 1000.0,
           perFrame * 60 / 10000.0, worst / 1000.0);
    report("  %s, h %.1f m\n", (frame->flags & FPV_DRONE_ARMED) ? "armed" : "NOT ARMED",
           frame->position[1] - ground_height(frame->position[0], frame->position[2]));

    /* the motor sound, 1/60 s blocks as a game's audio callback reads them */
    static float buf[800 * 2];
    const uint32_t rates[] = {44100, 32000, 22050};
    for (int r = 0; r < 3; r++) {
        uint32_t block = rates[r] / 60;
        fpv_audio_configure(rates[r], 2);
        fpv_audio_read(buf, block); /* settle */
        double t0 = now_us();
        for (int i = 0; i < 120; i++) {
            if (i % 20 == 0) fly(drone, frame, 1); /* fresh rpm, as in flight */
            fpv_audio_read(buf, block);
        }
        double us = (now_us() - t0) / 120;
        report(" synth %u Hz: %.0f us/block (%.0f%% of a core)\n", rates[r], us, us * 60 / 10000.0);
        g_progress = (pass * 100 + 70 + r * 10) / passes;
    }
}

static void *bench_thread(void *arg) {
    (void)arg;
    /* as libfpv's simulation thread: its own core */
    sceKernelChangeThreadCpuAffinityMask(sceKernelGetThreadId(), SCE_KERNEL_CPU_MASK_USER_1);

    fpv_global_config cfg;
    fpv_global_config_defaults(&cfg);
    cfg.data_dir = DATA_DIR;
    cfg.coords = fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1.0f);
    cfg.timing = FPV_TIMING_MANUAL;
    cfg.flags = FPV_INIT_NO_DEVICE_INPUT | FPV_INIT_NO_CONFIGURATOR;
    cfg.log = log_cb;
    if (fpv_global_init(&cfg) != FPV_OK) {
        report("fpv_global_init failed: %s\n", fpv_last_error());
        g_done = 1;
        return NULL;
    }
    load_world();
    fpv_drone *drone;
    if (fpv_drone_create(NULL, &drone) != FPV_OK) {
        report("fpv_drone_create failed: %s\n", fpv_last_error());
        g_done = 1;
        return NULL;
    }
    float start[3] = {0, ground_height(0, 0) + 0.2f, 0};
    fpv_drone_reset(drone, start, NULL);
    fpv_audio_set_volume(1.0f);

    report("libfpv %s, inner loop %d Hz\n", LIBFPV_VERSION_STRING, BENCH_LOOP_HZ);
    fpv_frame frame;
    memset(&frame, 0, sizeof(frame));
    frame.struct_size = sizeof(frame);
    scePowerSetArmClockFrequency(444);
    fly(drone, &frame, 60); /* boot */
    g_ch[4] = 1.0f;         /* arm */
    fly(drone, &frame, 30);
    fly(drone, &frame, 180); /* climb to 2 m */

    run_clock(drone, &frame, 333, 0, 2);
    run_clock(drone, &frame, 444, 1, 2);

    fpv_drone_delete(drone);
    fpv_global_terminate();

    FILE *f = fopen(DATA_DIR "/results.txt", "w");
    if (f) {
        fputs(g_report, f);
        fclose(f);
        report("(saved to " DATA_DIR "/results.txt)");
    }
    g_progress = 100;
    g_done = 1;
    return NULL;
}

static void draw_dialog_frame(void) {
    glClearColor(0.08f, 0.08f, 0.1f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    vglSwapBuffers(GL_TRUE); /* with the common dialog on top */
}

int main(void) {
    sceIoMkdir(DATA_DIR, 0777);
    vglInit(0x800000);

    /* the benchmark on its own thread and core; a progress bar meanwhile */
    pthread_t th;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 1024 * 1024);
    pthread_create(&th, &attr, bench_thread, NULL);

    SceMsgDialogParam param;
    SceMsgDialogProgressBarParam bar;
    sceMsgDialogParamInit(&param);
    memset(&bar, 0, sizeof(bar));
    bar.barType = SCE_MSG_DIALOG_PROGRESSBAR_TYPE_PERCENTAGE;
    bar.msg = (const SceChar8 *)"libfpv benchmark: about a minute. Leave the console alone.";
    param.mode = SCE_MSG_DIALOG_MODE_PROGRESS_BAR;
    param.progBarParam = &bar;
    sceMsgDialogInit(&param);
    while (!g_done) {
        sceMsgDialogProgressBarSetValue(SCE_MSG_DIALOG_PROGRESSBAR_TARGET_BAR_DEFAULT, g_progress);
        draw_dialog_frame();
    }
    pthread_join(th, NULL);
    sceMsgDialogClose();
    while (sceMsgDialogGetStatus() != SCE_COMMON_DIALOG_STATUS_FINISHED) draw_dialog_frame();
    sceMsgDialogTerm();

    sceClibPrintf("%s\n", g_report);
    SceMsgDialogUserMessageParam msg;
    memset(&msg, 0, sizeof(msg));
    msg.msg = (const SceChar8 *)g_report;
    msg.buttonType = SCE_MSG_DIALOG_BUTTON_TYPE_OK;
    sceMsgDialogParamInit(&param);
    param.mode = SCE_MSG_DIALOG_MODE_USER_MSG;
    param.userMsgParam = &msg;
    sceMsgDialogInit(&param);
    while (sceMsgDialogGetStatus() != SCE_COMMON_DIALOG_STATUS_FINISHED) draw_dialog_frame();
    sceMsgDialogTerm();

    sceKernelExitProcess(0);
    return 0;
}
