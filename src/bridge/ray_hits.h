// libfpv-bridge: libfpv's rays answered from the game's (FPV_BRIDGE_TICK's
// fpv_bridge_ray_hit entries). Plain C without the platform or libfpv calls,
// so tests/test_bridge_gaps.cpp flies through it on every platform.
//
// A game's ray says two things: there is a surface at its hit, and there is
// none before it. A hit stands for the surface around it (libfpv asks between
// the game's rays, and a frame later), but the wall beside a window must not
// close the window. When in doubt, there is a gap.
//
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "libfpv_bridge.h"

#define RAY_HITS_MAX 256
// The farthest a hit ever reaches (m). The ground reaches this far, and so does
// everything from a game that sends no free paths.
#define RAY_HIT_RADIUS 1.5f
// Any other surface reaches RADIUS_CLOSE, plus RADIUS_PER_M for each metre
// between the asker and the surface (the game's rays spread the same way),
// plus how far the drone moved along the surface since the game cast them.
#define RAY_HIT_RADIUS_CLOSE 0.35f
#define RAY_HIT_RADIUS_PER_M 0.25f
#define RAY_HIT_GROUND_UP 0.7f  // normals at least this much up are ground
// A path must go on this far (m) behind a hit's plane to prove a gap in it:
// the ground isn't flat, and a surface's own hits lie on it.
#define RAY_PATH_BEHIND 0.05f

typedef struct ray_hits {
    fpv_bridge_ray_hit hits[RAY_HITS_MAX];
    uint32_t hit_count;
    struct { float from[3], to[3]; } paths[RAY_HITS_MAX / 2];  // where the game's rays met nothing
    uint32_t path_count;
    float units;  // host units per metre
    float up[3];
} ray_hits;

static inline float ray_dot(const float *a, const float *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

static inline float ray_dist2(const float *a, const float *b) {
    float d[3] = {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
    return ray_dot(d, d);
}

// Takes a tick's entries (`entries` may be unaligned), at most RAY_HITS_MAX.
// `up`: the game's up axis, a unit vector.
static inline void ray_hits_set(ray_hits *r, const void *entries, uint32_t count, float units_per_meter,
                                const float up[3]) {
    r->hit_count = r->path_count = 0;
    r->units = units_per_meter > 0 ? units_per_meter : 1.0f;
    memcpy(r->up, up, sizeof r->up);
    if (count > RAY_HITS_MAX) count = RAY_HITS_MAX;
    float from[3];
    int have_from = 0;
    for (uint32_t i = 0; i < count; i++) {
        fpv_bridge_ray_hit h;
        memcpy(&h, (const char *)entries + i * sizeof h, sizeof h);
        float len = sqrtf(ray_dot(h.normal, h.normal));
        if (len > 1e-6f) {
            for (int k = 0; k < 3; k++) h.normal[k] /= len;
            r->hits[r->hit_count++] = h;
            have_from = 0;
        } else if (!have_from) {
            memcpy(from, h.point, sizeof from);
            have_from = 1;
        } else {
            memcpy(r->paths[r->path_count].from, from, sizeof from);
            memcpy(r->paths[r->path_count].to, h.point, sizeof h.point);
            r->path_count++;
            have_from = 0;
        }
    }
}

// Whether the surface hit at `h` also is at `at`, on its plane, `t` from `origin`.
static inline int ray_hit_reaches(const ray_hits *r, const fpv_bridge_ray_hit *h, const float at[3],
                                  const float origin[3], float t) {
    const float own = ray_dist2(at, h->point), widest = RAY_HIT_RADIUS * r->units;
    if (own > widest * widest) return 0;
    if (!r->path_count) return 1;  // a game that sends only hits
    if (ray_dot(h->normal, r->up) < RAY_HIT_GROUND_UP) {
        // the newest path starts where the drone was for the game's rays
        const float *was = r->paths[r->path_count - 1].from;
        float moved[3] = {origin[0] - was[0], origin[1] - was[1], origin[2] - was[2]};
        float off = ray_dot(moved, h->normal);
        float along2 = ray_dot(moved, moved) - off * off;
        float reach = RAY_HIT_RADIUS_CLOSE * r->units + RAY_HIT_RADIUS_PER_M * t + (along2 > 0 ? sqrtf(along2) : 0);
        if (own > reach * reach) return 0;
    }
    // A path through the plane, nearer than the hit: the surface ended before.
    for (uint32_t i = 0; i < r->path_count; i++) {
        const float *a = r->paths[i].from, *b = r->paths[i].to;
        float ra[3] = {a[0] - h->point[0], a[1] - h->point[1], a[2] - h->point[2]};
        float rb[3] = {b[0] - h->point[0], b[1] - h->point[1], b[2] - h->point[2]};
        float ha = ray_dot(ra, h->normal), hb = ray_dot(rb, h->normal);
        if (ha <= 0 || hb > -RAY_PATH_BEHIND * r->units) continue;
        float s = ha / (ha - hb);
        float through[3] = {a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, a[2] + (b[2] - a[2]) * s};
        if (ray_dist2(at, through) < own) return 0;
    }
    return 1;
}

// One ray of libfpv's (`direction` is a unit vector): the nearest surface it meets.
static inline int ray_hits_cast(const ray_hits *r, const float origin[3], const float direction[3],
                                float max_distance, fpv_raycast_hit *out_hit) {
    float best = max_distance;
    int found = 0;
    for (uint32_t i = 0; i < r->hit_count; i++) {
        const fpv_bridge_ray_hit *h = &r->hits[i];
        float denom = ray_dot(direction, h->normal);
        if (denom >= -1e-4f) continue;  // parallel or from behind
        float rel[3] = {h->point[0] - origin[0], h->point[1] - origin[1], h->point[2] - origin[2]};
        float t = ray_dot(rel, h->normal) / denom;
        if (t < 0 || t > best) continue;
        float at[3] = {origin[0] + direction[0] * t, origin[1] + direction[1] * t, origin[2] + direction[2] * t};
        if (!ray_hit_reaches(r, h, at, origin, t)) continue;
        best = t;
        found = 1;
        out_hit->distance = t;
        memcpy(out_hit->normal, h->normal, sizeof h->normal);
        out_hit->material = 0;
        out_hit->object_id = 0;
    }
    return found;
}
