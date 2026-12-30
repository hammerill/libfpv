// libfpv - fpv_drone_tick: interpolated pose, cameras and everything else
// the host needs for one rendered frame.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include <algorithm>
#include <cmath>
#include <cstring>

#include "lib.h"
#include "world/drone_shape.h"
#include "util/log.h"

namespace fpv {

void updatePresentation(const fpv_frame &f, Vec3 dronePos, Vec3 droneVel, Quat droneRot, Vec3 wind,
                        bool beeperSwitch, AudioParams *out);  // api_present.cpp

static_assert(FPV_INPUT_CHANNEL_COUNT == kChannelCount && FPV_CHANNEL_COUNT <= kChannelCount,
              "the public channels are the first of the input channels");


constexpr float kWallThickness = 0.5f;   // m: hits closer than this after one are the same wall
constexpr float kEchoRange = 40.0f;      // m: surfaces farther away make no echo worth hearing
constexpr float kRadioJitter = 0.05f;    // of the -1..1 range: a pot's or switch's noise
constexpr double kRadioActiveSeconds = 3.0;
// The ground hold after the overlay's Respawn: a ray down from this far above
// the spawn point to this far below it must hit, for this long at most (s).
constexpr float kGroundHoldAbove = 0.5f;
constexpr float kGroundHoldBelow = 0.5f;
constexpr double kGroundHoldMax = 10.0;

// After the explosion the camera and the transmitter are gone: the goggles
// show only static, with no OSD, until repaired. The warhead state before
// that is Betaflight's custom message 1 element (Flight::step).
static void clearOsd(uint8_t *osd, int cols, int rows) {
    for (int r = 0; r < rows; r++) std::memset(osd + r * FPV_OSD_MAX_COLS, ' ', cols);
}

// Betaflight's font: the stick overlay's centre sprite, a small dot
constexpr uint8_t kAimDotGlyph = 0x09;

// The warhead's own OSD over Betaflight's, drawn whatever the OSD disable
// switch: a live warhead hides the crosshairs and the artificial horizon
// (Betaflight, patch 0016) and gets an aiming dot in the centre, where the
// crosshairs' centre sits by default; a lit fuse clears the OSD for
// "!...BOOM...!" in the middle, like Betaflight's own "ARMED" screen;
// after the blast the feed is gone, OSD and all.
// osd: the canvas, cols wide in rows of FPV_OSD_MAX_COLS; rows: those shown.
static void warheadOsd(uint8_t *osd, int cols, int rows, WarheadState state) {
    if (state == WarheadState::Detonated) {
        clearOsd(osd, cols, rows);
    } else if (state == WarheadState::Igniting) {
        clearOsd(osd, cols, rows);
        static const char kBoom[] = "!...BOOM...!";
        int n = (int)sizeof(kBoom) - 1;
        int row = rows / 2, col = cols / 2 - n / 2;  // as osdShowArmed()
        std::memcpy(osd + row * FPV_OSD_MAX_COLS + col, kBoom, n);
    } else if (state == WarheadState::Armed) {
        // the crosshairs' centre: row 7 of 16, 6 of NTSC's 13, 9 of HD's 20;
        // column 14 of 30, 26 of HD's 53 (the OSD renderer draws it half a
        // row down on HD, as it does the crosshairs: osd.cpp, hdGlyphDrop)
        osd[((rows - 1) / 2) * FPV_OSD_MAX_COLS + (cols - 1) / 2] = kAimDotGlyph;
    }
}

void setOsdCanvas(fpv_frame &f, const uint8_t *canvas, int cols, int rows) {
    cols = std::clamp(cols, FPV_OSD_COLS, FPV_OSD_MAX_COLS);
    rows = std::clamp(rows, 1, FPV_OSD_MAX_ROWS);
    f.osd_canvas_cols = (uint32_t)cols;
    f.osd_canvas_rows = (uint32_t)rows;
    if (canvas) {
        std::memcpy(f.osd_canvas, canvas, sizeof(f.osd_canvas));
    } else {
        std::memset(f.osd_canvas, 0, sizeof(f.osd_canvas));
        for (int r = 0; r < rows; r++) std::memset(f.osd_canvas + r * FPV_OSD_MAX_COLS, ' ', cols);
    }
    for (int r = 0; r < FPV_OSD_ROWS; r++)
        std::memcpy(f.osd + r * FPV_OSD_COLS, f.osd_canvas + r * FPV_OSD_MAX_COLS, FPV_OSD_COLS);
}

static void put3(float out[3], Vec3 v) {
    out[0] = v.x;
    out[1] = v.y;
    out[2] = v.z;
}
static void put4(float out[4], Quat q) {
    out[0] = q.x;
    out[1] = q.y;
    out[2] = q.z;
    out[3] = q.w;
}

// Builds a host-convention camera from internal position and look vectors.
void makeCamera(fpv_camera &c, Vec3 pos, Vec3 fwd, Vec3 up, float fovY, float aspect, float nearM) {
    const CoordConverter &cv = lib().conv;
    fwd = normalize(fwd, {0, 0, 1});
    Quat qi = lookRotation(fwd, up);
    Vec3 u = rotate(qi, {0, 1, 0});
    Vec3 r = rotate(qi, {1, 0, 0});
    put3(c.position, cv.posToHost(pos));
    put4(c.rotation, cv.rotToHost(qi));
    put3(c.forward, cv.dirToHost(fwd));
    put3(c.up, cv.dirToHost(u));
    put3(c.right, cv.dirToHost(r));
    c.fov_y_degrees = fovY;
    c.aspect_hint = aspect;
    c.near_plane = cv.lenToHost(nearM);
    c.distortion_k1 = c.distortion_k2 = 0;
    c.distortion_zoom = 1;
}

// Host raycast callback -> temporary collision planes around the drone.
void refreshRaycastProxies(const FlightSnapshot &s) {
    Lib &L = lib();
    if (!L.hasHostRaycast() || !s.active) return;
    const CoordConverter &cv = L.conv;
    const double now = L.server->simTime(), lead = L.frameStamp - now;
    std::vector<ProxyMove> moves;
    float reach = std::max(2.0f, length(s.vel) * 0.3f);
    static const Vec3 dirs[] = {{1, 0, 0},  {-1, 0, 0}, {0, 1, 0},   {0, -1, 0},  {0, 0, 1},  {0, 0, -1},
                                {1, 1, 1},  {1, 1, -1}, {1, -1, 1},  {1, -1, -1}, {-1, 1, 1}, {-1, 1, -1},
                                {-1, -1, 1}, {-1, -1, -1}};
    std::vector<Contact> planes;
    // Every ray's free stretch (from its origin to its hit, or its whole
    // range), for the planes' cuts; and the pose each plane is in.
    struct Free {
        Vec3 o, d;
        float len;
        int plane;  // the plane it found, or -1
    };
    std::vector<Free> free;
    std::vector<RigidTransform> planePose;  // for planes on movers: the hit pose
    // One ray of the host's; a hit inside a portal's opening goes on from
    // the linked one, and what it finds there is brought back to this side
    // (where it seems to be, seen through the opening).
    auto cast = [&](Vec3 from, float range, Vec3 d) {
        d = normalize(d);
        size_t freeAt = free.size();
        free.push_back({from, d, range, -1});
        Vec3 o = from;
        float left = range, travelled = 0;
        PortalTransform back{Quat{}, {}, {}};  // from the far side to the drone's
        bool through = false;
        for (int hop = 0; hop < 3 && left > 0; hop++) {
            float oh[3], dh[3];
            put3(oh, cv.posToHost(o));
            put3(dh, cv.dirToHost(d));
            fpv_raycast_hit_ex hx;
            if (!L.hostRay(oh, dh, cv.lenToHost(left), hx)) return;
            const fpv_raycast_hit &hit = hx.hit;
            float t = cv.lenToInternal(hit.distance);
            if (!(t >= 0) || t > left) return;
            Vec3 at = o + d * t;
            // what it saw past a portal is no free space on this side
            if (hop == 0) free[freeAt].len = t;
            int hole = L.portals.empty() ? -1 : portalHoleAt(L.portals, at);
            if (hole >= 0) {
                const PortalLink &link = L.portals[hole / 2];
                const Portal &in = link.side(hole & 1), &out = link.side(1 - (hole & 1));
                // only entering from the front of the opening
                if (dot(d, rotate(in.rot, Vec3{0, 0, 1})) < 0) {
                    PortalTransform x = portalTransform(in, out), inv = portalTransform(out, in);
                    // through the surface point on the ray, then on from just past the far opening
                    Vec3 l = in.toLocal(o);
                    Vec3 dl = rotate(conj(in.rot), d);
                    float tc = dl.z < -1e-6f ? -l.z / dl.z : t;  // where the ray meets the surface
                    tc = std::clamp(tc, 0.0f, left);
                    Vec3 cross = o + d * tc;
                    back = through ? PortalTransform{normalize(back.rot * inv.rot), inv.fromPos, back.point(inv.toPos)}
                                   : inv;
                    through = true;
                    o = x.point(cross) + x.dir(d) * 0.002f;
                    d = x.dir(d);
                    travelled += tc;
                    left -= tc;
                    continue;
                }
            }
            Contact c;
            Vec3 n = normalize(cv.dirToInternal({hit.normal[0], hit.normal[1], hit.normal[2]}), -d);
            if (dot(n, d) > 0) n = -n;
            c.point = through ? back.point(at) : at;
            c.normal = through ? back.dir(n) : n;
            c.material = hit.material;
            c.objectId = hit.object_id;
            c.throughPortal = through;
            RigidTransform pose{{}, Quat{}};
            // on something that moves: the plane in its frame, as it is drawn
            // this frame (seen through a portal, it stays where it seems)
            if ((hx.flags & FPV_RAYCAST_HIT_POSE) && hit.object_id && !through) {
                const float *hp = hx.object_position, *hr = hx.object_rotation;
                pose = {cv.posToInternal({hp[0], hp[1], hp[2]}),
                        normalize(cv.rotToInternal({hr[0], hr[1], hr[2], hr[3]}))};
                Quat inv = conj(pose.rot);
                c.mover = hit.object_id;
                c.localPoint = rotate(inv, c.point - pose.pos);
                c.localNormal = rotate(inv, c.normal);
                if (std::none_of(moves.begin(), moves.end(), [&](const ProxyMove &m) { return m.key == c.mover; }))
                    moves.push_back({c.mover, pose, now, lead});
            }
            if (hop == 0) free[freeAt].plane = (int)planes.size();
            planes.push_back(c);
            planePose.push_back(pose);
            (void)travelled;
            return;
        }
    };
    for (Vec3 d : dirs) cast(s.pos, reach, d);
    if (length2(s.vel) > 0.25f) cast(s.pos, reach, s.vel);
    // Near a surface, the drone's own spheres probe it too: down and around
    // from each, a short way. A plane from the centre's rays stands for the
    // surface only near where the ray hit; under an arm, on a curved car
    // roof, it was centimetres off (D41). Their free stretches also cut the
    // centre's planes back to where they are right.
    {
        const DronePreset &preset = currentPreset();
        static std::vector<ShapeSphere> shape;  // under lib().mutex; not thread_local (api.cpp, t_lastError)
        buildDroneShape(preset, shape);
        float extent = 0;
        for (const ShapeSphere &sp : shape)
            if (!sp.fine) extent = std::max(extent, length(sp.local) + sp.radius);
        bool close = false;
        for (const Free &f : free)
            if (f.plane >= 0 && f.len < extent + 0.15f) close = true;
        if (close) {
            Vec3 up = rotate(s.rot, {0, 1, 0});
            const float range = 0.12f + length(s.vel) * 0.05f;
            const Vec3 around[] = {{0, -1, 0}, {1, 0, 0}, {-1, 0, 0}, {0, 0, 1}, {0, 0, -1}, {0, 1, 0}};
            for (const ShapeSphere &sp : shape) {
                if (sp.fine || length(sp.local) < 0.01f) continue;  // the centre's own rays cover the body
                Vec3 c = s.pos + rotate(s.rot, sp.local);
                for (Vec3 d : around) cast(c, sp.radius + range, d);
                if (up.y < 0.94f) cast(c, sp.radius + range, -up);  // tilted: its own down too
            }
        }
    }
    // The cuts: where a ray passed through a plane (more than 1 cm before
    // its own end) into the side the plane calls solid, the nearest few to
    // the plane's hit point, kept in the plane's frame.
    for (size_t i = 0; i < planes.size(); i++) {
        Contact &p = planes[i];
        if (p.throughPortal) continue;
        struct Cut {
            Vec3 at;
            float d2;
        };
        Cut cuts[Contact::kMaxCuts];
        int n = 0;
        for (const Free &f : free) {
            if (f.plane == (int)i) continue;
            float into = dot(f.d, p.normal);
            if (into > -1e-4f) continue;
            float above = dot(f.o - p.point, p.normal);
            Vec3 at;
            if (above <= 0) {
                if (above > -0.002f) continue;
                at = f.o - p.normal * above;  // the ray starts in what it calls solid: a sphere is there
            } else {
                float t = above / -into;
                if (t >= f.len - 0.01f) continue;
                at = f.o + f.d * t;
            }
            float d2 = length2(at - p.point);
            if (d2 > 0.75f * 0.75f) continue;
            if (n < Contact::kMaxCuts) {
                cuts[n++] = {at, d2};
            } else {
                int far = 0;
                for (int k = 1; k < n; k++)
                    if (cuts[k].d2 > cuts[far].d2) far = k;
                if (d2 < cuts[far].d2) cuts[far] = {at, d2};
            }
        }
        p.cutCount = (uint8_t)n;
        Quat inv = conj(planePose[i].rot);
        for (int k = 0; k < n; k++)
            p.cuts[k] = p.mover ? rotate(inv, cuts[k].at - planePose[i].pos) : cuts[k].at;
    }
    if (s.cargoHanging) {
        // the cargo on its line collides on its own, maybe metres away
        float cargoReach = std::max(1.5f, length(s.cargoVel) * 0.3f);
        for (Vec3 d : dirs) cast(s.cargoPos, cargoReach, d);
        if (length2(s.cargoVel) > 0.25f) cast(s.cargoPos, cargoReach, s.cargoVel);
    }
    L.server->worldSetProxyPlanes(planes, moves);
    L.world.setProxyPlanes(std::move(planes), moves);
}

// The video link's obstruction through the host raycast (D34). The
// simulation probes its own collision world, but a game whose world is only
// reachable through fpv_world_set_raycast_callback (its own physics, too big
// to hand over) would otherwise leave every building out of the link. The
// same seven rays as Flight::updateVideo, one per call: the direct ray from
// both ends, then four paths through the first Fresnel zone's edge.
static void refreshVideoProbe(const FlightSnapshot &s) {
    Lib &L = lib();
    Lib::HostVideoProbe &v = L.hostVideoProbe;
    if (!L.hasHostRaycast() || !s.active) {
        if (v.on) L.server->setHostObstruction({});
        v = Lib::HostVideoProbe{};
        return;
    }
    const CoordConverter &cv = L.conv;
    Vec3 rx = L.linkPilotPos() + Vec3{0, kVideoRxHeight, 0};
    Vec3 d = s.pos - rx;
    float dist = length(d);
    uint32_t slot = v.slot++ % 7;
    if (dist < 1.0f) {
        if (slot == 6) {
            L.server->setHostObstruction({0.0f, 10.0f, 0.0f});
            v.on = true;
        }
        return;
    }
    // From a to b; `skip` metres at a's end are left out (the pilot's own
    // body, his car: the goggles' antennas sit on his head).
    auto blocked = [&](Vec3 a, Vec3 b, float skip, float *tHit) {
        Vec3 ab = b - a;
        float len = length(ab);
        if (len < skip + 0.3f) return false;
        Vec3 u = ab / len;
        float oh[3], dh[3];
        put3(oh, cv.posToHost(a + u * skip));
        put3(dh, cv.dirToHost(u));
        fpv_raycast_hit_ex hx;
        if (!L.hostRay(oh, dh, cv.lenToHost(len - skip - 0.15f), hx)) return false;
        const fpv_raycast_hit &hit = hx.hit;
        float t = cv.lenToInternal(hit.distance);
        if (!(t >= 0) || t > len - skip) return false;
        if (tHit) *tHit = t + skip;
        return true;
    };
    constexpr float kPilotSkip = 0.6f;
    Vec3 u = d / dist;
    if (slot == 0) {
        v.centre = blocked(rx, s.pos, kPilotSkip, &v.tNear);
        v.offsets = 0;
    } else if (slot == 1) {
        if (!v.centre || !blocked(s.pos, rx, 0.0f, &v.tFar)) v.tFar = 0;
    } else if (slot <= 5) {
        Vec3 a = normalize(cross(u, {0, 1, 0}), {1, 0, 0});
        Vec3 b = cross(a, u);
        float r1 = std::sqrt(kVideoWavelength * dist * 0.25f);  // first Fresnel zone at the middle
        Vec3 off = (slot == 2 ? a : slot == 3 ? -a : slot == 4 ? b : -b) * (0.6f * r1);
        Vec3 mid = (rx + s.pos) * 0.5f + off;
        if (blocked(rx, mid, kPilotSkip, nullptr) || blocked(mid, s.pos, 0.0f, nullptr)) v.offsets++;
    } else {
        float depth = v.centre ? std::max(0.0f, dist - v.tNear - v.tFar) : 0.0f;
        float loss, k;
        videoObstruction(v.centre, v.offsets, depth, loss, k);
        // and the RC link's, at its band (D36)
        float rc = rcObstructionDb(rcLinkMode(L.settings.rcLinkMode).band, v.centre, v.offsets, depth);
        L.server->setHostObstruction({loss, k, rc});
        v.on = true;
    }
}

// A ray against the drone's own collision world (static surfaces, objects)
// and the game's raycast, whichever is nearer. Host thread.
static bool worldRay(double simTime, Vec3 o, Vec3 d, float maxDist, float &t, Vec3 &n) {
    Lib &L = lib();
    const CoordConverter &cv = L.conv;
    bool any = false;
    {
        std::lock_guard<std::mutex> lock(L.world.mutex());
        uint8_t mat;
        uint32_t obj;
        float wt;
        Vec3 wn;
        if (L.world.raycast(o, d, maxDist, simTime, wt, wn, mat, obj)) {
            any = true;
            t = wt;
            n = wn;
            maxDist = wt;
        }
    }
    if (L.hasHostRaycast()) {
        float oh[3], dh[3];
        put3(oh, cv.posToHost(o));
        put3(dh, cv.dirToHost(d));
        fpv_raycast_hit_ex hx;
        const fpv_raycast_hit &hit = hx.hit;
        if (L.hostRay(oh, dh, cv.lenToHost(maxDist), hx)) {
            float ht = cv.lenToInternal(hit.distance);
            if (ht >= 0 && ht <= maxDist) {
                any = true;
                t = ht;
                n = normalize(cv.dirToInternal({hit.normal[0], hit.normal[1], hit.normal[2]}), -d);
            }
        }
    }
    return any;
}

// --- the virtual pilot, "Keep the pilot in range" (D67) -----------------------

constexpr float kLinkPilotDepth = 50.0f;    // m under the drone at most: right overhead the antennas are weak
constexpr double kLinkPilotCooldown = 1.0;  // s between two moves
constexpr double kLinkPilotCheck = 1.0;     // s between two looks at the real pilot's links
constexpr float kLinkPilotMarginDb = 10.0f; // what they need to spare...
constexpr int kLinkPilotChecks = 2;         // ...this many times in a row
// s without a packet: Betaflight disarms after 1.5 s of it by default
constexpr float kLinkPilotRcGap = 0.2f;

void applyHome() {
    Lib &L = lib();
    Lib::HomePoint &h = L.home;
    bool set = true;
    Vec3 pos;
    if (L.linkPilot.on) pos = L.linkPilotPos();
    else if (h.set) pos = h.pos;
    else if (h.sentSet && h.wasArmed) pos = h.armedAt;  // Betaflight takes its own only when it arms
    else set = false;
    if (set == h.sentSet && (!set || length2(pos - h.sentPos) == 0)) return;
    h.sentSet = set;
    h.sentPos = pos;
    L.server->setHome(set, pos);
}

static void placeLinkPilot(bool away, Vec3 pos, double simTime) {
    Lib &L = lib();
    L.linkPilot.away = away;
    L.linkPilot.pos = pos;
    L.linkPilot.movedAt = simTime;
    L.linkPilot.nextCheck = simTime + kLinkPilotCheck;
    L.linkPilot.inRange = 0;
    L.server->setPilotPosition(L.linkPilotPos());
    // the obstacles found were on the way to the old place
    L.server->setHostObstruction({});
    L.hostVideoProbe = {};
    applyHome();
}

void resetLinkPilot() {
    if (lib().linkPilot.away) placeLinkPilot(false, {}, lib().linkPilot.movedAt);
}

// Whether the real pilot's links would work, with some to spare: the link
// budget alone, never a second picture or packet simulation. One ray, and
// one back for the obstacle's depth if it hits.
static bool realPilotInRange(const FlightSnapshot &s, bool video, bool rcOn) {
    Lib &L = lib();
    Vec3 rx = L.pilotPos + Vec3{0, kVideoRxHeight, 0};
    Vec3 d = s.pos - rx;
    float dist = length(d);
    constexpr float kSkip = 0.6f, kDroneSkip = 0.15f;  // the pilot's body, the drone's
    bool blocked = false;
    float depth = 0;
    if (dist > 1.0f) {
        Vec3 u = d / dist, n;
        float there, back;
        const float reach = dist - kSkip - kDroneSkip;
        blocked = worldRay(s.simTime, rx + u * kSkip, u, reach, there, n);
        if (blocked && worldRay(s.simTime, s.pos - u * kDroneSkip, -u, reach, back, n))
            depth = std::max(0.0f, reach - there - back);
    }
    const int offsets = blocked ? 4 : 0;
    const float height = s.altitude >= 0 ? s.altitude : 10.0f;
    if (video) {
        const DronePreset &p = currentPreset();
        float loss, k;
        videoObstruction(blocked, offsets, depth, loss, k);
        float rxDbm = videoRxPowerDbm(p.vtx.powerMw, d, s.rot, L.gravityUp(), height, p.vtxShadowDb,
                                      loss + kVtxDamageLossDb * s.vtxDamage);
        // analog is lost 6 dB under the noise floor (FlightSnapshot::videoSignal 0)
        float lost = p.vtx.digital ? p.vtx.sensitivityDbm : kVideoNoiseFloorDbm - 6.0f;
        if (rxDbm < lost + kLinkPilotMarginDb) return false;
    }
    if (rcOn) {
        const RcLinkMode &mode = rcLinkMode(L.settings.rcLinkMode);
        float gain = rcPathGainDb(mode.band, s.pos - (L.pilotPos + Vec3{0, kRcTxHeight, 0}), s.rot, height,
                                  rcObstructionDb(mode.band, blocked, offsets, depth));
        float txDbm = 10.0f * std::log10((float)kRcPowerLevels[rcPowerLevel(L.settings.rcLinkMaxPowerMw)]);
        if (txDbm + gain < mode.sensitivityDbm + kLinkPilotMarginDb) return false;
    }
    return true;
}

// Every tick. `video`: the feed's noise is on; `pictureGone`: and nothing is
// left of the picture.
static void updateLinkPilot(const FlightSnapshot &s, bool video, bool pictureGone) {
    Lib &L = lib();
    Lib::LinkPilot &v = L.linkPilot;
    if (s.armed && !L.home.wasArmed) L.home.armedAt = s.pos;
    L.home.wasArmed = s.armed;
    const bool rcOn = effRcLink();
    v.on = effKeepPilotInRange() && (video || rcOn);
    if (!v.on) resetLinkPilot();
    applyHome();
    if (!v.on || !s.active || s.warhead.state == WarheadState::Detonated) return;
    if (s.simTime < v.movedAt) v.movedAt = v.nextCheck = s.simTime;  // the clock started again
    if (s.simTime - v.movedAt < kLinkPilotCooldown) return;

    const bool rcLost = rcOn && s.rcLinkOn &&
                        (!s.rcLink.connected ||
                         s.rcLink.lostInRow >= kLinkPilotRcGap * rcLinkMode(L.settings.rcLinkMode).rateHz);
    if (rcLost || pictureGone) {
        const Vec3 up = L.gravityUp();
        float down = kLinkPilotDepth, t;
        Vec3 n;
        if (worldRay(s.simTime, s.pos, -up, kLinkPilotDepth, t, n)) down = t;
        // the goggles never above the drone, maybe in a ceiling
        placeLinkPilot(true, s.pos - up * std::max(down, kVideoRxHeight), s.simTime);
        if (rcLost) L.server->recoverRcLink();
    } else if (v.away && s.simTime >= v.nextCheck) {
        v.nextCheck = s.simTime + kLinkPilotCheck;
        v.inRange = realPilotInRange(s, video, rcOn) ? v.inRange + 1 : 0;
        if (v.inRange >= kLinkPilotChecks) placeLinkPilot(false, {}, s.simTime);
    }
}

// The game's wind made local around the drone (probes into the world) for
// the next simulation steps. `at`: the drone, or where it was just placed
// (the snapshot is still at the old spot then).
static void refreshWind(const FlightSnapshot &s, Vec3 at, float frameDt) {
    Lib &L = lib();
    if (!effWindEnabled() || !s.active) {
        L.windProbe.reset();
        L.server->setWind({});
        return;
    }
    auto ray = [&](Vec3 o, Vec3 d, float maxDist, float &t, Vec3 &n) { return worldRay(s.simTime, o, d, maxDist, t, n); };
    WindAmbient ambient = L.windSet ? L.windAmbient : WindAmbient{};
    L.server->setWind(L.windProbe.update(frameDt, at, ambient, effWindStrength(), L.windSources, ray));
}

// Where the ear is when the drone is heard from the pilot: in the LOS view
// the LOS camera's eye (the pilot's eyes, whose picture it is), else the
// game's listener (its camera in the pilot view, its pilot character in the
// FPV and chase views), or the pilot's head.
Vec3 earPosition() {
    Lib &L = lib();
    Vec3 head = L.pilotPos + L.gravityUp() * kPilotEarHeight;
    if (L.view == FPV_VIEW_LOS) return head;
    return L.listenerSet ? L.listenerPos : head;
}

// For the sound heard from the pilot (or onboard, for the room around the
// drone): the walls between the ear and the drone, and the surfaces around
// the ear that echo. 10 times a second, smoothed.
static void refreshHearing(const FlightSnapshot &s, Vec3 dronePos, bool fromPilot, float frameDt) {
    Lib &L = lib();
    Lib::HearingProbe &h = L.hearingProbe;
    if (!s.active || !audioPulled()) {  // no sound pulled yet: no rays
        h.valid = false;
        return;
    }
    h.timer -= frameDt;
    if (h.valid && h.timer > 0) return;
    h.timer = 0.1f;
    float t;
    Vec3 n;
    // walls: hits along the line, both faces of a thin wall counted once
    Vec3 ear = earPosition();
    Vec3 d = dronePos - ear;
    float dist = length(d);
    int walls = 0;
    if (dist > 0.5f) {
        Vec3 dir = d / dist;
        float from = 0;
        while (walls < 4) {
            float left = dist - 0.3f - from;
            if (left <= 0 || !worldRay(s.simTime, ear + dir * from, dir, left, t, n)) break;
            walls++;
            from += t + kWallThickness;
        }
    }
    // the surroundings of whichever ear is heard: six directions around and up
    Vec3 at = fromPilot ? ear : dronePos;
    int around = 0;
    float hitSum = 0, allSum = 0;
    for (int i = 0; i < 6; i++) {
        float a = i * kPi / 3;
        Vec3 dir{std::sin(a), 0, std::cos(a)};
        if (worldRay(s.simTime, at, dir, kEchoRange, t, n)) {
            around++;
            hitSum += t;
            allSum += t;
        } else {
            allSum += kEchoRange;
        }
    }
    bool roof = worldRay(s.simTime, at, {0, 1, 0}, kEchoRange, t, n);
    allSum += roof ? t : kEchoRange;
    float reflectors = around / 6.0f;
    float enclosure = roof ? 0.4f + 0.6f * reflectors : 0.3f * reflectors;
    float k = h.valid ? 0.35f : 1.0f;
    h.walls += (walls - h.walls) * k;
    h.enclosure += (enclosure - h.enclosure) * k;
    h.reflectors += (reflectors - h.reflectors) * k;
    if (around) h.echoDistance += (hitSum / around - h.echoDistance) * (h.echoDistance > 0 ? k : 1.0f);
    h.roomSize += (allSum / 7 - h.roomSize) * k;
    h.valid = true;
}

// FPV_DRONE_RADIO_ACTIVE: armed, or a channel moved past the jitter lately.
static bool radioActive(const FlightSnapshot &s) {
    Lib &L = lib();
    double now = wallSeconds();
    for (int i = 0; i < kChannelCount; i++) {
        if (std::fabs(s.channels[i] - L.radioRest[i]) > kRadioJitter) {
            std::copy(s.channels.begin(), s.channels.end(), L.radioRest);
            L.radioMovedAt = now;
            break;
        }
    }
    return s.armed || now - L.radioMovedAt < kRadioActiveSeconds;
}

// A digital picture without buffering (HDZero) this far below its
// receiver's sensitivity, dB, is nothing but blocks.
constexpr float kDigitalGoneDb = 6.0f;
// Lying on its back: the frame's up at least this far below level (cos).
constexpr float kUpsideDownCos = -0.5f;
// A flat pack: resting volts per cell (no sag), as from a crashed or
// landed drone that has nothing left.
constexpr float kEmptyCellVolts = 3.3f;
// Arm switch flips Betaflight refused further apart than this, s, are not
// one attempt in a row.
constexpr float kArmRefusalGap = 20.0f;

// The overlay's one-time hints (Lib::hints): how long each situation has
// lasted. The overlay decides when it is long enough. Nothing counts while
// paused or with the drone gone.
static void updateHintTimers(const FlightSnapshot &cur, const fpv_frame &f, bool signalLost, float frameDt) {
    Lib &L = lib();
    Lib::HintTimers &h = L.hints;
    bool paused = (f.flags & FPV_DRONE_PAUSED) != 0;
    bool wreck = false;  // nothing the player could do to fly it
    wreck = cur.warhead.state == WarheadState::Detonated;
    if (!cur.active || paused || wreck) {
        h.signalLost = h.armHeld = h.upsideDown = h.crashed = h.batteryEmpty = 0;
        h.armRefusals = 0;
        h.armSwitch = false;
        return;
    }
    float dt = std::max(frameDt, 0.0f);
    auto count = [dt](float &t, bool on) { t = on ? t + dt : 0.0f; };
    if (h.backInFpv >= 0) h.backInFpv += dt;  // fpv_set_view starts and stops it

    count(h.signalLost, signalLost);
    count(h.crashed, cur.crashed);

    // Betaflight refusing to arm: only while it says why, and not a broken
    // drone (the crash hint is the one for that)
    bool armSwitch = cur.channels[kAux1] > 0.4f;  // ARM is AUX1's 1700..2100
    bool refusing = !cur.armed && !cur.crashed && f.arming_disable_text[0];
    if (armSwitch && !h.armSwitch) h.armedThisFlip = h.refusedThisFlip = false;
    if (armSwitch && cur.armed) h.armedThisFlip = true;
    if (armSwitch && refusing) {
        h.refusedThisFlip = true;
        h.armingWhy = f.arming_disable_text;
    }
    if (!armSwitch && h.armSwitch && h.refusedThisFlip && !h.armedThisFlip) {
        h.armRefusals = h.sinceArmRefusal < kArmRefusalGap ? h.armRefusals + 1 : 1;
        h.sinceArmRefusal = 0;
    }
    h.sinceArmRefusal += dt;
    if (cur.armed) h.armRefusals = 0;
    h.armSwitch = armSwitch;
    count(h.armHeld, armSwitch && refusing);

    // lying on its back, still, not already flipping it back over
    const Vec3 up = L.gravityUp();
    bool onBack = dot(rotate(cur.rot, {0, 1, 0}), up) < kUpsideDownCos && length(cur.vel) < 0.5f;
    count(h.upsideDown, onBack && !cur.crashed && !cur.turtle);

    int cells = std::max<int>(1, (int)f.battery.cell_count);
    count(h.batteryEmpty, effBatteryDrain() && f.battery.cell_count > 0 &&
                              cur.batVoltage / cells < kEmptyCellVolts);
}

// Kamikaze builds before 1.13.0 had two more channels in the middle of
// fpv_frame: a game compiled for one would read everything after them
// shifted. Their frames' sizes (1.1.5 to 1.12.1), which no plain frame had;
// 1.10.0's (6200) is also the plain one's since 1.11.0, so it is not here.
static constexpr uint32_t kOldKamikazeFrames[] = {4632, 4888, 4872, 6208};
static constexpr bool isOldKamikazeFrame(uint32_t size) {
    for (uint32_t s : kOldKamikazeFrames)
        if (size == s) return true;
    return false;
}
static_assert(!isOldKamikazeFrame(sizeof(fpv_frame)), "fpv_frame grew to an old kamikaze frame's size: pad it");
bool oldKamikazeFrame(uint32_t size) { return isOldKamikazeFrame(size); }
const char *const kOldKamikazeFrame =
    "this game was built for a kamikaze libfpv older than 1.13.0: rebuild it with the current libfpv.h";

}  // namespace fpv

using namespace fpv;

extern "C" FPV_API fpv_result fpv_drone_tick(fpv_drone *d, float frameDt, fpv_frame *frameOut) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    if (!L.initialized) return setError(FPV_ERROR_NOT_INITIALIZED, "call fpv_global_init first");
    if (!d || d != &L.drone || !L.droneExists) return setError(FPV_ERROR_INVALID_ARGUMENT, "invalid or deleted drone handle");
    if (!frameOut || frameOut->struct_size < offsetof(fpv_frame, channels))
        return setError(FPV_ERROR_ABI_MISMATCH, "set frame->struct_size = sizeof(fpv_frame)");
    if (oldKamikazeFrame(frameOut->struct_size)) return setError(FPV_ERROR_ABI_MISMATCH, "%s", kOldKamikazeFrame);
    if (!std::isfinite(frameDt) || frameDt < 0) frameDt = 0;
    frameDt = std::min(frameDt, 0.25f);
    pollFlightProfiles();
    L.server->pump();  // browsers; before the heartbeat, so a long gap auto-pauses
    L.server->heartbeat();
    if (L.server->threaded()) {
        applySurfaceMoves(frameDt, true);
    } else {
        // the end of the last fpv_step, what the host moved its surfaces for
        L.frameStamp = L.manualClockSet ? L.manualClock + L.manualOffset : L.server->simTime();
    }

    const CoordConverter &cv = L.conv;
    FlightSnapshot prev, cur;
    double prevWall, curWall;
    L.server->snapshots(prev, prevWall, cur, curWall);
    // the recorder's samples since the last frame (D52)
    L.sampleScratch.clear();
    L.server->takeSamples(L.sampleScratch);
    L.blackboxScratch.clear();
    L.server->takeBlackbox(L.blackboxScratch);

    if (L.cameraAnglePending && !cur.armed) {
        L.cameraAnglePending = false;
        syncBetaflightCameraAngle();
    }

    // Time on sticks: the live drone's armed time, never a replay's
    L.timeOnSticks.tick(cur.active && cur.armed && !(L.replay.playing && !L.replay.ghost), cur.simTime);

    // Where a replay leaves the live drone: its world may be streamed out by
    // the time the replay ends (the game loads the world around the replayed
    // drone), and it would fall through the map. Before: a ray down, while
    // that world is still there. After: held until the ground is back.
    const bool replaying = L.replay.playing && !L.replay.ghost;
    if (replaying && !L.beforeReplay.seen) {
        Lib::BeforeReplay &b = L.beforeReplay;
        b.seen = true;
        // not stepped since it was placed (a replay right after a launch):
        // the snapshot is still the old drone's, the placed pose is this one's
        const bool placed = cur.simTime == L.placedSnapTime;
        b.rot = placed ? L.placedRot : cur.rot;
        b.pos = placed ? L.placedPos : bottomUnder(cur.pos, cur.rot);
        Vec3 up = L.gravityUp();
        float t;
        Vec3 n;
        b.ground = L.droneExists && (placed || cur.active) &&
                   worldRay(cur.simTime, b.pos + up * kGroundHoldAbove, -up, kGroundHoldAbove + kGroundHoldBelow, t, n);
    } else if (!replaying && L.beforeReplay.seen) {
        Lib::BeforeReplay &b = L.beforeReplay;
        b.seen = false;
        if (b.ground && cur.active) {
            // the host's planes from before the replay are still in the
            // drone's world: cast them again, or the old ground answers the
            // ray below and the drone falls once they are refreshed
            planesAround(b.pos, b.rot);
            L.groundHold.active = true;
            L.groundHold.afterReplay = true;
            L.groundHold.pos = b.pos;
            L.groundHold.rot = b.rot;
            L.groundHold.since = wallSeconds();
        }
    }

    // A replay plays instead of the simulation (paused meanwhile, D52).
    if (replaying) {
        fpv_frame rf;
        std::copy(cur.channels.begin(), cur.channels.end(), L.replay.sticks);
        replayTick(frameDt, rf);
        L.lastFrame = rf;
        L.lastFrameValid = true;
        memcpy(frameOut, &rf, std::min<size_t>(frameOut->struct_size, sizeof(rf)));
        frameOut->struct_size = std::min<uint32_t>(frameOut->struct_size, sizeof(rf));
        return FPV_OK;
    }

    // Render one simulation step in the past, interpolating between the two
    // latest steps (frame-rate independent, no extrapolation jitter).
    float alpha = 1.0f;
    // a jump (portal, teleport) between the two: show where it is now
    bool jumped = prev.teleports != cur.teleports;
    if (cur.teleports != L.seenTeleports) {
        L.seenTeleports = cur.teleports;
        L.chaseValid = false;
        L.windProbe.reset();
    }
    if (jumped) prev = cur;
    if (L.server->threaded() && curWall > prevWall && prev.active && !jumped) {
        double renderTime = wallSeconds() - L.server->stepSeconds();
        alpha = (float)std::clamp((renderTime - prevWall) / (curWall - prevWall), 0.0, 1.0);
    }
    Vec3 pos = prev.active ? lerp(prev.pos, cur.pos, alpha) : cur.pos;
    Quat rot = prev.active ? slerp(prev.rot, cur.rot, alpha) : cur.rot;
    Vec3 vel = prev.active ? lerp(prev.vel, cur.vel, alpha) : cur.vel;

    // The overlay's Respawn, and the end of a replay: held where it was put
    // until the game's collision there shows ground (an open world streams it
    // back in after a far flight or a replay elsewhere),
    // FPV_DRONE_WAITING_FOR_GROUND meanwhile. After Respawn for up to 10 s;
    // after a replay for as long as it takes, or until the pilot arms. Credit:
    // juricabi found the fall through the map and fixed it first, in a pull
    // request to a game integration (docs/DECISIONS.md D56 links it).
    bool waitingForGround = false;
    if (L.groundHold.active) {
        Lib::GroundHold &g = L.groundHold;
        Vec3 up = L.gravityUp();
        float t;
        Vec3 n;
        bool ground = worldRay(cur.simTime, g.pos + up * kGroundHoldAbove, -up, kGroundHoldAbove + kGroundHoldBelow, t, n);
        double waited = wallSeconds() - g.since;
        // collisions disabled: no ground will ever show
        bool letGo = !L.collisionsOn || (g.afterReplay ? cur.armed : waited > kGroundHoldMax);
        if (ground || letGo || !cur.active) {
            const char *what = g.afterReplay ? "after the replay" : "respawn";
            if (waited > 0.2) {
                if (ground)
                    logWrite(LogLevel::Info, "%s: ground under the drone after %.1f s", what, waited);
                else
                    logWrite(LogLevel::Info, "%s: no ground under the drone after %.1f s, let go%s", what, waited,
                             !L.collisionsOn ? " (collisions are disabled)" : g.afterReplay ? " (armed)" : "");
            }
            g.active = false;
        } else {
            waitingForGround = true;
            // still where it was put: no fall, no drift, until the ground is there
            if (cur.simTime != L.placedSnapTime) placeDrone(g.pos, g.rot);
        }
    }

    // Not before the server steps a newly placed drone: this snapshot is
    // still the old drone's or the old spot's. The planes cast at the new
    // spot (api.cpp) stay, and no ray starts where the drone was.
    const bool stepped = cur.simTime != L.placedSnapTime;
    if (stepped) {
        refreshRaycastProxies(cur);
        refreshVideoProbe(cur);
    }
    L.server->setGravity(L.effGravity());
    // clear of the ground it may have been placed on
    refreshWind(cur, stepped ? cur.pos : L.placedPos + L.gravityUp() * 0.1f, frameDt);
    if (stepped) refreshHearing(cur, pos, hearsFromPilot(), frameDt);

    fpv_frame f;
    memset(&f, 0, sizeof(f));
    f.struct_size = sizeof(f);
    f.sim_time = cur.simTime;
    uint32_t flags = 0;
    if (cur.armed) flags |= FPV_DRONE_ARMED;
    if (cur.failsafe) flags |= FPV_DRONE_FAILSAFE;
    if (cur.crashed) flags |= FPV_DRONE_CRASHED;
    if (cur.beeper) flags |= FPV_DRONE_BEEPER;
    if (L.server->paused() || L.server->autoPaused()) flags |= FPV_DRONE_PAUSED;
    if (cur.onGround) flags |= FPV_DRONE_ON_GROUND;
    if (cur.modeAngle) flags |= FPV_DRONE_MODE_ANGLE;
    if (cur.modeHorizon) flags |= FPV_DRONE_MODE_HORIZON;
    if (cur.turtle) flags |= FPV_DRONE_TURTLE;
    if (cur.osdDisabled) flags |= FPV_DRONE_OSD_DISABLED;
    if (cur.active && radioActive(cur)) flags |= FPV_DRONE_RADIO_ACTIVE;
    if (hearsFromPilot()) flags |= FPV_DRONE_HEARD_FROM_PILOT;
    if (waitingForGround) flags |= FPV_DRONE_WAITING_FOR_GROUND;
    if (cur.active && cur.warhead.state == WarheadState::Detonated) flags |= FPV_DRONE_DETONATED;
    f.flags = flags;
    f.arming_disable_flags = cur.armingDisableFlags;
    std::string why;
    if (cur.active && cur.warhead.blocksArming) why = "BOMB";
    for (int i = 0; i < 32; i++) {
        if (cur.armingDisableFlags & (1u << i)) {
            if (!why.empty()) why += ' ';
            why += (size_t)i < L.armingFlagNames.size() ? L.armingFlagNames[i] : "UNKNOWN";
        }
    }
    snprintf(f.arming_disable_text, sizeof(f.arming_disable_text), "%s", why.c_str());

    put3(f.position, cv.posToHost(pos));
    put4(f.rotation, cv.rotToHost(rot));
    put3(f.velocity, cv.dirToHost(vel) * cv.unitsPerMeter());
    put3(f.angular_velocity, cv.angVelToHost(cur.angVel));
    f.speed_kmh = length(vel) * 3.6f;
    f.altitude = cur.altitude >= 0 ? cv.lenToHost(cur.altitude) : -1.0f;

    // --- cameras ---------------------------------------------------------------
    const DronePreset &p = currentPreset();
    float tilt = (L.settings.cameraUptilt >= 0 ? L.settings.cameraUptilt : p.camera.uptiltDeg) * kPi / 180.0f;
    float fov = L.settings.cameraFov > 0 ? L.settings.cameraFov : p.camera.fovYDeg;
    Vec3 camPos = pos + rotate(rot, p.camera.offset);
    Vec3 camFwd = rotate(rot, {0, std::sin(tilt), std::cos(tilt)});
    Vec3 camUp = rotate(rot, {0, std::cos(tilt), -std::sin(tilt)});
    // The lens sits ahead of the centre: past an opening the centre has not
    // crossed yet (or still behind one it came out of, flying backwards),
    // it already sees the far side.
    for (size_t i = 0; i < L.portals.size(); i++) {
        bool moved = false;
        for (int sd = 0; sd < 2 && !moved; sd++) {
            const Portal &o = L.portals[i].side(sd);
            Vec3 lc = o.toLocal(camPos), lb = o.toLocal(pos);
            if (lb.z < 0 || lc.z >= 0 || lc.z < -kPortalHoleDepth || !o.insideOpening(lc)) continue;
            PortalTransform x = portalTransform(o, L.portals[i].side(1 - sd));
            camPos = x.point(camPos);
            camFwd = x.dir(camFwd);
            camUp = x.dir(camUp);
            moved = true;
        }
        if (moved) break;
    }
    float k1 = p.camera.k1, k2 = p.camera.k2, zoom = p.camera.zoom;
    bool lens = !(L.config.flags & FPV_INIT_NO_LENS_DISTORTION);
    if (!lens) k1 = k2 = 0, zoom = 1;
    if (usesRealLens()) {
        // the camera's own lens, as measured (D64): fov is the render's
        fov = p.camera.lensFovYDeg;
        k1 = p.camera.lensK1;
        k2 = p.camera.lensK2;
        zoom = 1 + k1 + k2;
    } else if (lens && L.settings.cameraFisheye > 0) {
        // Barrel lens filling the whole frame: the corners (r = 1) sample
        // the corners of the rendered image, so there are no black borders.
        float s = std::min(L.settings.cameraFisheye, 1.0f);
        k1 = 0.55f * s;
        k2 = 0.25f * s;
        zoom = 1 + k1 + k2;
        // The post-process shrinks the centre, so render wider: the top and
        // bottom edges of the distorted image still show the chosen FOV.
        float a = p.camera.aspect;
        float rv2 = 1 / (1 + a * a);  // squared radius of the top edge centre
        float edge = (1 + k1 * rv2 + k2 * rv2 * rv2) / zoom;
        float t = std::tan(fov * kPi / 360.0f) / edge;
        fov = std::min(std::atan(t) * 360.0f / kPi, 170.0f);
    }
    makeCamera(f.camera, camPos, camFwd, camUp, fov, p.camera.aspect, kFpvCameraNear);
    f.camera.distortion_k1 = k1;
    f.camera.distortion_k2 = k2;
    f.camera.distortion_zoom = zoom;
    f.camera_kind = FPV_CAMERA_FPV;

    // Chase: behind along the heading, smoothed, pulled in front of walls.
    // "Level" is across gravity (fpv_world_set_gravity), -Y by default.
    const Vec3 up = L.gravityUp();
    auto level = [&](Vec3 v) { return v - up * dot(v, up); };
    Vec3 heading = level(rotate(rot, {0, 0, 1}));
    if (length2(heading) < 1e-4f) heading = level(rotate(rot, {0, 1, 0}) * -1.0f);
    if (length2(heading) < 1e-4f) heading = level({0, 0, 1});
    if (length2(heading) < 1e-4f) heading = level({1, 0, 0});
    heading = normalize(heading, {0, 0, 1});
    Vec3 desired = pos - heading * L.settings.chaseDistance + up * L.settings.chaseHeight;
    if (!L.chaseValid) {
        L.chasePos = desired;
        L.chaseValid = true;
    }
    float k = L.settings.chaseSmoothing ? 1.0f - std::exp(-frameDt * L.settings.chaseFollow) : 1.0f;
    L.chasePos = lerp(L.chasePos, desired, k);
    Vec3 chase = L.chasePos;
    {
        std::lock_guard<std::mutex> wl(L.world.mutex());
        Vec3 dir = chase - pos;
        float dist = length(dir);
        float t;
        Vec3 n;
        uint8_t m;
        uint32_t o;
        if (dist > 1e-3f && L.world.raycast(pos, dir / dist, dist, cur.simTime, t, n, m, o)) chase = pos + dir / dist * std::max(0.05f, t - 0.1f);
    }
    makeCamera(f.chase_camera, chase, pos - chase, up, 75.0f, 16.0f / 9.0f, 0.05f);
    Vec3 eye = L.pilotPos + up * kPilotEarHeight;
    makeCamera(f.los_camera, eye, pos - eye, up, 50.0f, 16.0f / 9.0f, 0.1f);

    // --- motors, battery, video --------------------------------------------------
    // Spin directions follow Betaflight's default "props in" Quad X layout.
    static const float kSpin[4] = {+1.0f, -1.0f, -1.0f, +1.0f};
    for (int i = 0; i < 4; i++) {
        const MotorSnapshot &m = cur.motors[i];
        fpv_motor_state &o = f.motors[i];
        o.rpm = m.rpm;
        o.thrust_newton = m.thrust;
        o.current_amp = m.current;
        o.temperature_c = m.temperature;
        o.command = m.command;
        o.prop_damage = m.propDamage;
        const Vec3 &lp = p.physics.quadMotorPos[i];
        put3(o.position, cv.dirToHost({lp.x, lp.y, lp.z}) * cv.unitsPerMeter());
        o.spin_direction = kSpin[i];
        o.flags = m.flags;
    }
    f.battery.voltage = cur.batVoltageSag;
    f.battery.cell_count = p.physics.quadBatCellCount;
    f.battery.cell_voltage = cur.batVoltageSag / std::max<uint32_t>(1, f.battery.cell_count);
    f.battery.current_amp = cur.batCurrent;
    f.battery.mah_drawn = cur.mahDrawn;
    f.battery.capacity_mah = p.physics.quadBatCapacity;
    f.video.noise = cur.videoNoise;
    f.video.breakup = cur.videoBreakup;
    f.video.signal_strength = cur.videoSignal;
    f.video.is_digital = p.vtx.digital ? 1 : 0;

    // --- impacts -------------------------------------------------------------------
    L.impactScratch.clear();
    L.server->takeImpacts(L.impactScratch);
    for (const ImpactEvent &e : L.impactScratch) {
        if (f.impact_count >= FPV_MAX_IMPACTS) break;
        fpv_impact &o = f.impacts[f.impact_count++];
        put3(o.position, cv.posToHost(e.point));
        put3(o.normal, cv.dirToHost(e.normal));
        o.speed = cv.lenToHost(e.speed);
        o.impulse = e.impulse;
        o.material = e.material;
        o.object_id = e.objectId;
        o.motor_index = e.motorIndex;
    }
    knockForImpacts(f.impacts, f.impact_count, cur.simTime);

    // --- the video feed (D34) --------------------------------------------------------
    {
        VideoInputs vin;
        vin.link.rxDbm = cur.videoRxDbm;
        vin.link.kFactor = cur.videoK;
        vin.link.dopplerHz = cur.videoDoppler;
        vin.lost = cur.active && cur.videoRxDbm < -150.0f;
        bool feed = (L.config.flags & FPV_INIT_VIDEO_FEED) != 0;  // the game draws it
        vin.noise = feed && effVideoNoise();
        vin.resolution = feed && effVideoResolution();
        vin.cellVoltage = f.battery.cell_voltage > 0 ? f.battery.cell_voltage : 4.0f;
        float throttle = 0;
        for (int i = 0; i < 4; i++) {
            throttle += cur.motors[i].command * 0.25f;
            vin.motorHz[i] = cur.motors[i].rpm / 60.0f * 7.0f;  // 14 poles, 7 pole pairs
        }
        vin.throttle = throttle;
        for (const ImpactEvent &e : L.impactScratch) vin.impact = std::max(vin.impact, std::clamp((e.speed - 2.0f) / 8.0f, 0.0f, 1.0f));
        L.videoFeed.update(frameDt, videoSpec(p), vin, f.video_feed);

        // The overlay's lost signal hint: Betaflight in failsafe because the
        // simulated RC link dropped, an analog picture gone to snow (sync
        // lost, no colour: signal_strength 0), or a digital one well past
        // its sensitivity (the goggles holding the picture until the link
        // is back, or all blocks). Not a destroyed transmitter.
        bool rcLost = cur.failsafe && effRcLink();
        bool digitalGone = p.vtx.freezes ? L.videoFeed.linkWarning() == FPV_VIDEO_LINK_LOST
                                         : cur.videoRxDbm < p.vtx.sensitivityDbm - kDigitalGoneDb;
        bool pictureGone = vin.noise && (p.vtx.digital ? digitalGone : cur.videoSignal <= 0.0f);
        if (stepped) updateLinkPilot(cur, vin.noise, pictureGone);
        updateHintTimers(cur, f, (rcLost || (pictureGone && !vin.lost)) && !L.linkPilot.on, frameDt);
    }

    // --- the OSD: Betaflight's canvas, the warhead's on top, and on a digital
    // link what the goggles receive of it
    {
        uint8_t canvas[FPV_OSD_MAX_ROWS * FPV_OSD_MAX_COLS];
        std::memcpy(canvas, cur.osd.data(), sizeof(canvas));
        int rows = cur.osdCols > FPV_OSD_COLS ? cur.osdRows : std::min<int>(cur.osdRows, osdVisibleRows());
        if (cur.active && L.settings.kamikazeOsd) warheadOsd(canvas, cur.osdCols, rows, cur.warhead.state);
        f.video_link_warning = L.videoFeed.linkWarning();
        if (!cur.active || !L.goggleOsd.apply(videoSpec(p), f.video_feed, f.video_link_warning, frameDt, canvas,
                                              cur.osdCols, cur.osdRows))
            L.goggleOsd.reset();
        setOsdCanvas(f, canvas, cur.osdCols, cur.osdRows);
    }
    // Betaflight's revision cannot see what changed here: count changes of
    // the canvas shown
    if (memcmp(L.shownOsd, f.osd_canvas, sizeof(f.osd_canvas)) != 0) {
        memcpy(L.shownOsd, f.osd_canvas, sizeof(f.osd_canvas));
        L.shownOsdRevision++;
    }
    f.osd_revision = L.shownOsdRevision;
    for (int i = 0; i < FPV_CHANNEL_COUNT; i++) f.channels[i] = cur.channels[i];
    put3(f.wind, cv.dirToHost(cur.wind) * cv.unitsPerMeter());
    f.portal_passes = cur.portalPasses;
    f.last_portal = cur.lastPortal;
    if (cur.cargo) {
        f.cargo_flags = FPV_CARGO_CARRIED;
        if (cur.cargoHanging) f.cargo_flags |= FPV_CARGO_ON_LINE;
        if (cur.cargoLineTaut) f.cargo_flags |= FPV_CARGO_LINE_TAUT;
        bool both = prev.active && prev.cargo && prev.cargoHanging == cur.cargoHanging;
        put3(f.cargo_position, cv.posToHost(both ? lerp(prev.cargoPos, cur.cargoPos, alpha) : cur.cargoPos));
        put3(f.cargo_velocity, cv.dirToHost(both ? lerp(prev.cargoVel, cur.cargoVel, alpha) : cur.cargoVel) *
                                   cv.unitsPerMeter());
    }

    AudioParams audio;
    updatePresentation(f, pos, vel, rot, cur.wind, cur.beeperSwitch, &audio);
    recordLiveFrame(cur, f, audio, p.camera.offset, tilt);
    ghostTick(frameDt, f);
    L.lastFrame = f;
    L.lastFrameValid = true;
    memcpy(frameOut, &f, std::min<size_t>(frameOut->struct_size, sizeof(f)));
    frameOut->struct_size = std::min<uint32_t>(frameOut->struct_size, sizeof(f));
    return FPV_OK;
}
