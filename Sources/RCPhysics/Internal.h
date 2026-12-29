#pragma once
#define RC_SLIDERS 1
#include "RCPhysics.h"
#include <math.h>
#include <string.h>
#define STEP (1.f / RC_HZ)
#define RAD .01745329252f
#define G 9.80665f
#define CAP 4800
typedef RCVec V;
static inline float clamp(float x, float a, float b) { return fminf(b, fmaxf(a, x)); }
static inline float sq(float x) { return x * x; }
static inline float sign(float x) { return (x > 0) - (x < 0); }
static inline float mix(float a, float b, float t) { return a + (b - a) * t; }
static inline V vec(float x, float y, float z) { return (V){x, y, z}; }
static inline V add(V a, V b) { return vec(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline V sub(V a, V b) { return vec(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline V mul(V a, float s) { return vec(a.x * s, a.y * s, a.z * s); }
static inline V had(V a, V b) { return vec(a.x * b.x, a.y * b.y, a.z * b.z); }
static inline V madd(V a, V b, float s) { return add(a, mul(b, s)); }
static inline V lerp(V a, V b, float t) { return madd(a, sub(b, a), t); }
static inline float dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V cross(V a, V b) {
    return vec(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static inline float len(V v) { return sqrtf(dot(v, v)); }
static inline V unit(V v) { return mul(v, 1.f / fmaxf(len(v), 1e-8f)); }
static inline V local(RCBasis b, V v) { return vec(dot(b.f, v), dot(b.u, v), dot(b.r, v)); }
static inline V world(RCBasis b, V v) { return madd(madd(mul(b.f, v.x), b.u, v.y), b.r, v.z); }
static inline float wrap(float x, float l) {
    x = fmodf(x, l);
    return x < 0 ? x + l : x;
}
typedef struct {
    V wheel;
    float steering, stop, mount;
} Strike;
typedef struct {
    RCCar car;
    Strike strikes[4];
    V skin[2], debit; // end impacts and first moment of removed mass
    float initialMass, fractureWork;
    float flex[4], skew[4], damagedTime;
    RCState state;
    RCWheel w[4];
    // Links 0..3 are sliding hubs, BODY is the sprung assembly. q is
    // the speed along body-up relative to the combined centre of mass.
    V offset[5], axle[4], diagonal;
    float mass[5], q[5], spinI[4], xy, yz, cy;
    int onCourse;
    float omega[4], s, progress, lastGate, prev1, prev2, stuck;
    int touchingRail, points;
} Driver;
static inline int active(const Driver *d) { return !d->state.done && d->state.service <= 0; }
enum { BODY = 4 };
typedef struct {
    V n, rot, response;
    float vertical, spin, inverse;
    int link;
} Jacobian;
typedef struct {
    V arm, response;
    float inverse, lower, upper, lambda;
} Slider;
typedef struct {
    Jacobian ground;
    Slider stop;
    float target, normal;
} Support;
typedef struct {
    RCLoose body;
    V inertia, angular;
    int cleared;
} Loose;
typedef struct {
    V center, axis[3], half;
    float bound;
    int index;
} Shape;
typedef struct {
    V n, p;
    float depth;
    int i, j;
} Hit;
typedef struct {
    int broken, fitted, stock[10], torn;
} Inventory;
struct RCSim {
    Inventory shop[RC_CARS];
    int owner, credits, revision;
    Loose loose[RC_LOOSE_MAX];
    RCLooseHit looseHits[RC_LOOSE_MAX * 2];
    int looseCount, looseSerial, looseHitCount;
    RCCourse track;
    RCRoad road[CAP];
    float spacing, cooldown[RC_MAX_DRIVERS][RC_MAX_DRIVERS];
    float lastTouch[RC_MAX_DRIVERS][RC_MAX_DRIVERS][25];
    int region, tick, incidentCount;
    RCIncident *log;
    int logCapacity;
    // Unfiltered per-step contact readout, independent of UI debounce.
    RCIncident impulses[RC_MAX_DRIVERS * (RC_MAX_DRIVERS - 1) / 2];
    V impactAxis[RC_MAX_DRIVERS * (RC_MAX_DRIVERS - 1) / 2];
    int impulseCount;
    RCEvent event;
    Driver drivers[RC_MAX_DRIVERS];
};
typedef struct {
    V pos, up, f, r;
    float s, d, gap;
} Patch;
void appendIncident(RCSim *g, RCIncident event);
void make_track(RCSim *g, int region);
Patch project(const RCSim *g, V p, float guess);
void physics(RCSim *g, Driver *d, RCInput input);
void resolveGrid(RCSim *g);
float wheelInertia(RCCar car, int i);
float grip(RCCar c, int dirt);
void rebuild(Driver *d);
void transmit(Driver *d, int part, V point, V impulse);
void settleDamage(Driver *d);
void releaseParts(RCSim *g, int id);
void noteFailures(RCSim *g);
void useSpares(RCSim *g);
void stepLoose(RCSim *g, float dt);
int looseSlices(const RCSim *g);
int hitCar(const Driver *d, Shape a, Hit *hit);
void looseContacts(RCSim *g);
int overlap(Shape a, Shape b, Hit *hit);
float support(Shape a, V n);
V witness(Shape a, V n, V seed);
static inline int missing(const Driver *d, int i) { return (d->state.lost >> i) & 1; }
static inline V referenceOffset(const Driver *d) { return mul(d->debit, -1 / d->car.mass); }
float impactReturn(const Driver *d, int part, float impulse);
float cornerSupport(const Driver *d, int i);
V center(const Driver *d);
V angularImpulse(const Driver *d, V torque);
V momentum(const Driver *d);
void setMomentum(Driver *d, V L);
Jacobian jacobian(const Driver *d, int link, V p, V n);
float speedAt(const Driver *d, Jacobian j);
void push(Driver *d, Jacobian j, float impulse);
Slider slider(const Driver *d, int i);
float compression(const Driver *d, int i, Slider s);
void shock(Driver *d, int i, Slider s, float impulse);
void solveSupport(Driver *d, int i, Support *row);
void drift(Driver *d, float dt);
void advanceGrid(RCSim *g);
