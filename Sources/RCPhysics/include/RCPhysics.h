#ifndef RC_PHYSICS_H
#define RC_PHYSICS_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define RC_HZ 600
#define RC_DRIVERS 10
#define RC_MAX_DRIVERS 100
#define RC_TRACKS 3
#define RC_CARS 12
#define RC_TUNES 26
// One material bit per component family. The same bits identify failed parts.
enum { RC_ARM = 1, RC_LINK = 2, RC_EYE = 4, RC_PIVOT = 8 };
#define RC_MODES 4
#define RC_LOOSE_MAX 64
enum { RC_TIRE = 0, RC_SHARD = 1, RC_PANEL = 2 };
typedef struct {
    float x, y, z;
} RCVec;
typedef struct {
    RCVec f, u, r;
} RCBasis; // +X forward, +Y up, +Z right
typedef struct {
    float steer, power, brake;
} RCInput;
typedef struct {
    const char *name, *family, *description;
    int shape, drive, motor, tire, diff, paint, rim, metal, fittings;
    float mass, base, width, length, height, front, cg, axle, radius, tread, frontRadius, frontTread;
    float springF, springR, damperF, damperR, droop, ride, bar, camber, toe;
    float pinion, spur, internal, clutch, split, rate, brake, maxSteer, drag, wing, capacity;
} RCCar;
// Permanent overload from zero to one. Angles include recoverable flex.
typedef struct {
    float arm, link, eye, pivot;
    float toe, lean;
    int failed;
} RCDamage;
typedef struct {
    float spin, rpm, angle, camber, travel, normal, longitudinal, lateral, slip, slipAngle;
    RCVec hub;
    RCDamage damage;
} RCWheel;
typedef struct {
    RCVec position;        // body reference, coincides with combined COM at nominal ride height
    RCVec velocity, omega; // combined COM linear velocity and body angular velocity
    RCBasis basis;
    float distance, offset, gap, speed, motorRPM, current, volts, charge, temperature, steer;
    float impact, time, best, last, triple, finish, airTime, maxAir;
    int lost, torn; // missing wheel bits FL..RR and shell bits front/rear
    float service;  // seconds remaining off track for repairs
    int lap, rank, contacts, recoveries, done, repairs;
    RCInput input;
} RCState;
typedef struct {
    RCVec center, right, normal, forward;
    float s, bank, curve, jump;
} RCRoad;
typedef struct {
    const char *country, *name, *surface, *features;
    float length, width;
    int count, dirt;
} RCCourse;
typedef struct {
    const char *name, *unit, *detail;
    float min, max, step;
} RCSetting;
typedef struct {
    int phase, count, mode, leg, legs, target, winner, collisions, barriers, wheelHits;
    float clock, limit, countdown;
} RCEvent;
typedef struct {
    float time, distance, speed;
    int kind, first, second;
    int partA, partB; // FL FR RL RR, tub, cabin, bumpers
    float impulse;
    RCVec point;
    RCVec impulseOnSecond; // world N s, equal and opposite on the first car
} RCIncident;
// Loose bodies are separate from the source car. id is stable across
// compaction of the live pool. For panels, corner 0/1 means front/rear.
typedef struct {
    RCVec position, velocity, omega, half;
    RCBasis basis;
    float mass, age, distance, releaseImpulse;
    int id, owner, kind, corner, part;
} RCLoose;
typedef struct {
    RCVec point, impulseOnCar;
    float speed;
    int id, driver, part;
} RCLooseHit;
typedef struct RCSim RCSim;
// Per-model stock. Slots 0..3 are arm, link, eye and pivot, 4 wheel, 5 shell.
enum { RC_SAVE_WORDS = 2 + RC_CARS * 12 };
typedef struct {
    int fitted, broken, nylon, alloy, price, upgrade;
} RCPart;
int rc_material(RCCar car, int corner);
int rc_credits(const RCSim *g);
int rc_revision(const RCSim *g);
int rc_torn(const RCSim *g, int model);
int rc_needed(const RCSim *g, int model);
RCPart rc_part(const RCSim *g, int model, int corner, int part);
int rc_trade(RCSim *g, int model, int corner, int part, int metal, int spare);
RCCar rc_owned(const RCSim *g, int model, RCCar car);
int rc_start_owned(RCSim *g, int model, RCCar car, int course, int mode);
void rc_save(const RCSim *g, int32_t *words);
int rc_load(RCSim *g, const int32_t *words);
int rc_loose_count(const RCSim *sim);
RCLoose rc_loose(const RCSim *sim, int index);
int rc_loose_hits(const RCSim *sim);
RCLooseHit rc_loose_hit(const RCSim *sim, int index);
RCVec rc_panel_center(RCCar car, int end);
RCVec rc_panel_half(RCCar car, int end);
RCVec rc_shard_half(int part);
// One entry per interacting pair for the last step. impulse is the net
// vector magnitude, point/parts identify the strongest individual contact.
RCVec rc_step_normal(const RCSim *sim, int index);
int rc_step_impulse_count(const RCSim *sim);
RCIncident rc_step_impulse(const RCSim *sim, int index);
int rc_incident_count(const RCSim *sim);
RCIncident rc_incident(const RCSim *sim, int index);
RCSim *rc_create(void);
void rc_free(RCSim *sim);
RCCar rc_factory(int id);
RCVec rc_shell(RCCar c, int station);
float rc_bead_ratio(RCCar c);
RCVec rc_front_lip(RCCar c); // center x, center y and half width
float rc_shell_beam(RCCar c, float x, float width, float elevation);
// Depth against an active driver other than the part's donor.
float rc_loose_overlap(const RCSim *sim, int looseIndex, int driver);
float rc_overlap(const RCSim *sim, int first, int second);
const char *rc_drive(int drive);
const char *rc_motor(int motor);
const char *rc_tire(int tire);
const char *rc_diff(int diff);
float rc_kv(int motor);
float rc_ratio(RCCar car);
RCSetting rc_setting(int item);
float rc_get(RCCar car, int item);
void rc_set(RCCar *car, int item, float value);
void rc_start(RCSim *sim, RCCar car, int course, int mode);
// Three-lap automated endurance test on Sierra Downs, with all factory models.
void rc_start_hundred(RCSim *sim);
void rc_next(RCSim *sim);
void rc_recover(RCSim *sim, int driver);
void rc_tick(RCSim *sim, RCInput input);
RCInput rc_pilot(const RCSim *sim, int driver);
RCEvent rc_event(const RCSim *sim);
int rc_score(const RCSim *sim, int driver);
RCCourse rc_course(const RCSim *sim);
RCRoad rc_road(const RCSim *sim, float s);
RCRoad rc_sample(const RCSim *sim, int index);
RCState rc_state(const RCSim *sim, int driver);
RCWheel rc_wheel(const RCSim *sim, int driver, int corner);
RCCar rc_car(const RCSim *sim, int driver);
// Test bench and repeatable practice starts. Speed is along the road in m/s.
void rc_place(RCSim *sim, int driver, float s, float offset, float lift, float speed);
#ifdef __cplusplus
}
#endif
#endif
