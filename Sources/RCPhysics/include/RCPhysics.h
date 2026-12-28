#ifndef RC_PHYSICS_H
#define RC_PHYSICS_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define RC_HZ 600
#define RC_DRIVERS 10
#define RC_TRACKS 3
#define RC_CARS 12
#define RC_TUNES 22
#define RC_MODES 4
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
    int shape, drive, motor, tire, diff, paint, rim;
    float mass, base, width, length, height, front, cg, axle, radius, tread, frontRadius, frontTread;
    float springF, springR, damperF, damperR, droop, ride, bar, camber, toe;
    float pinion, spur, internal, clutch, split, rate, brake, maxSteer, drag, wing, capacity;
} RCCar;
typedef struct {
    float spin, rpm, angle, camber, travel, normal, longitudinal, lateral, slip, slipAngle;
    RCVec hub;
} RCWheel;
typedef struct {
    RCVec position;        // body reference, coincides with combined COM at nominal ride height
    RCVec velocity, omega; // combined COM linear velocity and body angular velocity
    RCBasis basis;
    float distance, offset, gap, speed, motorRPM, current, volts, charge, temperature, steer;
    float impact, time, best, last, triple, finish, airTime, maxAir;
    int lap, rank, contacts, recoveries, done;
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
typedef struct RCSim RCSim;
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
