#include "RCPhysics.h"
#include <math.h>

// Every dimension used by the solver is in SI. Paint and rim colours are sRGB.
const char *rc_drive(int d) { return d == 0 ? "FWD" : d == 1 ? "RWD" : "4WD"; }
const char *rc_motor(int m) {
    return ((const char *[]){"540 Sport", "21.5T", "17.5T", "13.5T", "10.5T", "8.5T"})[m];
}
float rc_kv(int m) { return ((float[]){2050, 2380, 3020, 3950, 4550, 5100})[m]; }
const char *rc_tire(int t) {
    return ((const char *[]){"Micro pin", "Dirt spike", "Rally block", "Road radial", "Paddle lug"})[t];
}
const char *rc_diff(int d) { return ((const char *[]){"Open bevel", "Ball", "Oil gear", "Spool"})[d]; }
float rc_ratio(RCCar c) { return c.spur / c.pinion * c.internal; }

RCCar rc_factory(int id) {
    RCCar c = {.name = "Vector 4",
               .family = "Competition buggy",
               .description =
                   "Central pack, twin gearboxes and a low cab. Built for fast changes of direction.",
               .shape = 0,
               .drive = 2,
               .motor = 3,
               .tire = 1,
               .diff = 2,
               .paint = 0xd6ff32,
               .rim = 0xf4f6f8,
               .mass = 1.68,
               .base = .284,
               .width = .249,
               .length = .403,
               .height = .135,
               .front = .484,
               .cg = .046,
               .axle = .207,
               .radius = .042,
               .tread = .041,
               .frontRadius = .042,
               .frontTread = .035,
               .springF = 395,
               .springR = 430,
               .damperF = 10,
               .damperR = 11,
               .droop = .019,
               .ride = .018,
               .bar = 64,
               .camber = -1.5,
               .toe = 2,
               .pinion = 21,
               .spur = 78,
               .internal = 2.2,
               .clutch = .96,
               .split = .48,
               .rate = 520,
               .brake = .8,
               .maxSteer = 31,
               .drag = .019,
               .wing = .007,
               .capacity = 5200};
    switch (id) {
    case 1:
    case 2:
        c.drive = 1;
        c.front = .395;
        c.mass = 1.52;
        c.base = .28;
        c.frontTread = .026;
        c.motor = 2;
        c.internal = 1.95;
        c.clutch = .6;
        if (id == 1) {
            c.name = "Ember R";
            c.family = "Dirt buggy";
            c.paint = 0xff5428;
            c.rim = 0xffdd36;
            c.description =
                "Ball differential and a supple rear end. Roll on the power as the steering unwinds.";
            c.diff = 1;
            c.springF = 275;
            c.springR = 360;
            c.damperF = 8;
            c.damperR = 9;
            c.ride = .017;
            c.camber = -1;
            c.bar = 0;
            c.spur = 75;
        } else {
            c.name = "Ion RS";
            c.family = "Carpet buggy";
            c.paint = 0x1bdcff;
            c.rim = 0xe1ff28;
            c.description =
                "Low stance, firm bars and fine pins. Set up for the quick transitions on carpet.";
            c.springF = 435;
            c.springR = 530;
            c.ride = .013;
            c.droop = .014;
            c.camber = -2;
            c.bar = 112;
            c.pinion = 20;
            c.tire = 0;
            c.damperF = 12;
            c.damperR = 14;
        }
        break;
    case 3:
        c.name = "Grassfire";
        c.family = "Club buggy";
        c.paint = 0xf35227;
        c.rim = 0xfff6df;
        c.description =
            "Rear-mounted brushed motor and skinny front tires. Long wheelbase for a steady line.";
        c.shape = 1;
        c.drive = 1;
        c.mass = 1.56;
        c.front = .355;
        c.motor = 0;
        c.base = .287;
        c.frontRadius = .04;
        c.frontTread = .027;
        c.radius = .043;
        c.internal = 2.32;
        c.pinion = 17;
        c.spur = 68;
        c.diff = 0;
        c.springF = 240;
        c.springR = 360;
        c.ride = .023;
        c.cg = .052;
        c.bar = 0;
        break;
    case 4:
        c.name = "Strata X";
        c.family = "Inboard buggy";
        c.paint = 0x6253ff;
        c.rim = 0xfb9926;
        c.description = "A narrow nose, pushrod front suspension and twin ball differentials.";
        c.shape = 2;
        c.diff = 1;
        c.tire = 0;
        c.motor = 2;
        c.mass = 1.71;
        c.base = .274;
        c.cg = .041;
        c.front = .5;
        c.ride = .016;
        c.bar = 90;
        break;
    case 5:
        c.name = "Riot ST";
        c.family = "Stadium truck";
        c.paint = 0xffb419;
        c.rim = 0x2a3142;
        c.description = "Open wheels, a wide track and deep suspension travel for the rhythm section.";
        c.shape = 3;
        c.drive = 1;
        c.front = .39;
        c.mass = 1.88;
        c.base = .288;
        c.axle = .258;
        c.width = .318;
        c.length = .428;
        c.height = .16;
        c.radius = c.frontRadius = .051;
        c.frontTread = .05;
        c.tread = .058;
        c.cg = .059;
        c.ride = .027;
        c.droop = .025;
        c.drag = .029;
        c.springR = 520;
        c.pinion = 19;
        break;
    case 6:
    case 7:
        c.name = id == 6 ? "Baja SC" : "Baja RX";
        c.family = "Short course";
        c.paint = id == 6 ? 0xfa3945 : 0x18e8c5;
        c.rim = 0x323849;
        c.description = id == 6
                            ? "Long chassis and a rear gearbox. The broad fenders catch air over a crest."
                            : "Driven front hubs pull the long truck through loose turns. Brake early for "
                              "the hairpins.";
        c.shape = 4;
        c.drive = id == 6 ? 1 : 2;
        c.front = id == 6 ? .38 : .475;
        c.mass = id == 6 ? 2.18 : 2.48;
        c.base = .335;
        c.width = .296;
        c.length = .555;
        c.height = .197;
        c.axle = .244;
        c.radius = c.frontRadius = .055;
        c.tread = c.frontTread = .045;
        c.ride = .031;
        c.cg = .068;
        c.droop = .029;
        c.damperF = 13;
        c.damperR = 15;
        c.springF = 460;
        c.springR = 565;
        c.clutch = 1.23;
        c.tire = 2;
        c.pinion = 17;
        c.drag = .046;
        c.wing = 0;
        c.toe = 2.5;
        break;
    case 8:
    case 9:
    case 10:
        c.name = id == 8 ? "Mica FF" : id == 9 ? "Mica MR" : "Kite GT";
        c.family = id == 10 ? "Touring car" : "Compact touring";
        c.description =
            id == 8   ? "Front motor and a compact tub. Ease off to tuck the nose into a corner."
            : id == 9 ? "The same short platform with rear drive. Use the throttle to adjust the tail."
                      : "Low body, stiff suspension and all-wheel drive for a precise racing line.";
        c.shape = id == 10 ? 6 : 5;
        c.paint = id == 8 ? 0xffdb47 : id == 9 ? 0xdf4cad : 0x2a85ff;
        c.rim = 0xe7ebee;
        c.drive = id - 8;
        c.motor = id == 10 ? 2 : 0;
        c.tire = 3;
        c.mass = id == 10 ? 1.39 : 1.29;
        c.base = id == 10 ? .257 : .225;
        c.axle = id == 10 ? .161 : .14;
        c.width = c.axle + .03;
        c.front = id == 8 ? .61 : id == 9 ? .39 : .505;
        c.cg = .031;
        c.ride = .008;
        c.droop = .008;
        c.length = id == 10 ? .441 : .362;
        c.height = id == 10 ? .115 : .132;
        c.springF = 575;
        c.springR = 590;
        c.radius = c.frontRadius = id == 10 ? .032 : .0295;
        c.frontTread = c.tread = .025;
        c.diff = id == 10 ? 2 : 0;
        c.spur = 69;
        c.pinion = 29;
        c.internal = 2.45;
        c.clutch = .42;
        c.wing = .002;
        c.drag = .014;
        break;
    case 11:
        c.name = "Peak 44";
        c.family = "Rally hatch";
        c.description = "Raised suspension, a centre shaft and block tread for a mixed surface.";
        c.shape = 7;
        c.tire = 2;
        c.paint = 0xf5f8fa;
        c.rim = 0xff5938;
        c.mass = 1.63;
        c.base = .257;
        c.axle = .163;
        c.width = .192;
        c.length = .423;
        c.height = .144;
        c.radius = c.frontRadius = .035;
        c.tread = c.frontTread = .027;
        c.cg = .044;
        c.motor = 2;
        c.ride = .017;
        c.droop = .016;
        c.wing = .003;
        break;
    }
    return c;
}
static const RCSetting settings[RC_TUNES] = {
    {"Motor", "", "Higher kV raises free speed and reduces torque per amp.", 0, 5, 1},
    {"Pinion", "T", "A larger pinion gives more rollout per motor turn.", 14, 32, 1},
    {"Spur", "T", "More teeth increase reduction and wheel torque.", 60, 90, 1},
    {"Slipper", "N m", "Limit total wheel torque through the friction clutch.", .2, 1.8, .05},
    {"Differential", "", "Controls speed coupling across the driven axle.", 0, 3, 1},
    {"Front drive", "%", "Static fraction of torque sent to the front on 4WD.", 25, 75, 5},
    {"Brake", "%", "Motor braking acts through the driven hubs.", 20, 100, 5},
    {"Battery", "mAh", "Larger packs add mass and extend run time.", 3000, 8000, 250},
    {"Front spring", "N/m", "Effective wheel rate after shock leverage.", 150, 850, 25},
    {"Rear spring", "N/m", "A firm rear resists squat and rotates more readily.", 150, 850, 25},
    {"Front oil", "N s/m", "Effective damping at the front wheels.", 3, 24, 1},
    {"Rear oil", "N s/m", "Resists rear compression and rebound velocity.", 3, 24, 1},
    {"Anti-roll", "N/m", "Couples the left and right springs through roll.", 0, 220, 10},
    {"Clearance", "mm", "Preload sets static height and raises the centre of mass.", 5, 38, 1},
    {"Droop", "mm", "Available extension before a tire lifts clear.", 4, 36, 1},
    {"Tread", "", "Match the tire to the surface for lateral and drive grip.", 0, 4, 1},
    {"Camber", "°", "Negative camber tips the tops of the wheels inwards.", -4, 1, .5},
    {"Rear toe", "°", "Toe-in per side stabilizes the rear axle.", 0, 4, .5},
    {"Front mass", "%", "Move ballast towards the front for more static front load.", 32, 68, 1},
    {"Servo", "°/s", "Rate limit on steering motion at the wheels.", 160, 900, 20},
    {"Steering", "°", "Maximum central steering angle before Ackermann correction.", 18, 40, 1},
    {"Wing", "cm²", "Effective downforce area. Adds drag and rear load.", 0, 130, 5},
    {"Lower arms", "", "Stiffer arms pass more of a wheel strike into the inner pivot.", 0, 1, 1},
    {"Toe links", "", "A split link lets the wheel turn away from its commanded angle.", 0, 1, 1},
    {"Shock eyes", "", "A failed shock eye unloads the spring and damper at that corner.", 0, 1, 1},
    {"Arm pivots", "", "The inboard hinge block carries arm loads into the chassis.", 0, 1, 1}};
RCSetting rc_setting(int i) { return settings[i]; }
float rc_get(RCCar c, int i) {
    return ((float[]){c.motor,       c.pinion,      c.spur,
                      c.clutch,      c.diff,        c.drive == 2 ? 100 * c.split : c.drive == 0 ? 100 : 0,
                      100 * c.brake, c.capacity,    c.springF,
                      c.springR,     c.damperF,     c.damperR,
                      c.bar,         1000 * c.ride, 1000 * c.droop,
                      c.tire,        c.camber,      c.toe,
                      c.front * 100, c.rate,        c.maxSteer,
                      c.wing * 10000, !!(c.metal & RC_ARM), !!(c.metal & RC_LINK),
                      !!(c.metal & RC_EYE), !!(c.metal & RC_PIVOT)})[i];
}
void rc_set(RCCar *c, int i, float x) {
    if (!c || i < 0 || i >= RC_TUNES || !isfinite(x))
        return;
    x = fmaxf(settings[i].min, fminf(settings[i].max, x));
    switch (i) {
    case 0:
        c->motor = roundf(x);
        break;
    case 1:
        c->pinion = roundf(x);
        break;
    case 2:
        c->spur = roundf(x);
        break;
    case 3:
        c->clutch = x;
        break;
    case 4:
        c->diff = roundf(x);
        break;
    case 5:
        if (c->drive == 2)
            c->split = x * .01f;
        break;
    case 6:
        c->brake = x * .01f;
        break;
    case 7:
        c->mass += (x - c->capacity) * .000036f;
        c->capacity = x;
        break;
    case 8:
        c->springF = x;
        break;
    case 9:
        c->springR = x;
        break;
    case 10:
        c->damperF = x;
        break;
    case 11:
        c->damperR = x;
        break;
    case 12:
        c->bar = x;
        break;
    case 13:
        c->cg += x * .001f - c->ride;
        c->ride = x * .001f;
        break;
    case 14:
        c->droop = x * .001f;
        break;
    case 15:
        c->tire = roundf(x);
        break;
    case 16:
        c->camber = x;
        break;
    case 17:
        c->toe = x;
        break;
    case 18:
        c->front = x * .01f;
        break;
    case 19:
        c->rate = x;
        break;
    case 20:
        c->maxSteer = x;
        break;
    case 21:
        c->wing = x * .0001f;
        break;
    default: {
        int bit = 1 << (i - 22);
        c->metal = x >= .5f ? c->metal | bit : c->metal & ~bit;
        break;
    }
    }
}

// The renderer and the rigid collision envelope share the same longitudinal
// stations. Values are local metres about the centre of mass.
RCVec rc_shell(RCCar c, int i) {
    float cab = c.shape == 1 ? -.11f : .085f;
    RCVec buggy[] = {{-.51, .48, .28},       {-.36, .89, .38},      {cab - .16, 1, .5}, {cab, 1, .82},
                     {cab + .089, .92, .78}, {cab + .20, .75, .36}, {.39, .51, .31},    {.51, .35, .19}};
    RCVec truck[] = {{-.5, .88, .48},  {-.44, 1, .56}, {-.16, .98, .51}, {-.1, .94, .94},
                     {.133, .97, .94}, {.264, 1, .55}, {.44, 1, .49},    {.5, .86, .36}};
    RCVec road[] = {
        {-.5, .88, .48},  {-.43, .99, .56}, {-.33, 1, .6},    {c.shape == 6 ? -.12f : -.29f, .96, .96},
        {.081, .96, .97}, {.256, 1, .51},   {.455, .97, .42}, {.5, .81, .29}};
    RCVec p = c.shape < 3 ? buggy[i] : c.shape <= 4 ? truck[i] : road[i];
    float scale = c.shape < 3 ? c.base + .022f : c.length * .96f;
    float width = c.shape < 3 ? c.axle * .2688f : c.width * (c.shape == 3 ? .31f : .487f);
    p.x = p.x * scale + (.5f - c.front) * c.base;
    p.y *= width;
    p.z *= c.height - c.ride;
    return p;
}
float rc_shell_beam(RCCar c, float x, float width, float elevation) {
    float w = width * (1 - .60f * fmaxf(0, elevation - .4f));
    float dx = fabsf(fabsf(x - (.5f - c.front) * c.base) - c.base * .5f);
    if (c.shape >= 4 && dx < 1.36f * c.radius)
        w = fminf(w, c.axle * .5f);
    return w;
}

float rc_bead_ratio(RCCar c) { return c.shape >= 5 ? .74f : .665f; }

RCVec rc_front_lip(RCCar c) {
    RCVec nose = rc_shell(c, 7);
    float halfWidth = c.width * (c.shape == 3 ? .31f : .487f);
    return (RCVec){nose.x, c.ride - c.cg + .08f * nose.z, halfWidth * .885f};
}
