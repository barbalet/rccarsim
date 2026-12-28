#include "Internal.h"

// Calibratable impulse capacities in N s for a 1/10-scale corner, not
// material strengths in Pa. Scale the joints with the size of the upright.
static float sizeFactor(const Driver *d, int i) {
    float r = i < 2 ? d->car.frontRadius : d->car.radius;
    return clamp(sqrtf(r / .042f), .83f, 1.16f);
}

float impactReturn(const Driver *d, int part, float impulse) {
    if (part >= 4)
        return 1;
    const RCDamage *w = &d->w[part].damage;
    int alloy = rc_material(d->car, part) & RC_ARM;
    float capacity = sizeFactor(d, part) * (alloy ? 5.1f : 2.85f);
    float yield = clamp(impulse / capacity - .65f + .35f * w->arm, 0, 1);
    return (1 - yield * (alloy ? .42f : .73f)) * (w->failed ? .64f : 1);
}

// Sum only actual impulses, never solver iterations, projected overlaps,
// or playback events. Lever arm about the steering axis gives a yaw impulse.
void transmit(Driver *d, int part, V point, V impulse) {
    RCBasis b = d->state.basis;
    V j = local(b, impulse);
    if (part < 4) {
        Strike *s = &d->strikes[part];
        s->wheel = add(s->wheel, j);
        V r = local(b, sub(point, d->w[part].hub));
        float scrub = (part & 1 ? 1 : -1) * .011f;
        s->steering += (r.z + scrub) * j.x - r.x * j.z;
        return;
    }
    // Loads entering the tub or a bumper are shared by the nearby mounts.
    // A narrow hit on an exposed arm reaches its pivot more directly.
    V p = local(b, sub(point, d->state.position));
    int end = p.x < (.5f - d->car.front) * d->car.base;
    if (part != BODY + 7)
        d->skin[end] = madd(d->skin[end], j, (part == 12 || part == 13) ? .69f : 1);
    float front = clamp(d->car.front + p.x / d->car.base, 0, 1);
    float right = clamp(.5f + p.z / d->car.axle, 0, 1);
    float load = len(j) * (part == 15 || part == 16 ? .87f : .42f);
    for (int i = 0; i < 4; ++i)
        d->strikes[i].mount += load * (i < 2 ? front : 1 - front) * (i & 1 ? right : 1 - right);
}

// One sufficiently violent overload fails immediately. Smaller overloads
// accumulate permanent damage, with an endurance floor for normal running.
static void overload(float *wear, float demand, float limit, int bit, int metal, int *failed) {
    if (*failed & bit)
        return;
    float ratio = demand / (limit * (metal & bit ? 1.85f : 1));
    if (ratio <= .48f)
        return;
    *wear = fminf(1, *wear + sq((ratio - .48f) / .52f));
    if (*wear >= 1)
        *failed |= bit;
}

void settleDamage(Driver *d) {
    for (int i = 0; i < 4; i++) {
        int metal = rc_material(d->car, i);
        Strike s = d->strikes[i];
        d->strikes[i] = (Strike){0};
        RCDamage *w = &d->w[i].damage;
        float side = i & 1 ? 1 : -1;
        // A free wheel absorbs vertical motion. Only the stop reaction
        // and the smaller direct shock path load the shock eye.
        float vertical = fabsf(s.stop) + .18f * fabsf(s.wheel.y);
        float arm = hypotf(s.wheel.x, .78f * s.wheel.z);
        float tie = fabsf(s.steering) / .022f;
        float pivot = s.mount + (metal & RC_ARM ? .98f : .55f) * arm + .38f * vertical;
        float size = sizeFactor(d, i);
        int old = w->failed;
        overload(&w->arm, arm, 3.05f * size, RC_ARM, metal, &w->failed);
        overload(&w->link, tie, 3.05f * size, RC_LINK, metal, &w->failed);
        overload(&w->eye, vertical, 1.42f * size, RC_EYE, metal, &w->failed);
        overload(&w->pivot, pivot, 3.55f * size, RC_PIVOT, metal, &w->failed);
        if (w->failed != old) {
            d->state.impact = .38f;
            if (!old || ((w->failed ^ old) & RC_LINK))
                d->skew[i] = fabsf(s.steering) > .001f ? -sign(s.steering) : side;
        }
        // Reversible compliance decays. Permanent kinks and loss of
        // alignment develop over several ticks instead of snapping the
        // tire collider through a neighbor after the contact solve.
        float twist = -s.steering * (metal & RC_LINK ? .30f : .87f);
        d->flex[i] = clamp(d->flex[i] * .91f + twist, -.105f, .105f);
        int broken = w->failed & ~metal;
        float toe = w->link * (metal & RC_LINK ? .057f : .035f);
        if (broken & RC_LINK)
            toe = .21f;
        float bend = fmaxf(w->arm, w->pivot);
        toe += bend * (broken & (RC_ARM | RC_PIVOT) ? .102f : .036f);
        float lean = bend * (broken & (RC_ARM | RC_PIVOT) ? .31f : .105f);
        float direction = d->skew[i] ? d->skew[i] : side;
        w->toe += .085f * (direction * toe + d->flex[i] - w->toe);
        w->lean += .06f * (-side * lean - w->lean);
    }
}

float cornerSupport(const Driver *d, int i) {
    if (missing(d, i))
        return 0;
    const RCDamage *w = &d->w[i].damage;
    int broken = w->failed & ~rc_material(d->car, i);
    if (broken & RC_EYE)
        return 0;
    if (broken & (RC_ARM | RC_PIVOT))
        return .23f;
    return 1 - .22f * w->eye - .14f * fmaxf(w->arm, w->pivot);
}
