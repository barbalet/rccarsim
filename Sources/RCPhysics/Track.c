#include "Internal.h"

// Orthogonal control polygons with tangent circular fillets. Layout units are metres.
typedef struct {
    float x, z, r;
} Turn;
static const Turn coast[] = {{-16, -10, 3.5}, {16, -10, 4},  {16, 10, 3}, {6, 10, 3},
                             {6, -2, 2.9},    {-1, -2, 2.9}, {-1, 10, 3}, {-16, 10, 4}};
static const Turn hall[] = {{-12, -7, 2.7}, {12, -7, 4}, {12, 1, 4}, {1, 1, 2.2}, {1, 7, 2.3}, {-12, 7, 3}};
static const Turn garden[] = {{-11, -8, 2}, {11, -8, 2.5}, {11, 8, 2.7}, {1, 8, 2},
                              {1, 2, 1.8},  {6, 2, 1.8},   {6, -3, 1.8}, {-6, -3, 1.9},
                              {-6, 2, 1.8}, {-2, 2, 1.6},  {-2, 8, 2},   {-11, 8, 2.7}};
static V point(Turn t) { return vec(t.x, 0, t.z); }
typedef struct {
    V a, b, center;
    float straight, arc, turn, start;
} Section;
static float smooth(float t) {
    t = clamp(t, 0, 1);
    return t * t * (3 - 2 * t);
}
// A rounded approach with a sharp lip, flat deck and descending landing.
static float ramp(float x, float h, float run, float deck) {
    if (x < 0 || x > 2 * run + deck)
        return 0;
    float a = fminf(x, 2 * run + deck - x) / run;
    return a >= 1 ? h : h * a * a * (1.65f - .65f * a);
}
void make_track(RCSim *g, int k) {
    const Turn *p = k == 0 ? coast : k == 1 ? hall : garden;
    int n = k == 0 ? 8 : k == 1 ? 6 : 12;
    g->region = k;
    g->track = ((RCCourse[]){
        {"US", "Sierra Downs", "Outdoor dirt", "Long straight  /  Tabletop  /  Rhythm", 0, 2.9, 0, 1},
        {"UK", "Foundry Hall", "Indoor carpet", "Wall ride  /  Twin ramps  /  Rollers", 0, 2.55, 0, 0},
        {"JP", "Kashiwa Arena", "Indoor carpet", "Switchbacks  /  Low jumps  /  Hairpin", 0, 2.18, 0,
         0}})[k];
    Section sections[16];
    float length = 0;
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        V v = unit(sub(point(p[j]), point(p[i]))), w = unit(sub(point(p[(j + 1) % n]), point(p[j])));
        V a = madd(point(p[i]), v, p[i].r), b = madd(point(p[j]), v, -p[j].r);
        float straight = dot(sub(b, a), v), arc = p[j].r * M_PI_2;
        sections[i] = (Section){a, b, madd(b, w, p[j].r), straight, arc, -cross(v, w).y, length};
        length += straight + arc;
    }
    int count = ceilf(length / .045f);
    g->track.count = count;
    g->track.length = length;
    g->spacing = length / count;
    int j = 0;
    for (int i = 0; i < count; i++) {
        float s = i * g->spacing;
        if (j + 1 < n && s >= sections[j + 1].start)
            j++;
        Section e = sections[j];
        float t = s - e.start;
        V center, f;
        float curve = 0, bank = 0, h = 0;
        if (t < e.straight) {
            f = unit(sub(e.b, e.a));
            center = madd(e.a, f, t);
        } else {
            float a = (t - e.straight) / e.arc * M_PI_2 * e.turn;
            V d = sub(e.b, e.center);
            V r = vec(d.x * cosf(a) - d.z * sinf(a), 0, d.x * sinf(a) + d.z * cosf(a));
            center = add(e.center, r);
            curve = e.turn / len(d);
            f = unit(vec(-r.z * e.turn, 0, r.x * e.turn));
        }
        if (k == 1) {
            float x = s - sections[0].straight;
            bank = RAD * 88 * smooth((x + 1.3f) / 6) * smooth((4 * M_PI + 1.3f - x) / 6);
            if (j == 2)
                h = ramp(t - .35f, .145f, .99f, .55f) + ramp(t - 2.95f, .112f, .76f, .31f);
            if (j == 4)
                for (int m = 0; m < 3; m++)
                    h += ramp(t - .7f - m * 1.95f, .061f, .88f, .08f);
        } else if (k == 0) {
            if (j == 1)
                h = ramp(t - 1.15f, .29f, 1.85f, 1.58f);
            if (j == 6)
                for (int m = 0; m < 3; m++)
                    h += ramp(t - .2f - m * 2.52f, .112f, 1.14f, .2f);
            if (j == 7)
                h = ramp(t - 1.1f, .215f, 1.55f, 1.6f);
            bank = .13f * sign(curve) * smooth((t - e.straight) / 1.3f) *
                   smooth((e.arc + e.straight - t) / 1.3f);
            h += .0017f * sinf(i * 2 * M_PI * 147 / count) + .001f * sinf(i * 2 * M_PI * 266 / count);
        } else if (j == 1)
            h = ramp(t - 1.1f, .09f, 1.12f, .72f) + ramp(t - 5.7f, .068f, 1.02f, .4f);
        center.y = h;
        V right = vec(-f.z * cosf(bank), -sinf(bank), f.x * cosf(bank));
        g->road[i] = (RCRoad){center, right, cross(right, f), f, s, bank, curve, h};
    }
    for (int i = 0; i < count; i++) {
        RCRoad *a = &g->road[i];
        a->forward = unit(sub(g->road[(i + 1) % count].center, g->road[(i + count - 1) % count].center));
        a->normal = unit(cross(a->right, a->forward));
    }
}
RCCourse rc_course(const RCSim *g) { return g->track; }
RCRoad rc_sample(const RCSim *g, int i) { return g->road[i % g->track.count]; }
RCRoad rc_road(const RCSim *g, float s) {
    s = wrap(s, g->track.length);
    float u = s / g->spacing;
    int i = (int)u;
    float t = u - i;
    RCRoad a = rc_sample(g, i), b = rc_sample(g, i + 1);
    V r = unit(lerp(a.right, b.right, t)), f = unit(lerp(a.forward, b.forward, t));
    return (RCRoad){lerp(a.center, b.center, t), r,       unit(cross(r, f)),     f, s,
                    mix(a.bank, b.bank, t),      a.curve, mix(a.jump, b.jump, t)};
}
// Closest point on a ruled ribbon. Include twist of the cross-section when
// computing the local tangent. A high line on a transition has its own slope.
Patch project(const RCSim *g, V p, float guess) {
    Patch t = {0};
    for (int n = 0; n < 3; n++) {
        float s = wrap(guess, g->track.length), u = s / g->spacing;
        int i = (int)u;
        float a = u - i;
        const RCRoad *l = &g->road[i % g->track.count], *r = &g->road[(i + 1) % g->track.count];
        V c = lerp(l->center, r->center, a);
        t.r = unit(lerp(l->right, r->right, a));
        t.d = dot(sub(p, c), t.r);
        t.pos = madd(c, t.r, t.d);
        V dir = madd(sub(r->center, l->center), sub(r->right, l->right), t.d);
        float error = dot(sub(p, t.pos), dir) / fmaxf(.0002f, dot(dir, dir)) * g->spacing;
        if (n < 2 && fabsf(error) > .0002f) {
            guess += clamp(error, -.65f, .65f);
            continue;
        }
        t.up = unit(cross(t.r, dir));
        t.f = cross(t.up, t.r);
        t.gap = dot(sub(p, t.pos), t.up);
        t.s = s;
        break;
    }
    return t;
}
