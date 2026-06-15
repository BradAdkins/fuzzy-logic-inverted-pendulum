#include <cstdlib>
#include <cmath>
#include "fuzzylogic.h"

static inline float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

/*
  Inputs are Yamakawa combined signals:
    X = A*theta + B*theta_dot
    Y = C*x     + D*x_dot

  Both inputs use 5 fuzzy sets: NL, NS, ZE, PS, PL.
  Rule base is 25 rules (5×5), symmetric, with X doing strong tilt correction
  and Y adding a centering bias.
*/

// ---------------- MEMBERSHIP FUNCTIONS ----------------

// Tuned universes after scaling (X, Y):
//   -4 .... -3 .... -2 .... -1 .... 0 .... 1 .... 2 .... 3 .... 4
// Edge sets are shoulders; center three are trapezoids (triangular-ish).
//
// Notes (tuning choices):
// • ZE is made tighter so small angles/velocities trigger restoring force.
// • NS/PS are closer to ZE so controller responds earlier around 0.
// • NL/PL shoulders start a bit earlier for stronger response at larger errors.

static void init_input_memberships(fuzzy_system_rec* fl, int idx)
{
    const int NL = in_nl, NS = in_ns, ZE = in_ze, PS = in_ps, PL = in_pl;

    // Left shoulder (very negative)
    fl->inp_mem_fns[idx][NL] = init_trapz(-4.0f, -2.8f, 0.0f, 0.0f, left_trapezoid);

    // Negative small
    fl->inp_mem_fns[idx][NS] = init_trapz(-2.6f, -1.6f, -0.6f, 0.0f, regular_trapezoid);

    // Zero (tighter)
    fl->inp_mem_fns[idx][ZE] = init_trapz(-0.40f, -0.05f, 0.05f, 0.40f, regular_trapezoid);

    // Positive small
    fl->inp_mem_fns[idx][PS] = init_trapz(0.0f, 0.6f, 1.6f, 2.6f, regular_trapezoid);

    // Right shoulder (very positive)
    fl->inp_mem_fns[idx][PL] = init_trapz(2.8f, 4.0f, 0.0f, 0.0f, right_trapezoid);
}

void initMembershipFunctions(fuzzy_system_rec *fl)
{
    init_input_memberships(fl, INPUT_X);
    init_input_memberships(fl, INPUT_Y);
}

// ---------------- RULE BASE (25 rules) ----------------
//
// Output singletons are ordered: nvl < nl < nm < ns < ze < ps < pm < pl < pvl
//
// Intuition:
//  • If X>0 (tilt drifts to +right), apply negative force to push cart left.
//  • Y biases to re-center the cart, without overpowering X near large tilts.

static inline short OUT(int idx) { return (short)idx; }

static void set_rule(rule& r, short xSet, short ySet, short outSet)
{
    r.inp_index[0]     = INPUT_X;
    r.inp_index[1]     = INPUT_Y;
    r.inp_fuzzy_set[0] = xSet;
    r.inp_fuzzy_set[1] = ySet;
    r.out_fuzzy_set    = outSet;
}

void initFuzzyRules(fuzzy_system_rec *fl)
{
    const int NL = in_nl, NS = in_ns, ZE = in_ze, PS = in_ps, PL = in_pl;

    const short outMap[5][5] = {
        //           Y=NL          Y=NS          Y=ZE          Y=PS          Y=PL
        /*X=NL*/ { OUT(out_pvl),  OUT(out_pl),  OUT(out_pm),  OUT(out_ps),  OUT(out_ze)  },
        /*X=NS*/ { OUT(out_pl),   OUT(out_pm),  OUT(out_ps),  OUT(out_ze),  OUT(out_ns)  },
        /*X=ZE*/ { OUT(out_pm),   OUT(out_ps),  OUT(out_ze),  OUT(out_ns),  OUT(out_nm)  },
        /*X=PS*/ { OUT(out_ps),   OUT(out_ze),  OUT(out_ns),  OUT(out_nm),  OUT(out_nl)  },
        /*X=PL*/ { OUT(out_ze),   OUT(out_ns),  OUT(out_nm),  OUT(out_nl),  OUT(out_nvl) }
    };

    int k = 0;
    for (int x = NL; x <= PL; ++x) {
        for (int y = NL; y <= PL; ++y) {
            set_rule(fl->rules[k++], (short)x, (short)y, outMap[x][y]);
        }
    }
}

// ---------------- SYSTEM INIT ----------------

void initFuzzySystem (fuzzy_system_rec *fl)
{
    fl->no_of_inputs      = 2;
    fl->no_of_rules       = 25;
    fl->no_of_inp_regions = 5;
    fl->no_of_outputs     = 9;

    // Stronger singleton outputs (Newtons) for faster correction.
    // This pairs well with the tightened ZE and typical A,B,C,D gains
    // (e.g., A≈8–10, B≈4–5, C≈0.9–1.2, D≈0.6–0.8).
fl->output_values[out_nvl] = -220.0f;
fl->output_values[out_nl ] = -160.0f;
fl->output_values[out_nm ] = -110.0f;
fl->output_values[out_ns ] =  -60.0f;
fl->output_values[out_ze ] =    0.0f;
fl->output_values[out_ps ] =  +60.0f;
fl->output_values[out_pm ] = +110.0f;
fl->output_values[out_pl ] = +160.0f;
fl->output_values[out_pvl] = +220.0f;


    // Allocate and initialize rules + MFs
    fl->rules = (rule*) std::malloc((size_t)(25 * sizeof(rule)));
    initFuzzyRules(fl);
    initMembershipFunctions(fl);
}

// ---------------- Engine helpers (unchanged) ----------------

trapezoid init_trapz (float x1,float x2,float x3,float x4, trapz_type typ)
{
    trapezoid trz;
    trz.a = x1; trz.b = x2; trz.c = x3; trz.d = x4; trz.tp = typ;
    switch (trz.tp) {
        case regular_trapezoid:
            trz.l_slope = 1.0f / (trz.b - trz.a);
            trz.r_slope = 1.0f / (trz.c - trz.d);
            break;
        case left_trapezoid:
            trz.r_slope = 1.0f / (trz.a - trz.b);
            trz.l_slope = 0.0f;
            break;
        case right_trapezoid:
            trz.l_slope = 1.0f / (trz.b - trz.a);
            trz.r_slope = 0.0f;
            break;
    }
    return trz;
}

float trapz(float x, trapezoid trz)
{
    switch (trz.tp) {
        case left_trapezoid:
            if (x <= trz.a) return 1.0f;
            if (x >= trz.b) return 0.0f;
            return trz.r_slope * (x - trz.b);
        case right_trapezoid:
            if (x <= trz.a) return 0.0f;
            if (x >= trz.b) return 1.0f;
            return trz.l_slope * (x - trz.a);
        case regular_trapezoid:
            if ((x <= trz.a) || (x >= trz.d)) return 0.0f;
            if ((x >= trz.b) && (x <= trz.c)) return 1.0f;
            if ((x >= trz.a) && (x <= trz.b)) return trz.l_slope * (x - trz.a);
            if ((x >= trz.c) && (x <= trz.d)) return trz.r_slope * (x - trz.d);
    }
    return 0.0f;
}

float min_of(float values[], int n)
{
    float v = values[0];
    for (int i = 1; i < n; ++i) if (values[i] < v) v = values[i];
    return v;
}

float fuzzy_system (float inputs[], fuzzy_system_rec fl)
{
    float mu[2][MAX_NO_OF_INP_REGIONS] = {{0}};
    for (int r = 0; r < fl.no_of_inp_regions; ++r) {
        mu[0][r] = trapz(inputs[0], fl.inp_mem_fns[INPUT_X][r]);
        mu[1][r] = trapz(inputs[1], fl.inp_mem_fns[INPUT_Y][r]);
    }

    double num = 0.0, den = 0.0;
    for (int k = 0; k < fl.no_of_rules; ++k) {
        const rule& R = fl.rules[k];
        const float ax = mu[0][ R.inp_fuzzy_set[0] ];
        const float ay = mu[1][ R.inp_fuzzy_set[1] ];
        const float w  = (ax < ay) ? ax : ay;     
        const float z  = fl.output_values[ R.out_fuzzy_set ];
        num += (double)w * (double)z;
        den += (double)w;
    }

    if (den < TOO_SMALL) return 0.0f;
    float F = (float)(num / den);

    return clampf(F, -220.0f, 220.0f);
}

void free_fuzzy_rules (fuzzy_system_rec *fz)
{
    if (fz && fz->rules) {
        std::free(fz->rules);
        fz->rules = nullptr;
    }
}
