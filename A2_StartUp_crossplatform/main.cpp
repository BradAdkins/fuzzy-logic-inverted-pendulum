///////////////////////////////////////////////////////////////////////////////////////////////////////////
//
//    ARTIFICIAL INTELLIGENCE 159302
//    INVERTED PENDULUM SIMULATION
//
//    Description: Inverted pendulum simulation with fuzzy logic engine and animation functions
//
//    Start-up code by:  Dr. Napoleon Reyes, n.h.reyes@massey.ac.nz
//                      Computer Science, INMS
//                      Massey University-Albany
//
///////////////////////////////////////////////////////////////////////////////////////////////////////////

#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <time.h>
#include <string>
#include <iostream>
#include <fstream>
#include <deque>
#include <set>
#include <vector>
#include <chrono>
#include <sstream>
#include <algorithm>
#include <cctype>
#include <iomanip>

#include "sprites.h"
#include "transform.h"
#include "fuzzylogic.h"

#if defined __unix__ || defined __APPLE__
  #include <graphics.h>
#elif defined __WIN32__
  #include <windows.h>
  #include "graphics.h"
#endif

using namespace std;

// === Toggle: true => export surface CSV; false => run interactive sim
static const bool GENERATE_SURFACE = true;

// ===========================================================================
// Global Variables
// ===========================================================================
bool DEBUG_MODE = false;
float WORLD_MAXX, WORLD_MAXY;
int fieldX1, fieldY1, fieldX2, fieldY2;
BoundaryType worldBoundary, deviceBoundary;
char keyPressed[5];
fuzzy_system_rec g_fuzzy_system;
float coefficient_A, coefficient_B, coefficient_C, coefficient_D;

// ===========================================================================
// Structures
// ===========================================================================
struct WorldStateType {
    void init() {
        x = 0.0f;
        x_dot = 0.0f;
        x_double_dot = 0.0f;
        angle = 0.0f;
        angle_dot = 0.0f;
        angle_double_dot = 0.0f;
        F = 0.0f;
    }

    float x, x_dot, x_double_dot;
    float angle, angle_dot, angle_double_dot;

    const float mb = 0.1f;
    const float g  = 9.8f;
    const float m  = 1.1f;
    const float l  = 0.5f;

    float F;
};

// Helper: copy only mutable dynamics (assignment operator is deleted due to const members)
static inline void copyDynamics(WorldStateType& dst, const WorldStateType& src) {
    dst.x = src.x;
    dst.x_dot = src.x_dot;
    dst.x_double_dot = src.x_double_dot;
    dst.angle = src.angle;
    dst.angle_dot = src.angle_dot;
    dst.angle_double_dot = src.angle_double_dot;
    dst.F = src.F;
}

// ===========================================================================
struct DataSetType {
    vector<float> x;
    vector<float> y;
    vector<vector<float>> z;
};

DataSetType dataSet;
int NUM_OF_DATA_POINTS = 0;

// ===========================================================================
// Utility Functions
// ===========================================================================
float getKey() {
    float F = 0.0f;
#if defined __WIN32__
    if (GetAsyncKeyState(VK_LEFT)  < 0) F = -15.0f;
    if (GetAsyncKeyState(VK_RIGHT) < 0) F =  15.0f;
#endif
    return F;
}

// ===========================================================================
// Initialize Pendulum World
// ===========================================================================
void initPendulumWorld() {
    fieldX1 = getmaxx() / 10;
    fieldX2 = getmaxx() - (getmaxx() / 10);
    fieldY1 = getmaxy() / 9;
    fieldY2 = getmaxy() - (getmaxy() / 9);

    worldBoundary.x1 = -2.4f;
    worldBoundary.y1 =  3.0f;
    worldBoundary.x2 =  2.4f;
    worldBoundary.y2 = -0.4f;

    deviceBoundary.x1 = fieldX1;
    deviceBoundary.y1 = fieldY1;
    deviceBoundary.x2 = fieldX2;
    deviceBoundary.y2 = fieldY2;

    WORLD_MAXX = worldBoundary.x2 - worldBoundary.x1;
    WORLD_MAXY = worldBoundary.y2 - worldBoundary.y1;
}

// ===========================================================================
// Drawing Functions
// ===========================================================================
void drawInvertedPendulumWorld() {
    setcolor(WHITE);
    rectangle(
        xDev(worldBoundary, deviceBoundary, worldBoundary.x1),
        yDev(worldBoundary, deviceBoundary, worldBoundary.y1),
        xDev(worldBoundary, deviceBoundary, worldBoundary.x2),
        yDev(worldBoundary, deviceBoundary, worldBoundary.y2));

    settextstyle(SMALL_FONT, HORIZ_DIR, 7);
    settextjustify(CENTER_TEXT, CENTER_TEXT);

    setcolor(WHITE);
    outtextxy((deviceBoundary.x1 + deviceBoundary.x2) / 2, deviceBoundary.y1 - 3 * textheight("H"), "INVERTED PENDULUM");
    outtextxy((deviceBoundary.x1 + deviceBoundary.x2) / 2, deviceBoundary.y1 - 2 * textheight("H"), "FUZZY LOGIC CONTROLLER");
    settextstyle(SMALL_FONT, HORIZ_DIR, 5);
    outtextxy(deviceBoundary.x2 - textwidth("START-UP CODE by:  n.h.reyes@massey.ac.nz"),
              deviceBoundary.y2 + textheight("H"),
              "START-UP CODE by:  n.h.reyes@massey.ac.nz  (C) Massey University");
}

static void drawTimeMessage(const string& msg, const string& secondsStr) {
    settextstyle(DEFAULT_FONT, HORIZ_DIR, 2);
    setcolor(GREEN);
    settextjustify(LEFT_TEXT, CENTER_TEXT);
    outtextxy((deviceBoundary.x1 + textwidth("TIME")), deviceBoundary.y1 + (3*textheight("H")), const_cast<char*>(msg.c_str()));

    settextstyle(DEFAULT_FONT, HORIZ_DIR, 3);
    setcolor(WHITE);
    settextjustify(LEFT_TEXT, CENTER_TEXT);
    outtextxy((deviceBoundary.x1 + textwidth("TIME")), deviceBoundary.y1 + (5*textheight("H")), const_cast<char*>(secondsStr.c_str()));
}

// ===========================================================================
// Physics
// ===========================================================================
float calc_angular_acceleration(const WorldStateType &s) {
    float numerator   = s.m * s.g * sinf(s.angle)
                      - cosf(s.angle) * (s.F + s.mb * s.l * s.angle_dot * s.angle_dot * sinf(s.angle));
    float denominator = ((4.0f / 3.0f) * s.m * s.l) - (s.mb * s.l * cosf(s.angle) * cosf(s.angle));
    return (denominator == 0.0f) ? 0.0f : numerator / denominator;
}

float calc_horizontal_acceleration(const WorldStateType& s) {
    float x_double_dot = 0.0f;

    const float term = s.mb * s.l * ( (s.angle_dot * s.angle_dot) * sinf(s.angle)
                                    - s.angle_double_dot * cosf(s.angle) );
    const float numerator = s.F + term;

    if (s.m == 0.0f) return 0.0f;
    x_double_dot = numerator / s.m;
    return x_double_dot;
}

// ===========================================================================
// Simulation Runner
// ===========================================================================
void runInvertedPendulum() {
    using std::chrono::system_clock;

    WorldStateType prevState, newState;
    initPendulumWorld();

    float inputs[2];
    const float h = 0.002f;
    float externalForce = 0.0f;

    prevState.init();
    newState.init();

    Cart cart(1.0, worldBoundary.y2 + 0.125);
    Rod  rod (1.0, worldBoundary.y2 + 0.125 + 0.35);

    prevState.x     = 0.0f;
    prevState.angle = 25.0f * (3.14f/180);

    initFuzzySystem(&g_fuzzy_system);

    coefficient_A = 12.0f;
    coefficient_B = 5.0f;
    coefficient_C = 1.0f;
    coefficient_D = 0.8f;

    cout << "Controller gains set: A=" << coefficient_A
         << " B=" << coefficient_B
         << " C=" << coefficient_C
         << " D=" << coefficient_D << endl;

    bool quit = false;
    static int dbg = 0;

    while (!quit) {
        prevState.init();
        prevState.x = 0.0f;

        cout << "Enter initial angle [-60, 60], (blank/Q to exit): ";
        string line;
        if (!getline(cin, line)) { break; }
        auto is_space = [](unsigned char c){ return std::isspace(c); };
        if (line.empty() || std::all_of(line.begin(), line.end(), is_space)) { break; }
        if (line == "q" || line == "Q") break;

        double input_angle_deg = 0.0;
        {
            istringstream ss(line);
            if (!(ss >> input_angle_deg)) {
                cout << "  (Not a number — try again)\n";
                continue;
            }
        }
        if (input_angle_deg < -60.0 || input_angle_deg > 60.0) break;
        if (input_angle_deg == 0.0) input_angle_deg = 0.1;
        prevState.angle = static_cast<float>(input_angle_deg * (3.14159265 / 180.0));

        cleardevice();
        drawInvertedPendulumWorld();
        cart.setX(prevState.x);
        rod.setX(prevState.x);
        rod.setAngle(prevState.angle);
        cart.draw();
        rod.draw();
        delay(200);

        auto start = system_clock::now();
        bool done = false;

        while (!done) {
#if defined __WIN32__
            if (GetAsyncKeyState(VK_ESCAPE) < 0) done = true;
#endif
            inputs[INPUT_X] = (coefficient_A * prevState.angle) + (coefficient_B * prevState.angle_dot);
            inputs[INPUT_Y] = (coefficient_C * prevState.x)     + (coefficient_D * prevState.x_dot);

            prevState.F = fuzzy_system(inputs, g_fuzzy_system);

            externalForce = getKey();
            if (externalForce != 0.0f) prevState.F = externalForce;

            if ((++dbg % 20) == 0) {
                cout << "X=" << inputs[0]
                     << "  Y=" << inputs[1]
                     << "  F=" << prevState.F << "\n";
                if (dbg > 1000000) dbg = 0;
            }

            newState.angle_double_dot = calc_angular_acceleration(prevState);
            newState.angle_dot        = prevState.angle_dot + (h * newState.angle_double_dot);
            newState.angle            = prevState.angle + (h * newState.angle_dot);
            newState.F                = prevState.F;

            newState.x_double_dot     = calc_horizontal_acceleration(prevState);
            newState.x_dot            = prevState.x_dot + (h * newState.x_double_dot);
            newState.x                = prevState.x + (h * newState.x_dot);

            // copy only mutable fields (avoid deleted operator=)
            copyDynamics(prevState, newState);

            cleardevice();
            drawInvertedPendulumWorld();
            cart.setX(newState.x);
            rod.setX(newState.x);
            rod.setAngle(newState.angle);
            cart.draw();
            rod.draw();

            float ang_deg = prevState.angle * 180.0f / 3.14f;
            if (ang_deg > 90.0f || ang_deg < -90.0f
                || prevState.x < (worldBoundary.x1 + 0.3f)
                || prevState.x > (worldBoundary.x2 - 0.3f)) {

                auto end = system_clock::now();
                std::chrono::duration<double> elapsed = end - start;

                cout << fixed << setprecision(6)
                     << "pole fell down. time = " << elapsed.count() << " sec\n";

                std::ostringstream oss;
                oss << fixed << setprecision(6) << elapsed.count() << " sec.";
                drawTimeMessage("pole fell down.", oss.str());

                delay(800);
                done = true;
            }

            delay(5);
        }
    }

    free_fuzzy_rules(&g_fuzzy_system);
}

// ============================================================
// Control-surface generator and saver (Angle vs AngleDot -> F)
// ============================================================

void generateControlSurface_Angle_vs_Angle_Dot() {
    std::cout << "Generating control surface (Angle vs. Angle_Dot)..." << std::endl;

    NUM_OF_DATA_POINTS = 100;

    dataSet.x.resize(NUM_OF_DATA_POINTS);
    dataSet.y.resize(NUM_OF_DATA_POINTS);
    dataSet.z.assign(NUM_OF_DATA_POINTS, std::vector<float>(NUM_OF_DATA_POINTS, 0.0f));

    const float minAngle     = (-40.0f) * 3.14159265f / 180.0f;
    const float maxAngle     = ( 40.0f) * 3.14159265f / 180.0f;
    const float minAngleDot  = -3.0f;
    const float maxAngleDot  =  3.0f;

    const float angle_inc     = (maxAngle    - minAngle)    / float(NUM_OF_DATA_POINTS);
    const float angle_dot_inc = (maxAngleDot - minAngleDot) / float(NUM_OF_DATA_POINTS);

    const float h = 0.002f;

    WorldStateType prevState{}, newState{};
    prevState.init();
    newState.init();

    float angle_dot = minAngleDot;

    for (int row = 0; row < NUM_OF_DATA_POINTS; ++row) {
        dataSet.y[row] = angle_dot;
        prevState.angle_dot = angle_dot;

        float angle = minAngle;
        for (int col = 0; col < NUM_OF_DATA_POINTS; ++col) {

            prevState.x = 0.0f;
            prevState.x_dot = 0.0f;
            prevState.x_double_dot = 0.0f;

            prevState.angle = angle;
            prevState.angle_double_dot = 0.0f;
            prevState.F = 0.0f;

            if (row == 0) dataSet.x[col] = angle;

            float inputs[2];
            inputs[INPUT_X] = (coefficient_A * prevState.angle) + (coefficient_B * prevState.angle_dot);
            inputs[INPUT_Y] = (coefficient_C * prevState.x)     + (coefficient_D * prevState.x_dot);

            newState.angle_double_dot = calc_angular_acceleration(prevState);
            newState.angle_dot        = prevState.angle_dot + (h * newState.angle_double_dot);
            newState.angle            = prevState.angle + (h * newState.angle_dot);
            newState.F                = prevState.F;

            newState.x_double_dot     = calc_horizontal_acceleration(prevState);
            newState.x_dot            = prevState.x_dot + (h * newState.x_double_dot);
            newState.x                = prevState.x + (h * newState.x_dot);

            // copy only mutable fields (avoid deleted operator=)
            copyDynamics(prevState, newState);

            inputs[INPUT_X] = (coefficient_A * prevState.angle) + (coefficient_B * prevState.angle_dot);
            inputs[INPUT_Y] = (coefficient_C * prevState.x)     + (coefficient_D * prevState.x_dot);

            const float F = fuzzy_system(inputs, g_fuzzy_system);
            dataSet.z[row][col] = F;

            angle += angle_inc;
        }
        angle_dot += angle_dot_inc;
    }

    std::cout << "done collecting data." << std::endl;
}

#include <fstream>

void saveDataToFile(const char* filename) {
    std::cout << "Saving control surface to file: " << filename << "..." << std::endl;

    std::ofstream out(filename, std::ios::out | std::ios::trunc);
    if (!out) {
        std::cerr << "ERROR: could not open " << filename << " for writing.\n";
        return;
    }

    out << " ,";
    for (int col = 0; col < NUM_OF_DATA_POINTS; ++col) {
        out << dataSet.x[col];
        if (col < NUM_OF_DATA_POINTS - 1) out << ",";
    }
    out << "\n";

    for (int row = 0; row < NUM_OF_DATA_POINTS; ++row) {
        out << dataSet.y[row] << ",";
        for (int col = 0; col < NUM_OF_DATA_POINTS; ++col) {
            out << dataSet.z[row][col];
            if (col < NUM_OF_DATA_POINTS - 1) out << ",";
        }
        out << "\n";
    }

    out.close();
    std::cout << "Data set saved (" << filename << ")\n";
}

// ===========================================================================
// Main
// ===========================================================================
int main(void) {
#if defined __WIN32__
    int graphDriver = 0, graphMode = 0;
    initgraph(&graphDriver, &graphMode, "", 800, 600);
#endif

    try {
        if (GENERATE_SURFACE) {
            initFuzzySystem(&g_fuzzy_system);

            coefficient_A = 12.0f;
            coefficient_B = 5.0f;
            coefficient_C = 1.0f;
            coefficient_D = 0.8f;

            generateControlSurface_Angle_vs_Angle_Dot();
            saveDataToFile("data_angle_vs_angle_dot.txt");

            free_fuzzy_rules(&g_fuzzy_system);
            std::cout << "Surface exported to data_angle_vs_angle_dot.txt\n";
        } else {
            runInvertedPendulum();
        }
    } catch (...) {
        std::cout << "Exception caught!\n";
    }

#if defined __WIN32__
    closegraph();
#endif
    return 0;
}
