// TrajectoryCalc - a command-line projectile motion simulator
// Ignores air resistance; assumes constant gravity (9.81 m/s^2) and flat ground at y = 0.

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

const double GRAVITY = 9.81;               // m/s^2
const double PI = 3.14159265358979323846;

// One point along the flight path.
struct TrajectoryPoint {
    double t;   // time (s)
    double x;   // horizontal position (m)
    double y;   // height (m)
    double vx;  // horizontal velocity (m/s)
    double vy;  // vertical velocity (m/s)
    double speed() const { return std::sqrt(vx * vx + vy * vy); }
};

// Launch conditions entered by the user.
struct LaunchConditions {
    double velocity;     // initial speed (m/s)
    double angleDeg;     // launch angle above horizontal (degrees)
    double height;       // initial height above ground (m)
};

// Summary results for a flight.
struct FlightSummary {
    double maxHeight;
    double range;
    double timeOfFlight;
};

double toRadians(double deg) { return deg * PI / 180.0; }

// ---------- Core physics ----------

FlightSummary calculateSummary(const LaunchConditions& lc) {
    double theta = toRadians(lc.angleDeg);
    double vx = lc.velocity * std::cos(theta);
    double vy = lc.velocity * std::sin(theta);

    FlightSummary s;
    // Highest point: vy reaches 0 at t = vy/g (only counts if launched upward).
    s.maxHeight = lc.height + (vy > 0 ? (vy * vy) / (2.0 * GRAVITY) : 0.0);
    // Landing: solve h0 + vy*t - 0.5*g*t^2 = 0 for the positive root.
    s.timeOfFlight = (vy + std::sqrt(vy * vy + 2.0 * GRAVITY * lc.height)) / GRAVITY;
    s.range = vx * s.timeOfFlight;
    return s;
}

TrajectoryPoint pointAtTime(const LaunchConditions& lc, double t) {
    double theta = toRadians(lc.angleDeg);
    double vx0 = lc.velocity * std::cos(theta);
    double vy0 = lc.velocity * std::sin(theta);

    TrajectoryPoint p;
    p.t = t;
    p.x = vx0 * t;
    p.y = lc.height + vy0 * t - 0.5 * GRAVITY * t * t;
    p.vx = vx0;
    p.vy = vy0 - GRAVITY * t;
    if (p.y < 0.0 && std::fabs(p.y) < 1e-9) p.y = 0.0;  // clean up rounding noise
    return p;
}

// Samples the flight every dt seconds, always ending exactly at touchdown.
std::vector<TrajectoryPoint> simulate(const LaunchConditions& lc, double dt,
                                      const FlightSummary& summary) {
    std::vector<TrajectoryPoint> points;
    for (double t = 0.0; t < summary.timeOfFlight; t += dt) {
        points.push_back(pointAtTime(lc, t));
    }
    TrajectoryPoint landing = pointAtTime(lc, summary.timeOfFlight);
    landing.y = 0.0;
    points.push_back(landing);
    return points;
}

// ---------- Input helpers ----------

// Reads a number in [minVal, maxVal]; re-prompts until valid.
double readNumber(const std::string& prompt, double minVal, double maxVal,
                  bool minExclusive = false) {
    while (true) {
        std::cout << prompt;
        double value;
        if (!(std::cin >> value)) {
            if (std::cin.eof()) {  // input stream closed: exit instead of looping forever
                std::cout << "\nInput ended. Goodbye!\n";
                std::exit(0);
            }
            std::cin.clear();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
            std::cout << "  Invalid input: please enter a number.\n";
            continue;
        }
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        bool tooLow = minExclusive ? (value <= minVal) : (value < minVal);
        if (tooLow || value > maxVal) {
            std::cout << std::defaultfloat << "  Out of range: must be "
                      << (minExclusive ? "greater than " : "at least ") << minVal;
            if (maxVal <= 1000.0) std::cout << " and at most " << maxVal;
            std::cout << ".\n";
            continue;
        }
        return value;
    }
}

LaunchConditions readLaunchConditions() {
    LaunchConditions lc;
    lc.velocity = readNumber("Initial velocity (m/s, > 0): ", 0.0, 1e6, true);
    lc.angleDeg = readNumber("Launch angle (degrees, 0-90): ", 0.0, 90.0);
    lc.height   = readNumber("Initial height (m, >= 0): ", 0.0, 1e9);
    return lc;
}

// ---------- Output ----------

void printSummary(const LaunchConditions& lc, const FlightSummary& s) {
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "\n=== Flight Summary ===\n"
              << "Launch: " << lc.velocity << " m/s at " << lc.angleDeg
              << " deg from " << lc.height << " m\n"
              << "Maximum height : " << s.maxHeight << " m\n"
              << "Total range    : " << s.range << " m\n"
              << "Time of flight : " << s.timeOfFlight << " s\n";
}

void printTable(const std::vector<TrajectoryPoint>& pts) {
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "\n" << std::setw(8) << "t (s)" << std::setw(12) << "x (m)"
              << std::setw(12) << "y (m)" << std::setw(12) << "vx (m/s)"
              << std::setw(12) << "vy (m/s)" << std::setw(14) << "speed (m/s)" << "\n";
    std::cout << std::string(70, '-') << "\n";
    for (const auto& p : pts) {
        std::cout << std::setw(8) << p.t << std::setw(12) << p.x << std::setw(12) << p.y
                  << std::setw(12) << p.vx << std::setw(12) << p.vy
                  << std::setw(14) << p.speed() << "\n";
    }
}

bool exportCSV(const std::string& filename, const std::vector<TrajectoryPoint>& pts) {
    std::ofstream out(filename);
    if (!out) return false;
    out << "t_s,x_m,y_m,vx_mps,vy_mps,speed_mps\n";
    out << std::fixed << std::setprecision(4);
    for (const auto& p : pts) {
        out << p.t << "," << p.x << "," << p.y << ","
            << p.vx << "," << p.vy << "," << p.speed() << "\n";
    }
    return true;
}

// ---------- Menu ----------

int main() {
    std::cout << "=====================================\n"
              << "  TrajectoryCalc - Projectile Simulator\n"
              << "=====================================\n"
              << "(No air resistance, g = " << GRAVITY << " m/s^2, flat ground)\n";

    bool haveData = false;
    LaunchConditions lc{};
    FlightSummary summary{};
    std::vector<TrajectoryPoint> points;

    while (true) {
        std::cout << "\n--- Menu ---\n"
                  << "1. New trajectory\n"
                  << "2. Show summary of current trajectory\n"
                  << "3. Show time-step table\n"
                  << "4. Export current trajectory to CSV\n"
                  << "5. Quit\n";
        int choice = static_cast<int>(readNumber("Choose an option (1-5): ", 1, 5));

        if (choice == 1) {
            lc = readLaunchConditions();
            double dt = readNumber("Time step (s, > 0): ", 0.0, 1e6, true);
            summary = calculateSummary(lc);
            points = simulate(lc, dt, summary);
            haveData = true;
            printSummary(lc, summary);
            printTable(points);
        } else if (choice == 5) {
            std::cout << "Goodbye!\n";
            break;
        } else if (!haveData) {
            std::cout << "No trajectory yet. Choose option 1 first.\n";
        } else if (choice == 2) {
            printSummary(lc, summary);
        } else if (choice == 3) {
            printTable(points);
        } else if (choice == 4) {
            std::cout << "Filename (e.g. trajectory.csv): ";
            std::string name;
            std::getline(std::cin, name);
            if (name.empty()) name = "trajectory.csv";
            if (exportCSV(name, points))
                std::cout << "Saved " << points.size() << " rows to " << name << "\n";
            else
                std::cout << "Error: could not write to " << name << "\n";
        }
    }
    return 0;
}
