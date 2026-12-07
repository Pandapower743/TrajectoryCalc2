# TrajectoryCalc

A command-line C++ program that calculates and displays the full flight path of a projectile: maximum height, range, time of flight, and position/velocity over time, based on user-entered launch conditions.

Projectile motion shows up throughout aerospace engineering, from ballistics to rocket staging to basic trajectory planning. I built TrajectoryCalc to turn the kinematics equations from my aerospace coursework into a working tool.

## Features

- Enter initial velocity, launch angle, and initial height
- Calculates maximum height, total range, and time of flight
- Time-step table of position (x, y), velocity (vx, vy), and speed at regular intervals, ending exactly at touchdown
- Input validation: rejects non-numeric input, velocity <= 0, angles outside 0-90 degrees, negative heights, and non-positive time steps
- Export the time-step data to a CSV file for graphing in Excel
- Menu-driven, so you can run multiple trajectories in one session

## Build and Run

Requires any C++17 compiler (g++, clang++, or MSVC). Uses the standard library only.

```bash
g++ -std=c++17 -Wall -Wextra -o trajectorycalc main.cpp
./trajectorycalc
```

On Windows (MinGW): `g++ -std=c++17 -o trajectorycalc.exe main.cpp` then `trajectorycalc.exe`

## Example Session

```
=====================================
  TrajectoryCalc - Projectile Simulator
=====================================

--- Menu ---
1. New trajectory
...
Choose an option (1-5): 1
Initial velocity (m/s, > 0): 20
Launch angle (degrees, 0-90): 45
Initial height (m, >= 0): 10
Time step (s, > 0): 1

=== Flight Summary ===
Launch: 20.00 m/s at 45.00 deg from 10.00 m
Maximum height : 20.19 m
Total range    : 49.08 m
Time of flight : 3.47 s

   t (s)       x (m)       y (m)    vx (m/s)    vy (m/s)   speed (m/s)
----------------------------------------------------------------------
    0.00        0.00       10.00       14.14       14.14         20.00
    1.00       14.14       19.24       14.14        4.33         14.79
    2.00       28.28       18.66       14.14       -5.48         15.17
    3.00       42.43        8.28       14.14      -15.29         20.83
    3.47       49.08        0.00       14.14      -19.90         24.42
```

*(Add your own screenshots here, e.g. `![Menu](screenshots/menu.png)`.)*

## The Physics

Assumes constant gravity (g = 9.81 m/s^2), no air resistance, and flat ground at y = 0. With launch speed v, angle theta, and initial height h0:

- vx = v cos(theta), vy = v sin(theta)
- Position: x(t) = vx t, y(t) = h0 + vy t - (1/2) g t^2
- Velocity: vx constant, vy(t) = vy - g t
- Maximum height: h0 + vy^2 / (2g)
- Time of flight: (vy + sqrt(vy^2 + 2 g h0)) / g
- Range: vx times time of flight

## Verification

Checked against hand calculations:

| Case | Expected | Program |
|---|---|---|
| 20 m/s, 45 deg, h0 = 10 m | max height 20.19 m, flight 3.47 s, range 49.08 m | matches |
| 30 m/s, 90 deg, h0 = 0 | max height v^2/2g = 45.87 m, range 0 | matches |
| 30 m/s, 0 deg, h0 = 0 | everything 0 | matches |

## CSV Format

`t_s,x_m,y_m,vx_mps,vy_mps,speed_mps`, one row per time step, ready to chart in Excel (scatter plot of x vs. y gives the flight path).

## Limitations / Future Work

- No air resistance or drag coefficient
- Constant gravity (no altitude-dependent g)
- Possible next steps: drag model with numerical integration (Euler/RK4), ASCII or graphical path plot, unit conversion (ft, mph)

## Project Structure

```
main.cpp    - all source code
README.md   - this file
```
