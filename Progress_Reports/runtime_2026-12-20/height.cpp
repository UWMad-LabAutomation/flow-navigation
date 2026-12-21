// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
// Offline exercise of the HeightCritic refresh and trajectory collision loop.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iostream>
#include <random>
#include <sys/resource.h>
#include <thread>
#include <vector>
#include "robot_costmap_plugins/height_map.hpp"

using Clock = std::chrono::steady_clock;
using Milliseconds = std::chrono::duration<double, std::milli>;
using robot_costmap_plugins::HeightMap;

int main(int argc, char ** argv)
{
  if (argc != 2) {return 1;}
  HeightMap map;
  int width, height;
  double ox, oy;
  if (!(std::ifstream(argv[1]) >> width >> height >> ox >> oy)) {return 2;}
  nav2_costmap_2d::Costmap2D grid(width, height, .05, ox, oy, 0);
  const auto start = Clock::now();
  map.load(argv[1]);
  map.setLift(0);
  std::cout << "load_ms " << Milliseconds(Clock::now() - start).count() << '\n';
  struct Sample {float x, y, yaw;};
  std::vector<Sample> poses;
  std::mt19937 rng(123);
  std::uniform_real_distribution<double> noise(-1., 1.);
  for (int i = 0; i < 1000; ++i) {
    const double vx = .16 * noise(rng), vy = .35 + .22 * noise(rng), w = .4 * noise(rng);
    for (int j = 0; j < 48; ++j) {
      const double t = .05 * (j + 1);
      poses.push_back({float(-2.6 + vx * t), float(.9 - vy * t), float(-M_PI / 2 + w * t)});
    }
  }
  for (int marks : {0, 8, 40, 160}) {
    grid.resetMap(0, 0, width, height);
    for (int k = 0; k < marks; ++k) {
      // A row across the path, then scattered marks away from the spawn.
      if (k < 8) {
        unsigned int i, j;
        if (grid.worldToMap(-2.75 + .05 * k, -.50, i, j)) {grid.setCost(i, j, 254);}
      } else {
        const int i = rng() % width, j = rng() % height;
        if (std::abs(ox + (i + .5) * .05 + 2.6) < .6 && oy + (j + .5) * .05 > -.5) {
          --k;
          continue;
        }
        grid.setCost(i, j, k % 2 ? 254 : 255);
      }
    }
    const auto batch = [&]() {
        map.refresh(grid);
        int blocked = 0;
        for (int i = 0; i < 1000; ++i) {
          for (int j = 0; j < 48; ++j) {
            const auto & p = poses[i * 48 + j];
            if (map.blocked(p.x, p.y, p.yaw)) {++blocked; break;}
          }
        }
        return blocked;
      };
    const int expected = batch();
    for (int rep = 1; rep < 5; ++rep) {
      if (batch() != expected) {return 3;}
    }
    std::vector<double> times(30);
    auto cpu = std::clock();
    for (double & dt : times) {
      const auto t0 = Clock::now();
      if (batch() != expected) {return 3;}
      dt = Milliseconds(Clock::now() - t0).count();
    }
    const double ms = 1000. * (std::clock() - cpu) / CLOCKS_PER_SEC / times.size();
    std::sort(times.begin(), times.end());
    std::cout << "marks " << marks << " blocked " << expected << " median_ms "
              << (times[14] + times[15]) / 2 << " p95_ms " << times[28] << " cpu_ms " << ms << '\n';

    if (marks < 40) {continue;}
    // Separate single-thread pacing test. No ROS executor, controller or commands.
    std::vector<double> jitter(30);
    int missed = 0;
    cpu = std::clock();
    const auto begin = Clock::now();
    auto tick = begin;
    for (double & error : jitter) {
      if (batch() != expected) {return 3;}
      const auto deadline = tick + std::chrono::milliseconds(50);
      if (Clock::now() > deadline) {++missed;}
      std::this_thread::sleep_until(deadline);
      const auto next = Clock::now();
      error = std::abs(Milliseconds(next - tick).count() - 50.);
      tick = next;
    }
    const double percent = 100. * (std::clock() - cpu) / CLOCKS_PER_SEC /
      std::chrono::duration<double>(tick - begin).count();
    std::sort(jitter.begin(), jitter.end());
    std::cout << "paced " << marks << " cpu_pct " << percent << " jitter_ms_p95 "
              << jitter[28] << " missed " << missed << '\n';
  }
  rusage usage{};
  getrusage(RUSAGE_SELF, &usage);
  std::cout << "rss_KiB " << usage.ru_maxrss << '\n';
}
