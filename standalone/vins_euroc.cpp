// SPDX-License-Identifier: GPL-3.0-or-later
// [vins-fusion-imx95] Standalone no-ROS driver: runs VINS-Fusion stereo-inertial on an
// EuRoC ASL sequence (cam0 + cam1 + imu0), driving the Estimator API directly.
// Usage: vins_euroc <config.yaml> <mav0_dir> [n_frames]
#include "estimator/estimator.h"
#include "estimator/parameters.h"
#include "utility/visualization.h"
#include <opencv2/opencv.hpp>
#include <Eigen/Dense>
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <algorithm>
#include <thread>
#include <chrono>
#include <dirent.h>
#include <unistd.h>

using namespace std;
using namespace Eigen;

Estimator estimator;   // VINS expects a single Estimator instance

struct ImuSample { double t; Vector3d acc, gyr; };

static vector<ImuSample> loadImu(const string &csv) {
    vector<ImuSample> v; ifstream f(csv); string line;
    getline(f, line); // header
    while (getline(f, line)) {
        if (line.empty() || line[0]=='#') continue;
        for (char &c : line) if (c==',') c=' ';
        stringstream ss(line); double ts, wx,wy,wz, ax,ay,az;
        if (!(ss >> ts >> wx >> wy >> wz >> ax >> ay >> az)) continue;
        ImuSample s; s.t = ts*1e-9; s.gyr = Vector3d(wx,wy,wz); s.acc = Vector3d(ax,ay,az);
        v.push_back(s);
    }
    return v;
}

static vector<string> listPng(const string &dir) {
    vector<string> names; DIR *d = opendir(dir.c_str());
    if (!d) return names;
    struct dirent *e;
    while ((e = readdir(d))) { string n = e->d_name; if (n.size()>4 && n.substr(n.size()-4)==".png") names.push_back(n); }
    closedir(d); sort(names.begin(), names.end());
    return names;
}

int main(int argc, char **argv) {
    if (argc < 3) { cerr << "usage: vins_euroc <config.yaml> <mav0_dir> [n_frames]\n"; return 1; }
    string config = argv[1], mav0 = argv[2];
    int nframes = (argc>3) ? atoi(argv[3]) : 0;

    readParameters(config);
    estimator.setParameter();

    cerr << "[driver] loading IMU...\n";
    vector<ImuSample> imu = loadImu(mav0 + "/imu0/data.csv");
    vector<string> imgs = listPng(mav0 + "/cam0/data");
    if (nframes>0 && (int)imgs.size()>nframes) imgs.resize(nframes);
    cerr << "[driver] imu=" << imu.size() << " samples, frames=" << imgs.size() << "\n";
    if (imu.empty() || imgs.empty()) { cerr << "[driver] missing data\n"; return 2; }

    size_t imu_i = 0;
    vector<double> frame_ms;                 // per-frame inputImage() latency (single-thread = full cost)
    frame_ms.reserve(imgs.size());
    auto t_start = chrono::steady_clock::now();
    for (size_t k = 0; k < imgs.size(); ++k) {
        double t = stod(imgs[k].substr(0, imgs[k].size()-4)) * 1e-9; // ns filename -> sec
        // feed all IMU up to this image time
        while (imu_i < imu.size() && imu[imu_i].t <= t) {
            estimator.inputIMU(imu[imu_i].t, imu[imu_i].acc, imu[imu_i].gyr);
            ++imu_i;
        }
        cv::Mat img0 = cv::imread(mav0 + "/cam0/data/" + imgs[k], cv::IMREAD_GRAYSCALE);
        cv::Mat img1 = cv::imread(mav0 + "/cam1/data/" + imgs[k], cv::IMREAD_GRAYSCALE);
        if (img0.empty() || img1.empty()) { cerr << "[driver] bad image " << imgs[k] << "\n"; continue; }
        auto f0 = chrono::steady_clock::now();
        estimator.inputImage(t, img0, img1);          // single-thread: processes synchronously
        auto f1 = chrono::steady_clock::now();
        frame_ms.push_back(chrono::duration<double, milli>(f1 - f0).count());
        if (MULTIPLE_THREAD) this_thread::sleep_for(chrono::milliseconds(2));
    }
    if (MULTIPLE_THREAD) {  // async path: drain the process thread
        cerr << "[driver] fed all frames; draining...\n";
        int last = -1, stable = 0;
        while (stable < 15) { this_thread::sleep_for(chrono::milliseconds(200));
            int c = vinsProcessedCount(); if (c == last) ++stable; else { stable = 0; last = c; } }
    }
    auto t_end = chrono::steady_clock::now();
    double wall = chrono::duration<double>(t_end - t_start).count();

    // per-frame inputImage latency stats (the compute-relevant metric in single-thread mode)
    vector<double> v = frame_ms; sort(v.begin(), v.end());
    double tot = 0; for (double x : v) tot += x; size_t n = v.size();
    cerr << "=== DRIVER SUMMARY ===\n";
    cerr << "frames=" << imgs.size() << " wall_s=" << wall
         << " effective_fps=" << (imgs.size()/wall) << "\n";
    cerr << "optimizations=" << vinsProcessedCount() << " final_pathlen_m≈(see solve stats)\n";
    if (n) {
        cerr << "frame_mean_ms=" << tot/n << "\n";
        cerr << "frame_median_ms=" << v[n/2] << "\n";
        cerr << "frame_min_ms=" << v.front() << "\n";
        cerr << "frame_max_ms=" << v.back() << "\n";
        cerr << "frame_p95_ms=" << v[(size_t)(n*0.95)] << "\n";
        cerr << "implied_max_fps_median=" << 1000.0/v[n/2] << "\n";
    }
    printVinsStats();
    cerr << "trajectory written to /tmp/vins_trajectory.tum\n";
    cerr.flush(); cout.flush();
    _exit(0);   // skip global Estimator dtor (joins infinite worker-thread loops → would hang)
}
