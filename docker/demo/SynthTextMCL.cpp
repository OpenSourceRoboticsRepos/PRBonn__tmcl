// Replication benchmark for TMCL (Zimmerman et al., IROS 2022): plain MCL vs MCL+Text.
//
// The authors' recorded YouBot sequences (textgtmerged.pickle) are not public, so this
// program simulates sequences on the bundled GMapping floor map (ncore/data/floor/GMap)
// and feeds them to the authors' NMCLEngine (ncore/nengine), exactly as their offline
// harness ncore/nengine/tst/main.cpp does (Predict on odometry, Correct on scans,
// TextMask(places, camID) on text detections). Both methods use the same engine and the
// same simulated data; "MCL" simply never calls TextMask (main.cpp's `text = false`).
//
// Simulation:
//   * scenario S ("corridor, doors closed", like the paper's S1-S10): the robot moves
//     inside the main corridor (room-segmentation label 11); in the simulated world every
//     room is closed off (doors closed), while the localization map has them open.
//   * scenario D ("open doors, few dynamics", like D1-D4): the robot moves through the
//     whole map; the world gets random box clutter (moved furniture) that is not in the map.
//   * 360-beam 2D LiDAR ray-cast in the simulated world (sigma 3 cm, 3 % short "people"
//     returns, max 15 m), wheel odometry with noise and drift, 10 Hz.
//   * text detections: the authors' text likelihood maps (TextMaps/Room k.png: B = detection
//     likelihood, G = viewing yaw) are used as the detection model: at 5 Hz, if the true
//     robot pixel lies in room k's likelihood region and camera c (0, -90, 180, +90 deg) looks
//     in the map's recorded direction (+-30 deg), "Room k" is reported with probability
//     heat/255. No false positives (idealised text spotter).
// Metrics as in the paper: convergence = first time the estimate is within 0.5 m of the
// ground truth; failure if this does not happen in the first 95 % of the sequence; ATE
// (mean |yaw err| [rad] / mean xy err [m]) after convergence.

#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <queue>
#include <random>
#include <sstream>
#include <boost/filesystem.hpp>
#include <opencv2/opencv.hpp>
#include <nlohmann/json.hpp>
#include "NMCLEngine.h"

static float wrap(float a) { while (a > M_PI) a -= 2 * M_PI; while (a < -M_PI) a += 2 * M_PI; return a; }

struct World
{
    cv::Mat occ;      // 255 = occupied in the simulated world
    float res, ox, oy;
    int rows;
    cv::Point w2m(float x, float y) const { return cv::Point(int(std::round((x - ox) / res)), rows - int(std::round((y - oy) / res))); }
    Eigen::Vector2f m2w(int u, int v) const { return Eigen::Vector2f(u * res + ox, (rows - v) * res + oy); }
    bool occAt(int u, int v) const { return u < 0 || v < 0 || u >= occ.cols || v >= occ.rows || occ.at<uchar>(v, u) > 0; }
    float ray(float x, float y, float th, float maxR) const
    {
        float c = std::cos(th), s = std::sin(th);
        for (float r = 0.05f; r < maxR; r += 0.02f)
        {
            cv::Point p = w2m(x + r * c, y + r * s);
            if (occAt(p.x, p.y)) return r;
        }
        return -1.f;
    }
};

struct Result { bool converged; double tconv, ateXY, ateYaw, len; int injections; double msPerCorrect; double track; bool finalOk; };

struct Args
{
    std::string floorDir = "/ws/tmcl/ncore/data/floor/GMap/";
    std::string camDir = "/ws/tmcl/docker/demo/cams/";
    std::string outDir = "/tmp/tmcl_results/";
    std::string scenario = "S";
    int nseq = 10;
    std::vector<int> particles = {300};
    double seconds = 200;
    int seed = 1;
};

int main(int argc, char** argv)
{
    Args A;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        std::string k = argv[i], v = argv[i + 1];
        if (k == "--floor") A.floorDir = v;
        else if (k == "--cams") A.camDir = v;
        else if (k == "--out") A.outDir = v;
        else if (k == "--scenario") A.scenario = v;
        else if (k == "--nseq") A.nseq = std::stoi(v);
        else if (k == "--seconds") A.seconds = std::stod(v);
        else if (k == "--seed") A.seed = std::stoi(v);
        else if (k == "--particles") { A.particles.clear(); std::stringstream ss(v); std::string t; while (std::getline(ss, t, ',')) A.particles.push_back(std::stoi(t)); }
    }
    boost::filesystem::create_directories(A.outDir);
    const bool corridor = (A.scenario == "S");

    // --- map + room segmentation + text maps (bundled with the repo) -------------------
    nlohmann::json floorCfg; { std::ifstream f(A.floorDir + "floor.config"); f >> floorCfg; }
    cv::Mat png = cv::imread(A.floorDir + std::string(floorCfg["map"]["image"]), cv::IMREAD_GRAYSCALE);
    cv::Mat seg = cv::imread(A.floorDir + std::string(floorCfg["roomSeg"]));
    cv::Mat segL; { cv::Mat ch[3]; cv::split(seg, ch); segL = ch[2]; }
    World base;
    base.res = floorCfg["map"]["resolution"];
    std::vector<float> origin = floorCfg["map"]["origin"];
    base.ox = origin[0]; base.oy = origin[1]; base.rows = png.rows;
    base.occ = (png < 100);  // 0 in png = occupied
    cv::Mat freeMask = (png > 250);

    const int CORRIDOR = 11;
    std::vector<cv::Mat> heat(11), yawm(11);
    std::vector<float> roomYaw(11, 0.f);
    for (int k = 1; k <= 10; ++k)
    {
        cv::Mat img = cv::imread(A.floorDir + "TextMaps/Room " + std::to_string(k) + ".png");
        cv::Mat ch[3]; cv::split(img, ch);
        heat[k] = ch[0]; yawm[k] = ch[1];
        std::vector<cv::Point> loc; cv::findNonZero(heat[k], loc);
        roomYaw[k] = 2 * M_PI * (yawm[k].at<uchar>(loc[0]) / 255.0) - M_PI;  // same as NMCLEngine
    }

    // region where the robot may drive
    cv::Mat region = freeMask.clone();
    if (corridor) region &= (segL == CORRIDOR);
    cv::Mat dist; cv::distanceTransform(region, dist, cv::DIST_L2, 3);
    cv::Mat drive = dist > (0.30f / base.res);
    // keep the largest connected component
    cv::Mat lbl, stats, cent; int n = cv::connectedComponentsWithStats(drive, lbl, stats, cent, 8);
    int best = 1; for (int i = 1; i < n; ++i) if (stats.at<int>(i, cv::CC_STAT_AREA) > stats.at<int>(best, cv::CC_STAT_AREA)) best = i;
    drive = (lbl == best);
    std::vector<cv::Point> drivePts; cv::findNonZero(drive, drivePts);
    std::cout << "[sim] scenario " << A.scenario << (corridor ? " (corridor, doors closed in the world)" : " (whole map, clutter in the world)")
              << ", drivable cells " << drivePts.size() << std::endl;

    // engine config (authors' parameters: Tab. I / data/floor/GMap/nmcl.config)
    auto writeCfg = [&](int np) {
        nlohmann::json c;
        c["injRatio"] = 0.5; c["floorMapPath"] = A.floorDir + "floor.config"; c["motionModel"] = "MixedFSR";
        c["numParticles"] = np; c["predictStrategy"] = "Uniform"; c["resampling"] = "LowVarianceResampling";
        c["sensorModel"] = {{"likelihoodSigma", 2}, {"maxRange", 15}, {"type", "BeamEnd"}, {"weightingScheme", 3}};
        c["tracking"] = false;
        std::string p = A.outDir + "nmcl" + std::to_string(np) + ".config";
        std::ofstream f(p); f << std::setw(4) << c << std::endl; return p;
    };

    const double dt = 0.1, v = 0.4, wmax = 1.0;
    std::ofstream summary(A.outDir + "summary_" + A.scenario + ".csv");
    summary << "scenario,seq,particles,method,converged,t_conv,len,ate_yaw,ate_xy,injections,ms_per_correct,track_frac,final_ok\n";
    std::map<std::string, std::vector<Result>> agg;

    for (int s = 0; s < A.nseq; ++s)
    {
        std::mt19937 rng(1000 * A.seed + s);
        std::uniform_real_distribution<float> U(0, 1);
        std::normal_distribution<float> N(0, 1);

        // ---- simulated world for this sequence ----------------------------------------
        World world = base;
        world.occ = base.occ.clone();
        if (corridor)
        {   // close every door: all free space outside the corridor becomes a wall
            cv::Mat outside = freeMask & (segL != CORRIDOR) & (segL != 4) & (segL != 12);
            world.occ.setTo(255, outside);
        }

        // ---- trajectory: chain of shortest paths between random goals -------------------
        auto bfs = [&](cv::Point a, cv::Point b) {
            cv::Mat prev(drive.size(), CV_32SC1, cv::Scalar(-1));
            std::queue<cv::Point> q; q.push(a); prev.at<int>(a) = a.y * drive.cols + a.x;
            const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1}, dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
            while (!q.empty()) {
                cv::Point p = q.front(); q.pop(); if (p == b) break;
                for (int d = 0; d < 8; ++d) {
                    cv::Point c(p.x + dx[d], p.y + dy[d]);
                    if (c.x < 0 || c.y < 0 || c.x >= drive.cols || c.y >= drive.rows) continue;
                    if (!drive.at<uchar>(c) || prev.at<int>(c) >= 0) continue;
                    prev.at<int>(c) = p.y * drive.cols + p.x; q.push(c);
                }
            }
            std::vector<cv::Point> path; cv::Point p = b;
            if (prev.at<int>(b) < 0) return path;
            while (p != a) { path.push_back(p); int id = prev.at<int>(p); p = cv::Point(id % drive.cols, id / drive.cols); }
            std::reverse(path.begin(), path.end()); return path;
        };
        std::vector<Eigen::Vector2f> wp;
        cv::Point cur = drivePts[rng() % drivePts.size()];
        wp.push_back(base.m2w(cur.x, cur.y));
        double need = A.seconds * v * 1.1, have = 0;
        while (have < need) {
            cv::Point g = drivePts[rng() % drivePts.size()];
            if (cv::norm(g - cur) * base.res < 4.0) continue;
            std::vector<cv::Point> p = bfs(cur, g);
            for (size_t i = 3; i < p.size(); i += 4) { Eigen::Vector2f w = base.m2w(p[i].x, p[i].y); have += (w - wp.back()).norm(); wp.push_back(w); }
            cur = g;
        }
        if (!corridor)
        {   // clutter (moved furniture) away from the path
            int placed = 0;
            while (placed < 25) {
                cv::Point c = drivePts[rng() % drivePts.size()];
                Eigen::Vector2f cw = base.m2w(c.x, c.y);
                bool nearPath = false; for (auto& w : wp) if ((w - cw).norm() < 0.9) { nearPath = true; break; }
                if (nearPath) continue;
                int hw = int((0.15 + 0.35 * U(rng)) / base.res), hh = int((0.15 + 0.35 * U(rng)) / base.res);
                cv::rectangle(world.occ, cv::Rect(c.x - hw, c.y - hh, 2 * hw, 2 * hh), cv::Scalar(255), cv::FILLED);
                ++placed;
            }
        }

        // ---- integrate the robot along the waypoints ----------------------------------
        struct Step { Eigen::Vector3f gt, odom; std::vector<Eigen::Vector3f> scan; std::vector<std::pair<std::string, int>> text; double t; };
        std::vector<Step> steps;
        Eigen::Vector3f gt(wp[0](0), wp[0](1), std::atan2(wp[1](1) - wp[0](1), wp[1](0) - wp[0](0)));
        Eigen::Vector3f odom(0, 0, 0);
        size_t wi = 1;
        int nsteps = int(A.seconds / dt);
        for (int k = 0; k < nsteps; ++k)
        {
            while (wi < wp.size() - 1 && (wp[wi] - gt.head<2>()).norm() < 0.15) ++wi;
            Eigen::Vector2f d = wp[wi] - gt.head<2>();
            float desired = std::atan2(d(1), d(0));
            float dth = std::max(-float(wmax * dt), std::min(float(wmax * dt), wrap(desired - gt(2))));
            float fwd = (std::fabs(wrap(desired - gt(2))) < 0.6) ? std::min(float(v * dt), d.norm()) : 0.f;
            Eigen::Vector3f ngt(gt(0) + fwd * std::cos(gt(2)), gt(1) + fwd * std::sin(gt(2)), wrap(gt(2) + dth));
            // odometry: noisy relative motion in the robot frame, integrated (drifts)
            float of = fwd * (1 + 0.03f * N(rng)) + 0.002f * N(rng), os = 0.002f * N(rng) + 0.01f * fwd * N(rng);
            float oth = dth * (1 + 0.03f * N(rng)) + 0.002f * N(rng) + 0.003f * fwd;
            odom = Eigen::Vector3f(odom(0) + of * std::cos(odom(2)) - os * std::sin(odom(2)),
                                   odom(1) + of * std::sin(odom(2)) + os * std::cos(odom(2)), wrap(odom(2) + oth));
            gt = ngt;
            Step st; st.gt = gt; st.odom = odom; st.t = (k + 1) * dt;
            for (int b = 0; b < 360; ++b) {
                float a = wrap(b * M_PI / 180.0);
                float r = world.ray(gt(0), gt(1), gt(2) + a, 15.0f);
                if (r < 0) continue;
                if (U(rng) < 0.03f) r *= U(rng);          // people / dynamics
                r += 0.03f * N(rng);
                st.scan.push_back(Eigen::Vector3f(r * std::cos(a), r * std::sin(a), 1));
            }
            if (k % 2 == 0) {   // text spotting at 5 Hz
                cv::Point px = base.w2m(gt(0), gt(1));
                for (int room = 1; room <= 10; ++room) {
                    if (px.x < 0 || px.y < 0 || px.x >= png.cols || px.y >= png.rows) break;
                    int h = heat[room].at<uchar>(px);
                    if (!h) continue;
                    const float camA[4] = {0.f, float(-0.5 * M_PI), float(M_PI), float(0.5 * M_PI)};
                    for (int c = 0; c < 4; ++c)
                        if (std::fabs(wrap(gt(2) - (roomYaw[room] - camA[c]))) < 0.52f && U(rng) < h / 255.0f)
                            st.text.push_back({"Room " + std::to_string(room), c});
                }
            }
            steps.push_back(st);
        }
        int nText = 0; for (auto& st : steps) nText += st.text.size();

        // ---- run both methods -----------------------------------------------------------
        for (int np : A.particles)
        {
            std::string cfg = writeCfg(np);
            for (int useText = 0; useText < 2; ++useText)
            {
                std::string method = useText ? "MCL+Text" : "MCL";
                srand48(A.seed * 7919 + s);   // the particle filter uses drand48()
                std::streambuf* old = std::cout.rdbuf(); std::ostringstream sink; std::cout.rdbuf(sink.rdbuf()); // engine prints room names
                NMCLEngine engine(cfg, A.camDir, A.floorDir + "TextMaps/");
                std::vector<double> te, ex, ey; std::vector<double> errXY, errYaw; double msTot = 0; int nCorr = 0, inj = 0;
                for (auto& st : steps)
                {
                    if (useText && !st.text.empty()) {
                        for (auto& tc : st.text) { std::vector<std::string> pl{tc.first}; engine.TextMask(pl, tc.second); }
                        inj += st.text.size();
                    }
                    engine.Predict(st.odom);
                    auto t0 = std::chrono::steady_clock::now();
                    int ret = engine.Correct(st.scan);
                    if (ret) {
                        msTot += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); ++nCorr;
                        Eigen::Vector3d m = engine.PoseEstimation().Mean();
                        te.push_back(st.t);
                        errXY.push_back(std::hypot(m(0) - st.gt(0), m(1) - st.gt(1)));
                        errYaw.push_back(std::fabs(wrap(m(2) - st.gt(2))));
                    }
                }
                std::cout.rdbuf(old);
                Result r{false, -1, 0, 0, A.seconds, inj, nCorr ? msTot / nCorr : 0, 0, !errXY.empty() && errXY.back() < 0.5};
                size_t ci = 0;
                for (; ci < te.size(); ++ci) if (errXY[ci] < 0.5) break;
                if (ci < te.size() && te[ci] <= 0.95 * A.seconds) {
                    r.converged = true; r.tconv = te[ci];
                    for (size_t j = ci; j < te.size(); ++j) { r.ateXY += errXY[j]; r.ateYaw += errYaw[j]; }
                    r.ateXY /= (te.size() - ci); r.ateYaw /= (te.size() - ci);
                    int good = 0; for (size_t j = ci; j < te.size(); ++j) good += errXY[j] < 0.5; r.track = double(good) / (te.size() - ci);
                }
                agg[method + "@" + std::to_string(np)].push_back(r);
                summary << A.scenario << "," << s << "," << np << "," << method << "," << r.converged << "," << r.tconv << "," << A.seconds << ","
                        << r.ateYaw << "," << r.ateXY << "," << inj << "," << r.msPerCorrect << "," << r.track << "," << r.finalOk << "\n";
                std::cout << std::fixed << std::setprecision(3) << "[seq " << A.scenario << s + 1 << "] N=" << np << " " << std::setw(8) << method
                          << " text-detections=" << nText << (useText ? " (used)" : " (ignored)")
                          << "  conv=" << (r.converged ? "yes" : "NO ") << " t_conv=" << std::setprecision(1) << r.tconv << "s"
                          << std::setprecision(3) << "  ATE yaw/xy=" << (r.converged ? std::to_string(r.ateYaw).substr(0, 5) + "/" + std::to_string(r.ateXY).substr(0, 5) : std::string("-/-"))
                          << "  tracked(<0.5m)=" << std::setprecision(0) << 100 * r.track << "%" << std::setprecision(3) << "  final err=" << (errXY.empty() ? -1 : errXY.back()) << "m  " << std::setprecision(1) << r.msPerCorrect << " ms/correct" << std::endl;
            }
        }
    }
    summary.close();

    std::cout << "\n[summary] scenario " << A.scenario << ", " << A.nseq << " sequences x " << A.seconds << " s" << std::endl;
    std::cout << "[summary] method@N        success   mean t_conv[s]   mean ATE yaw[rad]/xy[m] (converged runs)   ms/correct   tracked<0.5m   final err<0.5m" << std::endl;
    for (auto& kv : agg)
    {
        int ok = 0, fin = 0; double tc = 0, ax = 0, ay = 0, ms = 0, tr = 0;
        for (auto& r : kv.second) { ms += r.msPerCorrect; fin += r.finalOk; if (r.converged) { ++ok; tc += r.tconv; ax += r.ateXY; ay += r.ateYaw; tr += r.track; } }
        std::cout << std::fixed << std::setprecision(3) << "[summary] " << std::setw(16) << std::left << kv.first << std::right << "  " << ok << "/" << kv.second.size()
                  << "      " << std::setprecision(1) << (ok ? tc / ok : -1) << "            " << std::setprecision(3) << (ok ? ay / ok : -1) << "/" << (ok ? ax / ok : -1)
                  << "                         " << std::setprecision(1) << ms / kv.second.size()
                  << "        " << std::setprecision(0) << (ok ? 100 * tr / ok : 0) << "%          " << fin << "/" << kv.second.size() << std::endl;
        std::cout << std::setprecision(3) << "[summary-csv] " << A.scenario << "," << kv.first << "," << ok << "," << kv.second.size() << "," << (ok ? tc / ok : -1) << "," << (ok ? ay / ok : -1) << "," << (ok ? ax / ok : -1) << "," << (ok ? tr / ok : 0) << "," << fin << std::endl;
    }
    return 0;
}
