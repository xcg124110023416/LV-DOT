#include <onboard_detector/dynamicDetector.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace onboardDetector {
namespace {
using WorldPoint = Eigen::Vector3d;
using Cloud = std::vector<WorldPoint>;
// Keep both distances: a unique nearest neighbour can still be ambiguous.
constexpr double associationRadius = 0.35; // metres
constexpr double separationMargin = 0.08;
constexpr double supportRadius = 0.25;
struct Best {
    int index = -1;
    double first = std::numeric_limits<double>::infinity(), second = std::numeric_limits<double>::infinity();
    void add(double d, int i) {
        if (d < first) {
            second = first;
            first = d;
            index = i;
        } else if (d < second)
            second = d;
    }
    bool unambiguous() const {
        return index >= 0 && first <= supportRadius && second - first >= separationMargin;
    }
};

} // namespace

bool dynamicDetector::locatePerson(const vision_msgs::Detection2D &det, PersonObservation &v) const {
    const auto &a = det.bbox;
    if (!std::isfinite(a.center.x) || !std::isfinite(a.center.y) || !std::isfinite(a.size_x) ||
        !std::isfinite(a.size_y) || a.size_x <= 0 || a.size_y <= 0 || depthImage_.empty())
        return false;
    // Map colour rays to the depth image using the shared optical frame.
    auto pixel = [](double c, double f, double ray, int bound) {
        return static_cast<int>(std::max(0., std::min(double(bound), std::ceil(c + f * ray))));
    };
    auto col = [&](double q) {
        return pixel(cx_, fx_, (a.center.x + q * a.size_x - cxC_) / fxC_, depthImage_.cols);
    };
    auto row = [&](double q) {
        return pixel(cy_, fy_, (a.center.y + q * a.size_y - cyC_) / fyC_, depthImage_.rows);
    };
    // Estimate torso depth from the densest three adjacent 10 cm bins.
    std::vector<double> core;
    int hist[53] = {};
    for (int y = row(-.30); y < row(.15); y++)
        for (int x = col(-.25); x < col(.25); x++) {
            double z = depthImage_.at<uint16_t>(y, x) / depthScale_;
            if (z >= .5 && z <= 5) {
                core.push_back(z);
                hist[int(z * 10) + 1]++;
            }
        }
    if (core.size() < 20)
        return false;
    int best = 0, bin = 0;
    for (int i = 0; i <= 50; i++) {
        int n = hist[i] + hist[i + 1] + hist[i + 2];
        if (n > best) {
            best = n;
            bin = i;
        }
    }
    double mid = (bin + .5) * .1;
    std::vector<double> peak;
    for (double z : core)
        if (std::abs(z - mid) <= .15)
            peak.push_back(z);
    if (peak.size() < 20 || peak.size() < .45 * core.size())
        return false;
    std::sort(peak.begin(), peak.end());
    double range = .5 * (peak[peak.size() / 2] + peak[(peak.size() - 1) / 2]);
    // Trim the foreground at the 2nd and 98th percentiles on each world axis.
    std::array<std::vector<double>, 3> axes;
    for (int y = row(-.5); y < row(.5); y += 2)
        for (int x = col(-.5); x < col(.5); x += 2) {
            double z = depthImage_.at<uint16_t>(y, x) / depthScale_;
            if (z < .5 || z > 5 || std::abs(z - range) > .30)
                continue;
            WorldPoint p =
                positionDepth_ + orientationDepth_ * WorldPoint((x - cx_) * z / fx_, (y - cy_) * z / fy_, z);
            for (int j = 0; j < 3; j++)
                axes[j].push_back(p[j]);
            if ((x - col(-.5)) % 8 == 0 && (y - row(-.5)) % 8 == 0)
                v.points.push_back(p);
        }
    if (axes[0].size() < 12 || v.points.size() < 3)
        return false;
    WorldPoint c, s;
    for (int j = 0; j < 3; j++) {
        auto &vals = axes[j];
        auto a = vals.size() / 50;
        std::nth_element(vals.begin(), vals.begin() + a, vals.end());
        double lo = vals[a];
        std::nth_element(vals.begin(), vals.end() - 1 - a, vals.end());
        double hi = vals[vals.size() - 1 - a];
        c[j] = (lo + hi) / 2;
        s[j] = hi - lo;
    }
    if (s.z() < .25 || std::max(s.x(), s.y()) < .08)
        return false;
    auto &b = v.box;
    b.x = c.x();
    b.y = c.y();
    b.z = c.z();
    b.x_width = s.x();
    b.y_width = s.y();
    b.z_width = s.z();
    b.is_human = true;
    return true;
}

void dynamicDetector::fusePeople() {
    std::vector<PersonObservation> people;
    if (hasFreshYoloDetections(ros::Time::now())) {
        for (const auto &det : yoloDetectionResults_.detections) {
            PersonObservation v{};
            if (locatePerson(det, v))
                people.push_back(std::move(v));
        }
    }
    const auto &lasers = lidarBBoxes_;
    std::vector<Best> laserToPerson(lasers.size()), personToLaser(people.size());
    for (size_t j = 0; j < people.size(); j++)
        for (size_t i = 0; i < lasers.size(); i++) {
            const auto &l = lasers[i];
            const auto &p = people[j].box;
            if (std::abs(l.z - p.z) > (l.z_width + p.z_width) / 2)
                continue;
            double dist = std::hypot(l.x - p.x, l.y - p.y);
            laserToPerson[i].add(dist, j);
            personToLaser[j].add(dist, i);
        }
    filteredBBoxes_.clear();
    filteredPcClusters_.clear();
    filteredPcClusterCenters_.clear();
    filteredPcClusterStds_.clear();
    auto add = [&](const box3D &b, Cloud &&pts) {
        WorldPoint mean = WorldPoint::Zero(), sd = WorldPoint::Zero();
        if (pts.empty())
            return;
        calcPcFeat(pts, mean, sd);
        filteredBBoxes_.push_back(b);
        filteredPcClusters_.push_back(std::move(pts));
        filteredPcClusterCenters_.push_back(mean);
        filteredPcClusterStds_.push_back(sd);
    };

    for (size_t i = 0; i < lasers.size(); i++) {
        auto b = lasers[i];
        Cloud pts;
        for (const auto &pt : lidarClusters_[i].points->points)
            pts.emplace_back(pt.x, pt.y, pt.z);
        int j = laserToPerson[i].index;
        if (j >= 0 && laserToPerson[i].first <= associationRadius && personToLaser[j].index == int(i) &&
            laserToPerson[i].second - laserToPerson[i].first >= separationMargin &&
            personToLaser[j].second - personToLaser[j].first >= separationMargin) {
            const auto &p = people[j].box;
            // Retain LiDAR horizontal geometry and use both vertical extents.
            double lo = std::min(b.z - b.z_width / 2, p.z - p.z_width / 2),
                   hi = std::max(b.z + b.z_width / 2, p.z + p.z_width / 2);
            b.z = (lo + hi) / 2;
            b.z_width = hi - lo;
            b.is_human = true;
        }
        add(b, std::move(pts));
    }
    for (size_t j = 0; j < people.size(); j++) {
        // Do not duplicate ambiguous nearby laser candidates.
        if (personToLaser[j].first <= associationRadius)
            continue;
        add(people[j].box, std::move(people[j].points));
    }
}

void dynamicDetector::extendConfirmations() {
    const auto &hist = boxHist_;
    const auto &lidar = lidarBBoxes_;
    const double now = trackingHeader_.stamp.toSec();
    const double dt = (trackingHeader_.stamp - classificationHeader_.stamp).toSec();
    auto &prev = confirmations_;
    if (dt <= 0 || dt > .18 || dt > maxObservationAge_ ||
        classificationHeader_.frame_id != trackingHeader_.frame_id)
        prev.clear();
    std::vector<Best> toPrev(hist.size()), toCurr(prev.size()), laser(hist.size()), reverse(lidar.size());
    for (size_t i = 0; i < hist.size(); i++) {
        const auto &b = hist[i].front();
        for (size_t j = 0; j < prev.size(); j++) {
            const auto &p = prev[j];
            double dist = std::hypot(b.x - p.x - dt * p.vx, b.y - p.y - dt * p.vy);
            toPrev[i].add(dist, j);
            toCurr[j].add(dist, i);
        }
        for (size_t j = 0; j < lidar.size(); j++) {
            double dist = std::hypot(b.x - lidar[j].x, b.y - lidar[j].y);
            laser[i].add(dist, j);
            reverse[j].add(dist, i);
        }
    }
    std::vector<Confirmation> next;
    std::vector<std::pair<double, size_t>> extra;
    for (size_t i = 0; i < hist.size(); i++) {
        const auto &b = hist[i].front();
        Confirmation state{b.x, b.y, b.Vx, b.Vy, -1, 0};
        const auto &m = toPrev[i];
        const auto &l = laser[i];
        const bool supported =
            l.unambiguous() && reverse[l.index].unambiguous() && reverse[l.index].index == int(i);
        const bool linked =
            m.unambiguous() && toCurr[m.index].unambiguous() && toCurr[m.index].index == int(i);
        if (linked && supported) {
            const auto &old = prev[m.index];
            if (now - old.last <= 1.5 && std::hypot(b.x - old.x, b.y - old.y) <= .10 + 2.5 * dt) {
                state.hits = old.hits;
                state.last = old.last;
            }
        }
        // Reusing one YOLO message on multiple depth frames is one confirmation.
        const double visualTime = yoloDetectionResults_.header.stamp.toSec();
        if (b.is_human && supported && visualTime > state.last) {
            state.hits =
                (state.hits >= 2 || (state.hits == 1 && visualTime - state.last <= maxYoloSkew_)) ? 2 : 1;
            state.last = visualTime;
        }
        next.push_back(state);
        if (b.is_human || b.is_dynamic || state.hits < 2)
            continue;
        if (!matchesTargetSize(b))
            continue;
        const double range = std::hypot(b.x - position_.x(), b.y - position_.y());
        if (range <= 3. && std::hypot(b.Vx, b.Vy) <= 2.5)
            extra.emplace_back(range, i);
    }
    std::sort(extra.begin(), extra.end());

    // Fill spare slots only. Never write inferred labels back into boxHist_.
    for (const auto &e : extra) {
        if (dynamicBBoxes_.size() >= maxPublishedObstacles)
            break;
        dynamicBBoxes_.push_back(hist[e.second].front());
    }
    prev.swap(next);
}
} // namespace onboardDetector
