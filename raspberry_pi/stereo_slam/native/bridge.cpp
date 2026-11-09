// SPDX-License-Identifier: GPL-3.0-or-later
// Original adapter for ORB-SLAM3 public API, upstream 4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4.
#include <System.h>
#include <Map.h>
#include <MapPoint.h>
#include <KeyFrame.h>
#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

using Json = nlohmann::json;

static double number(const Json& value) {
    if (!value.is_number()) throw std::runtime_error("Numeric value required");
    const double result = value.get<double>();
    if (!std::isfinite(result)) throw std::runtime_error("Nonfinite value");
    return result;
}

static Json position(const Eigen::Vector3f& value) {
    return Json::array({value.x(), value.y(), value.z()});
}

int main(int argc, char** argv) {
    if (argc != 4) {
        std::cerr << "Usage: catapillar_stereo_imu VOCABULARY SETTINGS OUTPUT_PREFIX\n";
        return 2;
    }
    // Preserve a dedicated protocol stream while upstream's diagnostics go to stderr.
    std::ostream protocol(std::cout.rdbuf());
    std::cout.rdbuf(std::cerr.rdbuf());
    try {
        cv::FileStorage settings(argv[2], cv::FileStorage::READ);
        if (!settings.isOpened()) throw std::runtime_error("Settings file unavailable");
        const int expected_width = static_cast<int>(settings["Camera.width"]);
        const int expected_height = static_cast<int>(settings["Camera.height"]);
        ORB_SLAM3::System slam(argv[1], argv[2], ORB_SLAM3::System::IMU_STEREO, false);
        protocol << "CSLAM " << Json({{"event", "ready"}, {"protocol", 1}}).dump() << std::endl;
        double last_time = -std::numeric_limits<double>::infinity();
        double last_imu_sent = -std::numeric_limits<double>::infinity();
        bool had_valid_pose = false;
        std::string line;
        while (std::getline(std::cin, line)) {
            if (line.size() > 1024 * 1024) throw std::runtime_error("Command too large");
            const Json command = Json::parse(line);
            const std::string action = command.at("command").get<std::string>();
            if (action == "shutdown") break;
            if (action == "reset") {
                slam.Reset();
                last_time = -std::numeric_limits<double>::infinity();
                last_imu_sent = -std::numeric_limits<double>::infinity();
                had_valid_pose = false;
                protocol << "CSLAM " << Json({{"event", "reset"}}).dump() << std::endl;
                continue;
            }
            if (action != "frame") throw std::runtime_error("Unknown command");
            const double timestamp = number(command.at("timestamp"));
            if (timestamp <= last_time) throw std::runtime_error("Camera time reversed");
            const auto& rows = command.at("imu");
            if (!rows.is_array() || rows.size() < 2 || rows.size() > 4000)
                throw std::runtime_error("Invalid IMU window");
            std::vector<ORB_SLAM3::IMU::Point> imu;
            double previous = -std::numeric_limits<double>::infinity();
            for (const auto& row : rows) {
                if (!row.is_array() || row.size() != 7) throw std::runtime_error("Invalid IMU row");
                const double t = number(row[0]);
                if (t <= previous || t > timestamp + 1e-8) throw std::runtime_error("Invalid IMU chronology");
                if (t > last_imu_sent) {
                    imu.emplace_back(number(row[1]), number(row[2]), number(row[3]),
                                     number(row[4]), number(row[5]), number(row[6]), t);
                }
                previous = t;
            }
            if (std::abs(previous-timestamp) > 1e-7 || (std::isfinite(last_time) && std::abs(number(rows[0][0])-last_time) > 1e-7))
                throw std::runtime_error("IMU must cover the complete previous-to-current frame interval");
            if (imu.empty()) throw std::runtime_error("No new IMU measurements");
            last_imu_sent = previous;
            const cv::Mat left = cv::imread(command.at("left").get<std::string>(), cv::IMREAD_GRAYSCALE);
            const cv::Mat right = cv::imread(command.at("right").get<std::string>(), cv::IMREAD_GRAYSCALE);
            if (left.empty() || right.empty() || left.size() != right.size() || left.cols != expected_width || left.rows != expected_height)
                throw std::runtime_error("Stereo images differ from calibrated resolution");
            const auto tcw = slam.TrackStereo(left, right, timestamp, imu);
            last_time = timestamp;
            const int state = slam.GetTrackingState();
            const auto twc = tcw.inverse();
            const bool valid = (state == ORB_SLAM3::Tracking::OK || state == ORB_SLAM3::Tracking::OK_KLT) && twc.matrix().allFinite();
            Json result = {{"event", "frame"}, {"seq", command.at("seq")}, {"timestamp", timestamp},
                {"tracking_state", state}, {"pose_valid", valid}, {"map_changed", slam.MapChanged()},
                {"imu_initialized", false}, {"map_id", nullptr}, {"position", nullptr}, {"quaternion_xyzw", nullptr},
                {"keyframes", Json::array()}, {"points", Json::array()}};
            if (valid) {
                had_valid_pose = true;
                const auto q = twc.unit_quaternion();
                result["position"] = position(twc.translation());
                result["quaternion_xyzw"] = Json::array({q.x(), q.y(), q.z(), q.w()});
            }
            ORB_SLAM3::Map* active = nullptr;
            for (auto* point : slam.GetTrackedMapPoints()) {
                if (point && !point->isBad()) { active = point->GetMap(); break; }
            }
            if (active) {
                std::lock_guard<std::mutex> guard(active->mMutexMapUpdate);
                result["map_id"] = active->GetId();
                result["imu_initialized"] = active->isImuInitialized();
                auto keyframes = active->GetAllKeyFrames();
                std::sort(keyframes.begin(), keyframes.end(), [](auto* a, auto* b) { return a->mTimeStamp < b->mTimeStamp; });
                const std::size_t stride = std::max<std::size_t>(1, (keyframes.size()+499)/500);
                for (std::size_t i=0; i<keyframes.size(); i+=stride) {
                    auto* frame = keyframes[i];
                    if (frame->isBad()) continue;
                    const auto p = frame->GetPoseInverse().translation();
                    if (p.allFinite()) result["keyframes"].push_back({{"id", frame->mnId}, {"t", frame->mTimeStamp}, {"p", position(p)}});
                }
                const auto points = active->GetAllMapPoints();
                const std::size_t point_stride = std::max<std::size_t>(1, (points.size()+1999)/2000);
                for (std::size_t i=0; i<points.size(); i+=point_stride) {
                    if (!points[i] || points[i]->isBad()) continue;
                    const auto p = points[i]->GetWorldPos();
                    if (p.allFinite()) result["points"].push_back(position(p));
                }
            }
            protocol << "CSLAM " << result.dump() << std::endl;
        }
        slam.Shutdown();
        if (had_valid_pose) {
            slam.SaveTrajectoryEuRoC(std::string(argv[3])+"-trajectory.csv");
            slam.SaveKeyFrameTrajectoryEuRoC(std::string(argv[3])+"-keyframes.csv");
        }
        protocol << "CSLAM " << Json({{"event", "closed"}}).dump() << std::endl;
        return 0;
    } catch (const std::exception& error) {
        protocol << "CSLAM " << Json({{"event", "error"}, {"error", error.what()}}).dump() << std::endl;
        return 1;
    }
}
