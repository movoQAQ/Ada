// Production ROS/PCL target. The portable review runner substitutes only message
// transport types and executes the same handler bodies and assertions.
#ifndef ADA_CONVERTER_PORTABLE
#include "preprocess/cloud_convert/cloud_convert2.h"
using namespace zjloc;
#endif
#include <cmath>
#include <cstring>
#include <iostream>
#include <fstream>
#include <cstdio>
#include <limits>
#include <stdexcept>

using Message = sensor_msgs::msg::PointCloud2;
void require(bool ok) { if (!ok) throw std::runtime_error("cloud conversion regression"); }

std::vector<point3D> convert(const std::shared_ptr<Message>& message, CloudConvert2::LidarType type,
                           int cuts = 1) {
    CloudConvert2 converter;
#ifdef ADA_CONVERTER_PORTABLE
    converter.sweep_cut_num = cuts;
#else
    // Exercise the same public configuration entry point as the node.
    {
        std::ofstream config("cloud-convert-test.yaml");
        config << "preprocess: {lidar_type: 2, point_filter_num: 1, blind: 0.1, sweep_cut_num: "
               << cuts << "}\n";
    }
    converter.LoadFromYAML("cloud-convert-test.yaml");
    std::remove("cloud-convert-test.yaml");
#endif
    converter.lidar_type_ = type;
    std::vector<std::vector<point3D>> clouds;
    std::vector<double> stamps;
    converter.Process(message, clouds, stamps);
    std::vector<point3D> result;
    for (const auto &cloud : clouds) for (const auto &p : cloud) {
        require(std::isfinite(p.alpha_time) && p.alpha_time >= 0 && p.alpha_time <= 1);
        require(std::isfinite(p.timestamp));
        result.push_back(p);
    }
    require(clouds.size() == static_cast<size_t>(cuts));
    for (double stamp : stamps) require(std::isfinite(stamp) && stamp > 0);
    return result;
}

template<class Point, class SetTime>
void typedCases(CloudConvert2::LidarType type, SetTime set_time, bool relative) {
    auto run = [&](std::initializer_list<double> times, int cuts = 1) {
        pcl::PointCloud<Point> cloud;
        for (double time : times) {
            Point p{}; p.x = 1; p.y = 0; p.z = 0;
            set_time(p, time);
            cloud.points.push_back(p);
        }
        cloud.width = static_cast<uint32_t>(cloud.points.size()); cloud.height = 1;
        auto message = std::make_shared<Message>();
        pcl::toROSMsg(cloud, *message);
        return convert(message, type, cuts);
    };
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    require(run({}).empty());
    require(run({0}).empty());
    require(run({0, 0}).empty());
    require(run({nan, inf}).empty());
    require(run({0.04, 0, 0.02}).size() == 3);
    const auto segmented = run({0.04, 0, 0.02}, 3);
    require(segmented.size() == 3 && std::abs(segmented.back().alpha_time - 1) < 1e-12);
    require(run({nan, 0, 0.02, inf}).size() == 2);
    if (relative) {
        require(run({0.2, 0.3}).empty());
        require(run({-0.1, 0, 0.02}).size() == 2);
    } else {
        require(run({10, 10.02, 10.2}).size() == 2);
    }
}

std::shared_ptr<Message> organized(bool padded) {
    auto m = std::make_shared<Message>();
    m->width = 2; m->height = 2; m->point_step = 16; m->row_step = padded ? 48 : 32;
    m->data.resize(m->row_step * m->height);
    for (const auto &name : {"x", "y", "z", "time"}) {
        sensor_msgs::msg::PointField f;
        f.name = name; f.offset = static_cast<uint32_t>(m->fields.size()) * 4;
        f.datatype = sensor_msgs::msg::PointField::FLOAT32; f.count = 1;
        m->fields.push_back(f);
    }
    auto point = [&](size_t offset, float x, float time) {
        const float values[] = {x, 0, 0, time};
        std::memcpy(m->data.data() + offset, values, sizeof(values));
    };
    point(0, 1, .01f); point(16, 2, .02f);
    point(m->row_step, 3, .03f); point(m->row_step + 16, 4, .04f);
    if (padded) point(32, 99, .001f);
    return m;
}

int main() {
    using Type = CloudConvert2::LidarType;
    typedCases<robosense_ros::Point>(Type::ROBOSENSE16, [](auto &p, double t) { p.timestamp = t; }, false);
    typedCases<velodyne_ros::Point>(Type::VELO32, [](auto &p, double t) { p.time = t; }, true);
    typedCases<pandar_ros::Point>(Type::PANDAR, [](auto &p, double t) { p.timestamp = t; }, false);
    for (bool padded : {false, true}) {
        const auto points = convert(organized(padded), Type::GENERIC_PC2);
        require(points.size() == 4);
        for (size_t i = 0; i < points.size(); ++i) {
            require(points[i].raw_point.x() == double(i + 1));
            require(std::abs(points[i].relative_time - .01 * (i + 1)) < 1e-7);
        }
        const auto segmented = convert(organized(padded), Type::GENERIC_PC2, 3);
        require(segmented.size() == 4 && std::abs(segmented.back().alpha_time - 1) < 1e-12);
    }
    auto m = organized(true); m->data.pop_back();
    require(convert(m, Type::GENERIC_PC2).empty());
    m = organized(false); m->row_step = 16;
    require(convert(m, Type::GENERIC_PC2).empty());
    for (uint32_t offset : {uint32_t(14), std::numeric_limits<uint32_t>::max()}) {
        m = organized(false); m->fields[0].offset = offset;
        bool rejected = false;
        try { convert(m, Type::GENERIC_PC2); } catch (const std::invalid_argument&) { rejected = true; }
        require(rejected);
    }
    // Reject stale duration after a previously valid scan and then an empty scan.
    CloudConvert2 converter; converter.lidar_type_ = Type::GENERIC_PC2;
    std::vector<std::vector<point3D>> clouds; std::vector<double> stamps;
    converter.Process(organized(false), clouds, stamps);
    require(converter.getTimeSpan() > 0);
    converter.Process(std::make_shared<Message>(), clouds, stamps);
    require(converter.getTimeSpan() == 0 && stamps.empty());
    std::cout << "PASS typed empty/degenerate/nonfinite/trimmed/normal scans; organized layouts and bounds\n";
}
