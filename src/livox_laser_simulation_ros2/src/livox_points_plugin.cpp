#include <rclcpp/rclcpp.hpp>
#include <gazebo_ros/node.hpp>
#include <rclcpp/logging.hpp>

#include <gazebo/physics/Model.hh>
#include <gazebo/physics/MultiRayShape.hh>// Store the latest laser scans into laserMsg
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/sensors/RaySensor.hh>
#include <gazebo/transport/Node.hh>
#include <chrono>
#include "ros2_livox/livox_points_plugin.h"
#include "ros2_livox/csv_reader.hpp"
#include "ros2_livox/livox_ode_multiray_shape.h"
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <omp.h>
#include <geometry_msgs/msg/point32.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace gazebo
{

    GZ_REGISTER_SENSOR_PLUGIN(LivoxPointsPlugin)

    LivoxPointsPlugin::LivoxPointsPlugin() {}

    LivoxPointsPlugin::~LivoxPointsPlugin() {}

    void convertDataToRotateInfo(const std::vector<std::vector<double>> &datas, std::vector<AviaRotateInfo> &avia_infos) {
        avia_infos.reserve(datas.size());
        double deg_2_rad = M_PI / 180.0;
        for (auto &data : datas) {
            if (data.size() == 3) {
                avia_infos.emplace_back();
                avia_infos.back().time = data[0];
                avia_infos.back().azimuth = data[1] * deg_2_rad;
                avia_infos.back().zenith = data[2] * deg_2_rad - M_PI_2; //转化成标准的右手系角度
            } else {
            RCLCPP_ERROR(rclcpp::get_logger("convertDataToRotateInfo"), "data size is not 3!");
            }
        }
    }

    void LivoxPointsPlugin::Load(gazebo::sensors::SensorPtr _parent, sdf::ElementPtr sdf) {
        node_ = gazebo_ros::Node::Get(sdf);
        
        std::vector<std::vector<double>> datas;
        std::string file_name = sdf->Get<std::string>("csv_file_name");
        RCLCPP_INFO(rclcpp::get_logger("LivoxPointsPlugin"), "load csv file name: %s", file_name.c_str());
        if (!CsvReader::ReadCsvFile(file_name, datas)) {
            RCLCPP_ERROR(node_->get_logger(), "Livox scan table unreadable or empty: %s", file_name.c_str());
            return;
        }
        aviaInfos.clear();
        convertDataToRotateInfo(datas, aviaInfos);
        const auto samples = sdf->Get<int>("samples");
        const auto downsample = sdf->Get<int>("downsample");
        scan_pattern_ = ros2_livox::ScanPattern::create(aviaInfos.size(), samples, downsample);
        if (!scan_pattern_) {
            RCLCPP_ERROR(node_->get_logger(),
                "Invalid Livox configuration: table size=%zu, samples=%d, downsample=%d",
                aviaInfos.size(), samples, downsample);
            return;
        }
        RCLCPP_INFO(node_->get_logger(), "Livox table=%zu, samples=%d, downsample=%d, rays=%zu",
            aviaInfos.size(), samples, std::max(1, downsample), scan_pattern_->rayCount());
        sdfPtr = sdf;
        auto rayElem = sdfPtr->GetElement("ray");
        auto scanElem = rayElem->GetElement("scan");
        auto rangeElem = rayElem->GetElement("range");


        raySensor = _parent;
        auto sensor_pose = raySensor->Pose();
        auto curr_scan_topic = sdf->Get<std::string>("topic");
        RCLCPP_INFO(rclcpp::get_logger("LivoxPointsPlugin"), "ros topic name: %s", curr_scan_topic.c_str());

        child_name = raySensor->Name();
        parent_name = raySensor->ParentName();
        size_t delimiter_pos = parent_name.find("::");
        parent_name = parent_name.substr(delimiter_pos + 2);

        node = transport::NodePtr(new transport::Node());
        node->Init(raySensor->WorldName());
        // PointCloud2 publisher
        cloud2_pub = node_->create_publisher<sensor_msgs::msg::PointCloud2>(curr_scan_topic, 10);

        scanPub = node->Advertise<msgs::LaserScanStamped>(curr_scan_topic+"laserscan", 50);

        RayPlugin::Load(_parent, sdfPtr);
        laserMsg.mutable_scan()->set_frame(_parent->ParentName());
        // parentEntity = world->GetEntity(_parent->ParentName());
        parentEntity = this->world->EntityByName(_parent->ParentName());
        //SendRosTf(sensor_pose, raySensor->ParentName(), raySensor->Name());
        auto physics = world->Physics();
        laserCollision = physics->CreateCollision("multiray", _parent->ParentName());
        laserCollision->SetName("ray_sensor_collision");
        laserCollision->SetRelativePose(_parent->Pose());
        laserCollision->SetInitialRelativePose(_parent->Pose());
        rayShape.reset(new gazebo::physics::LivoxOdeMultiRayShape(laserCollision));
        laserCollision->SetShape(rayShape);
        rayShape->RayShapes().reserve(scan_pattern_->rayCount());
        rayShape->Load(sdfPtr);
        rayShape->Init();
        minDist = rangeElem->Get<double>("min");
        maxDist = rangeElem->Get<double>("max");
        auto offset = laserCollision->RelativePose();
        ignition::math::Vector3d start_point, end_point;
        std::size_t phase = 0;
        for (std::size_t ray_index = 0; ray_index < scan_pattern_->rayCount(); ++ray_index) {
            const auto &rotate_info = aviaInfos.at(phase);
            phase = scan_pattern_->advanceRay(phase);
            ignition::math::Quaterniond ray;
            ray.Euler(ignition::math::Vector3d(0.0, rotate_info.zenith, rotate_info.azimuth));
            auto axis = offset.Rot() * ray * ignition::math::Vector3d(1.0, 0.0, 0.0);
            start_point = minDist * axis + offset.Pos();
            end_point = maxDist * axis + offset.Pos();
            rayShape->AddRay(start_point, end_point);
        }
        if (!scan_pattern_->matchesRays(rayShape->RayShapes())) {
            RCLCPP_ERROR(node_->get_logger(), "Livox ray initialization produced an invalid array");
            return;
        }
        // Publish every initialized member at once to the sensor update thread.
        scan_ready_.store(true, std::memory_order_release);
    }

    void LivoxPointsPlugin::OnNewLaserScans() {
        // RayPlugin::Load connects the callback before custom rays are initialized.
        if (!scan_ready_.load(std::memory_order_acquire)) {
            return;
        }
        ++scan_count_;
        if (scan_count_ % 10 == 0) {
            RCLCPP_INFO(node_->get_logger(), "Livox callback entered; ray count = %zu",
                rayShape->RayShapes().size());
        }

        std::vector<std::pair<int, AviaRotateInfo>> points_pair;
        if (!InitializeRays(points_pair, rayShape)) {
            RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                "Livox ray array does not match the configured scan; dropping frame");
            return;
        }
        rayShape->Update();
        // Create PointCloud2 message with the fields expected by the
        // FAST-LIO Mid360 preprocessing path.
        sensor_msgs::msg::PointCloud2 cloud2;
        cloud2.header.stamp = node_->get_clock()->now();
        cloud2.header.frame_id = raySensor->Name();

        // Reserve space
        int num_points = points_pair.size();
        cloud2.height = 1;
        cloud2.width = num_points;
        cloud2.is_dense = false;
        cloud2.is_bigendian = false;

        // Gazebo evaluates every ray in this callback at one simulation
        // instant. Publish an explicit zero per-point offset instead of
        // making FAST-LIO infer offsets from the Mid360 non-repetitive
        // pattern as if it were a spinning multi-line lidar.
        sensor_msgs::PointCloud2Modifier modifier(cloud2);
        modifier.setPointCloud2Fields(7,
            "x", 1, sensor_msgs::msg::PointField::FLOAT32,
            "y", 1, sensor_msgs::msg::PointField::FLOAT32,
            "z", 1, sensor_msgs::msg::PointField::FLOAT32,
            "intensity", 1, sensor_msgs::msg::PointField::FLOAT32,
            "time", 1, sensor_msgs::msg::PointField::FLOAT32,
            "tag", 1, sensor_msgs::msg::PointField::UINT8,
            "line", 1, sensor_msgs::msg::PointField::UINT8
        );
        modifier.resize(num_points);

        // Fill data
        sensor_msgs::PointCloud2Iterator<float> iter_x(cloud2, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(cloud2, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(cloud2, "z");
        sensor_msgs::PointCloud2Iterator<float> iter_intensity(cloud2, "intensity");
        sensor_msgs::PointCloud2Iterator<float> iter_time(cloud2, "time");
        sensor_msgs::PointCloud2Iterator<uint8_t> iter_tag(cloud2, "tag");
        sensor_msgs::PointCloud2Iterator<uint8_t> iter_line(cloud2, "line");

        size_t point_index = 0;

        for (auto &pair : points_pair) {
            auto range = rayShape->GetRange(pair.first);
            auto intensity = rayShape->GetRetro(pair.first);  // or set to 1.0

            if (range >= RangeMax() || range <= RangeMin()) {
                range = 0;
            }

            auto rotate_info = pair.second;
            ignition::math::Quaterniond ray;
            ray.Euler(ignition::math::Vector3d(0.0, rotate_info.zenith, rotate_info.azimuth));
            auto axis = ray * ignition::math::Vector3d(1.0, 0.0, 0.0);
            auto point = range * axis;

            *iter_x = point.X();
            *iter_y = point.Y();
            *iter_z = point.Z();
            *iter_intensity = static_cast<float>(intensity);  // or 1.0
            *iter_time = 0.0F;
            *iter_tag = 0x10;   // dummy value
            *iter_line = static_cast<uint8_t>(point_index % 4);  // dummy value

            ++iter_x; ++iter_y; ++iter_z;
            ++iter_intensity; ++iter_time; ++iter_tag; ++iter_line;
            ++point_index;
        }

        cloud2_pub->publish(cloud2);
        if (scan_count_ % 10 == 0) {
            RCLCPP_INFO(node_->get_logger(), "Livox PointCloud2 published; point count = %d",
                num_points);
        }
    }

    bool LivoxPointsPlugin::InitializeRays(std::vector<std::pair<int, AviaRotateInfo>> &points_pair,
                                           boost::shared_ptr<physics::LivoxOdeMultiRayShape> &ray_shape) {
        auto &rays = ray_shape->RayShapes();
        if (!scan_pattern_->matchesRays(rays)) {
            return false;
        }
        const auto offset = laserCollision->RelativePose();
        points_pair.reserve(rays.size());
        auto phase = scan_phase_;
        for (std::size_t ray_index = 0; ray_index < rays.size(); ++ray_index) {
            const auto &rotate_info = aviaInfos.at(phase);
            ignition::math::Quaterniond ray;
            ray.Euler(ignition::math::Vector3d(0.0, rotate_info.zenith, rotate_info.azimuth));
            const auto axis = offset.Rot() * ray * ignition::math::Vector3d(1.0, 0.0, 0.0);
            const auto start_point = minDist * axis + offset.Pos();
            const auto end_point = maxDist * axis + offset.Pos();
            rays[ray_index]->SetPoints(start_point, end_point);
            points_pair.emplace_back(static_cast<int>(ray_index), rotate_info);
            phase = scan_pattern_->advanceRay(phase);
        }
        scan_phase_ = scan_pattern_->advanceFrame(scan_phase_);
        return true;
    }

    void LivoxPointsPlugin::InitializeScan(msgs::LaserScan *&scan) {
        // Store the latest laser scans into laserMsg
        msgs::Set(scan->mutable_world_pose(), raySensor->Pose() + parentEntity->WorldPose());
        scan->set_angle_min(AngleMin().Radian());
        scan->set_angle_max(AngleMax().Radian());
        scan->set_angle_step(AngleResolution());
        scan->set_count(RangeCount());

        scan->set_vertical_angle_min(VerticalAngleMin().Radian());
        scan->set_vertical_angle_max(VerticalAngleMax().Radian());
        scan->set_vertical_angle_step(VerticalAngleResolution());
        scan->set_vertical_count(VerticalRangeCount());

        scan->set_range_min(RangeMin());
        scan->set_range_max(RangeMax());

        scan->clear_ranges();
        scan->clear_intensities();

        unsigned int rangeCount = RangeCount();
        unsigned int verticalRangeCount = VerticalRangeCount();

        for (unsigned int j = 0; j < verticalRangeCount; ++j)
        {
            for (unsigned int i = 0; i < rangeCount; ++i)
            {
                scan->add_ranges(0);
                scan->add_intensities(0);
            }
        }
    }

    ignition::math::Angle LivoxPointsPlugin::AngleMin() const
    {
        if (rayShape)
            return rayShape->MinAngle();
        else
            return -1;
    }

    ignition::math::Angle LivoxPointsPlugin::AngleMax() const
    {
        if (rayShape)
        {
            return ignition::math::Angle(rayShape->MaxAngle().Radian());
        }
        else
            return -1;
    }

    double LivoxPointsPlugin::GetRangeMin() const { return RangeMin(); }

    double LivoxPointsPlugin::RangeMin() const
    {
        if (rayShape)
            return rayShape->GetMinRange();
        else
            return -1;
    }

    double LivoxPointsPlugin::GetRangeMax() const { return RangeMax(); }

    double LivoxPointsPlugin::RangeMax() const
    {
        if (rayShape)
            return rayShape->GetMaxRange();
        else
            return -1;
    }

    double LivoxPointsPlugin::GetAngleResolution() const { return AngleResolution(); }

    double LivoxPointsPlugin::AngleResolution() const { return (AngleMax() - AngleMin()).Radian() / (RangeCount() - 1); }

    double LivoxPointsPlugin::GetRangeResolution() const { return RangeResolution(); }

    double LivoxPointsPlugin::RangeResolution() const
    {
        if (rayShape)
            return rayShape->GetResRange();
        else
            return -1;
    }

    int LivoxPointsPlugin::GetRayCount() const { return RayCount(); }

    int LivoxPointsPlugin::RayCount() const
    {
        if (rayShape)
            return rayShape->GetSampleCount();
        else
            return -1;
    }

    int LivoxPointsPlugin::GetRangeCount() const { return RangeCount(); }

    int LivoxPointsPlugin::RangeCount() const
    {
        if (rayShape)
            return rayShape->GetSampleCount() * rayShape->GetScanResolution();
        else
            return -1;
    }

    int LivoxPointsPlugin::GetVerticalRayCount() const { return VerticalRayCount(); }

    int LivoxPointsPlugin::VerticalRayCount() const
    {
        if (rayShape)
            return rayShape->GetVerticalSampleCount();
        else
            return -1;
    }

    int LivoxPointsPlugin::GetVerticalRangeCount() const { return VerticalRangeCount(); }

    int LivoxPointsPlugin::VerticalRangeCount() const
    {
        if (rayShape)
            return rayShape->GetVerticalSampleCount() * rayShape->GetVerticalScanResolution();
        else
            return -1;
    }

    ignition::math::Angle LivoxPointsPlugin::VerticalAngleMin() const
    {
        if (rayShape)
        {
            return ignition::math::Angle(rayShape->VerticalMinAngle().Radian());
        }
        else
            return -1;
    }

    ignition::math::Angle LivoxPointsPlugin::VerticalAngleMax() const
    {
        if (rayShape)
        {
            return ignition::math::Angle(rayShape->VerticalMaxAngle().Radian());
        }
        else
            return -1;
    }

    double LivoxPointsPlugin::GetVerticalAngleResolution() const { return VerticalAngleResolution(); }

    double LivoxPointsPlugin::VerticalAngleResolution() const
    {
        return (VerticalAngleMax() - VerticalAngleMin()).Radian() / (VerticalRangeCount() - 1);
    }


}
