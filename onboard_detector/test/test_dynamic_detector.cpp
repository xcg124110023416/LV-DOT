#include <gtest/gtest.h>
#include <ros/callback_queue.h>
#include <onboard_detector/dynamicDetector.h>

namespace onboardDetector {
struct DynamicDetectorTestAccess {
    static std::vector<box3D> fuse(std::vector<box3D> boxes, bool validDepth = true, int people = 1) {
        dynamicDetector d;
        const auto now = ros::Time::now();
        sourceFrames(d, now, now);
        d.enableYoloFiltering_ = true;
        d.yoloDetectionResults_.header.stamp = now;
        vision_msgs::Detection2D person;
        person.bbox.center.x = person.bbox.center.y = 32;
        person.bbox.size_x = person.bbox.size_y = 48;
        d.yoloDetectionResults_.detections.assign(people, person);
        d.cx_ = d.cy_ = d.cxC_ = d.cyC_ = 31;
        d.fx_ = d.fy_ = d.fxC_ = d.fyC_ = 100;
        d.depthScale_ = 1000;
        d.depthImage_ = cv::Mat(64, 64, CV_16UC1, cv::Scalar(validDepth ? 2000 : 0));
        d.depthImage_.row(8).setTo(4500);  // background behind torso
        d.positionDepth_.setZero();
        d.orientationDepth_ << 0, 0, 1, -1, 0, 0, 0, -1, 0;
        d.lidarBBoxes_ = boxes;
        d.lidarClusters_.resize(boxes.size());
        for (auto& cluster : d.lidarClusters_) cluster.points->push_back(pcl::PointXYZ(2, 0, 0));
        d.fusePeople();
        EXPECT_EQ(d.filteredBBoxes_.size(), d.filteredPcClusters_.size());
        EXPECT_EQ(d.filteredBBoxes_.size(), d.filteredPcClusterCenters_.size());
        EXPECT_EQ(d.filteredBBoxes_.size(), d.filteredPcClusterStds_.size());
        return d.filteredBBoxes_;
    }

    static size_t remember(dynamicDetector& d, double t, double image, bool supported = true) {
        d.position_.setZero();
        d.constrainSize_ = false;
        d.classificationHeader_ = d.trackingHeader_;
        d.trackingHeader_.stamp.fromSec(t);
        d.trackingHeader_.frame_id = "map";
        d.yoloDetectionResults_.header.stamp.fromSec(image);
        box3D b{};
        b.x = 1.0;
        b.is_human = image > 0;
        d.boxHist_ = {{b}};
        d.lidarBBoxes_.assign(supported ? 1 : 0, b);
        d.dynamicBBoxes_.clear();
        d.extendConfirmations();
        EXPECT_EQ(b.is_human, d.boxHist_.front().front().is_human);
        return d.dynamicBBoxes_.size();
    }

    static void configure(dynamicDetector& detector) {
        detector.featureWeights_ = Eigen::VectorXd::Ones(9);
        detector.position_.setZero();
        detector.maxMatchRange_ = 0.5;
        detector.maxMatchSizeRange_ = 0.5;
        detector.kfAvgFrames_ = 10;
        detector.histSize_ = 100;
        detector.fixSizeHistThresh_ = 10;
        detector.eP_ = 0.25;
        detector.eQPos_ = 0.01;
        detector.eQVel_ = detector.eQAcc_ = 0.05;
        detector.eRPos_ = 0.04;
        detector.eRVel_ = 0.3;
        detector.eRAcc_ = 0.6;
    }

    static void observe(dynamicDetector& detector, double stamp = 1.0, double x = 0.0, bool human = false) {
        box3D box{};
        box.x = x;
        box.x_width = box.y_width = box.z_width = 1.0;
        box.is_human = box.is_dynamic = human;
        detector.filteredBBoxes_ = {box};
        detector.filteredPcClusters_ = {{}};
        detector.filteredPcClusterCenters_ = {Eigen::Vector3d::Zero()};
        detector.detectionHeader_.stamp.fromSec(stamp);
        detector.detectionHeader_.frame_id = "world";
    }

    static void observeEmpty(dynamicDetector& detector) {
        detector.filteredBBoxes_.clear();
        detector.filteredPcClusters_.clear();
        detector.filteredPcClusterCenters_.clear();
        detector.detectionHeader_.stamp += ros::Duration(0.1);
    }

    static void expectTracks(const dynamicDetector& detector, size_t count) {
        EXPECT_EQ(count, detector.boxHist_.size());
        EXPECT_EQ(count, detector.pcHist_.size());
        EXPECT_EQ(count, detector.pcCenterHist_.size());
        EXPECT_EQ(count, detector.measurementHist_.size());
        EXPECT_EQ(count, detector.filters_.size());
        EXPECT_EQ(count, detector.trackedBBoxes_.size());
    }

    static size_t trackLength(const dynamicDetector& detector) {
        return detector.boxHist_.at(0).size();
    }

    static double velocity(const dynamicDetector& detector) {
        return detector.trackedBBoxes_.at(0).Vx;
    }

    static void updateTracks(dynamicDetector& detector) {
        detector.updateTracks();
    }

    static void configureClassification(dynamicDetector& detector) {
        detector.skipFrame_ = 5;
        detector.forceDynaFrames_ = 10;
        detector.forceDynaCheckRange_ = 30;
        detector.dynaVelThresh_ = 0.2;
        detector.dynaVoteThresh_ = 0.8;
        detector.dynamicConsistThresh_ = 15;
        detector.constrainSize_ = false;
    }

    static size_t classifyTracks(dynamicDetector& detector) {
        detector.classifyTracks();
        return detector.dynamicBBoxes_.size();
    }

    static void publishClassifiedBoxes(dynamicDetector& detector, const ros::Publisher& publisher,
                                       const std::vector<box3D>& boxes) {
        detector.dynObstaclesPub_ = publisher;
        detector.position_ = Eigen::Vector3d(10.0, -4.0, 0.0);
        detector.classificationHeader_.stamp = ros::Time::now();
        detector.classificationHeader_.frame_id = "world";
        detector.dynamicBBoxes_ = boxes;
        detector.publishDynamicObstacles();
    }

    static void sourceFrames(dynamicDetector& detector, ros::Time depth, ros::Time lidar) {
        detector.enableDepthDetection_ = true;
        detector.enableLidarDetection_ = true;
        detector.depthHeader_.stamp = depth;
        detector.depthHeader_.frame_id = "world";
        detector.lidarDetectionHeader_.stamp = lidar;
        detector.lidarDetectionHeader_.frame_id = "world";
    }

    static bool selectFrame(dynamicDetector& detector, ros::Time now, std_msgs::Header& header) {
        return detector.selectDetectionHeader(now, header);
    }

    static void consumeFrame(dynamicDetector& detector) {
        detector.usedDepthStamp_ = detector.depthHeader_.stamp;
        detector.usedLidarStamp_ = detector.lidarDetectionHeader_.stamp;
    }

    static bool usesYolo(dynamicDetector& detector, ros::Time stamp, ros::Time now, bool hasBox = true) {
        detector.enableYoloFiltering_ = true;
        detector.yoloDetectionResults_.header.stamp = stamp;
        detector.yoloDetectionResults_.detections.resize(hasBox ? 1 : 0);
        return detector.hasFreshYoloDetections(now);
    }

    static std::vector<box3D> matchLidarBoxesWithYolo(dynamicDetector& detector,
                                                    const std::vector<box3D>& boxes) {
        const auto stamp = ros::Time::now();
        sourceFrames(detector, stamp, stamp);
        detector.enableYoloFiltering_ = true;
        detector.enableDebugVisualization_ = false;
        detector.yoloDetectionResults_.header.stamp = stamp;
        auto& detections = detector.yoloDetectionResults_.detections;
        detections.resize(1);
        detections[0].bbox.center.x = 320.0;
        detections[0].bbox.center.y = 240.0;
        detections[0].bbox.size_x = detections[0].bbox.size_y = 100.0;
        detector.orientationColor_.setIdentity();
        detector.positionColor_.setZero();
        detector.fxC_ = detector.fyC_ = 400.0;
        detector.cxC_ = 320.0;
        detector.cyC_ = 240.0;
        detector.lidarBBoxes_ = boxes;
        detector.lidarClusters_.resize(boxes.size());
        for (auto& cluster : detector.lidarClusters_) {
            cluster.dimensions.setZero();
            cluster.eigen_vectors.setIdentity();
            cluster.eigen_values.setZero();
        }
        detector.filterLVBBoxes();
        return detector.filteredBBoxes_;
    }

    static Eigen::Matrix4d lidarPose(dynamicDetector& detector, bool raw, const geometry_msgs::Pose& pose) {
        detector.lidarInputFrame_ = raw ? "lidar" : "body";
        detector.body2Lidar_ = Eigen::Matrix4d::Identity();
        detector.body2Lidar_(1, 3) = -0.03;
        detector.body2Lidar_(2, 3) = 0.05;
        EXPECT_TRUE(detector.acceptsLidarFrame(raw ? "laser" : "body", "body"));
        EXPECT_FALSE(detector.acceptsLidarFrame(raw ? "body" : "laser", "body"));
        return detector.getLidarCloudPose(pose);
    }

    static std::vector<Eigen::Vector3d> projectDepth(dynamicDetector& detector) {
        detector.depthImage_ = (cv::Mat_<uint16_t>(1, 7) << 1000, 0, 300, 0, 1200, 0, 1300);
        detector.skipPixel_ = 2;
        detector.depthFilterMargin_ = 0;
        detector.depthScale_ = 1000.0;
        detector.depthMinValue_ = 0.5;
        detector.depthMaxValue_ = detector.raycastMaxLength_ = 5.0;
        detector.fx_ = detector.fy_ = 1.0;
        detector.cx_ = detector.cy_ = 0.0;
        detector.orientationDepth_.setIdentity();
        detector.positionDepth_.setZero();
        detector.projectDepthImage();
        return detector.projPoints_;
    }
};

TEST(GuidedFusion, TorsoForegroundAndIndependentVision) {
    const auto boxes = DynamicDetectorTestAccess::fuse({});
    ASSERT_EQ(1u, boxes.size());
    EXPECT_TRUE(boxes[0].is_human);
    EXPECT_NEAR(2.0, boxes[0].x, 1e-6);
    EXPECT_NEAR(0.0, boxes[0].x_width, 1e-6);
    EXPECT_TRUE(DynamicDetectorTestAccess::fuse({}, false).empty());
}

TEST(GuidedFusion, RequiresHeightOverlapAndMutualSeparation) {
    box3D laser{};
    laser.x = 2.1;
    laser.x_width = laser.y_width = laser.z_width = 0.2;
    const auto fused = DynamicDetectorTestAccess::fuse({laser});
    ASSERT_EQ(1u, fused.size());
    EXPECT_TRUE(fused[0].is_human);
    EXPECT_EQ(laser.x, fused[0].x);
    EXPECT_EQ(laser.x_width, fused[0].x_width);
    EXPECT_GT(fused[0].z_width, laser.z_width);
    auto other = laser;
    other.x += 0.03;
    const auto ambiguous = DynamicDetectorTestAccess::fuse({laser, other});
    ASSERT_EQ(2u, ambiguous.size());
    EXPECT_FALSE(ambiguous[0].is_human);
    EXPECT_FALSE(ambiguous[1].is_human);
    const auto duplicate = DynamicDetectorTestAccess::fuse({laser}, true, 2);
    ASSERT_EQ(1u, duplicate.size());
    EXPECT_FALSE(duplicate[0].is_human);
    laser.z = 3.0;
    const auto separate = DynamicDetectorTestAccess::fuse({laser});
    ASSERT_EQ(2u, separate.size());
    EXPECT_FALSE(separate[0].is_human);
    EXPECT_TRUE(separate[1].is_human);
}

TEST(GuidedFusion, RequiresDistinctImagesAndContinuousLaserSupport) {
    dynamicDetector d;
    using Access = DynamicDetectorTestAccess;
    Access::remember(d, 10.0, 10.0);
    Access::remember(d, 10.1, 10.0);
    EXPECT_EQ(0u, Access::remember(d, 10.2, 0));
    Access::remember(d, 10.3, 10.3);
    Access::remember(d, 10.4, 10.4);
    EXPECT_EQ(1u, Access::remember(d, 10.5, 0));
    EXPECT_EQ(0u, Access::remember(d, 10.6, 0, false));
    EXPECT_EQ(0u, Access::remember(d, 10.7, 0));
    Access::remember(d, 10.8, 10.8);
    Access::remember(d, 10.9, 10.9);
    EXPECT_EQ(0u, Access::remember(d, 11.3, 0));
}

TEST(DynamicDetectorTracking, RepeatedStampPreservesHistoryButObservedEmptyFrameClearsIt) {
    dynamicDetector detector;
    DynamicDetectorTestAccess::configure(detector);
    DynamicDetectorTestAccess::observe(detector);
    DynamicDetectorTestAccess::updateTracks(detector);
    DynamicDetectorTestAccess::expectTracks(detector, 1);
    EXPECT_EQ(1u, DynamicDetectorTestAccess::trackLength(detector));
    DynamicDetectorTestAccess::updateTracks(detector);
    DynamicDetectorTestAccess::expectTracks(detector, 1);
    EXPECT_EQ(1u, DynamicDetectorTestAccess::trackLength(detector));

    DynamicDetectorTestAccess::observeEmpty(detector);
    DynamicDetectorTestAccess::updateTracks(detector);
    DynamicDetectorTestAccess::expectTracks(detector, 0);
}

TEST(DynamicDetectorTracking, UsesMeasurementTimeAcrossIrregularFramesAndResetsAfterGap) {
    dynamicDetector detector;
    DynamicDetectorTestAccess::configure(detector);
    double stamp = 1.0;
    for (int i = 0; i <= 40; ++i) {
        DynamicDetectorTestAccess::observe(detector, stamp, stamp - 1.0);
        DynamicDetectorTestAccess::updateTracks(detector);
        EXPECT_LE(DynamicDetectorTestAccess::velocity(detector), 1.10) << "observation " << i;
        stamp += i % 2 == 0 ? 0.08 : 0.12;
    }
    EXPECT_EQ(41u, DynamicDetectorTestAccess::trackLength(detector));
    EXPECT_NEAR(1.0, DynamicDetectorTestAccess::velocity(detector), 0.05);

    DynamicDetectorTestAccess::observe(detector, stamp - 0.2, 100.0);
    DynamicDetectorTestAccess::updateTracks(detector);
    EXPECT_EQ(41u, DynamicDetectorTestAccess::trackLength(detector));
    EXPECT_NEAR(1.0, DynamicDetectorTestAccess::velocity(detector), 0.05);

    DynamicDetectorTestAccess::observe(detector, stamp + 0.6, stamp - 1.0);
    DynamicDetectorTestAccess::updateTracks(detector);
    EXPECT_EQ(1u, DynamicDetectorTestAccess::trackLength(detector));
    EXPECT_DOUBLE_EQ(0.0, DynamicDetectorTestAccess::velocity(detector));
}

TEST(DynamicDetectorTiming, DualSensorFusionWaitsForNewFramesFromBothSources) {
    dynamicDetector detector;
    std_msgs::Header header;
    DynamicDetectorTestAccess::sourceFrames(detector, ros::Time(2, 0), ros::Time());
    EXPECT_FALSE(DynamicDetectorTestAccess::selectFrame(detector, ros::Time(2, 0), header));

    DynamicDetectorTestAccess::sourceFrames(detector, ros::Time(2, 0), ros::Time(1, 950000000));
    ASSERT_TRUE(DynamicDetectorTestAccess::selectFrame(detector, ros::Time(2, 0), header));
    EXPECT_EQ(ros::Time(1, 950000000), header.stamp);
    EXPECT_EQ("world", header.frame_id);
    DynamicDetectorTestAccess::consumeFrame(detector);

    DynamicDetectorTestAccess::sourceFrames(detector, ros::Time(2, 100000000), ros::Time(1, 950000000));
    EXPECT_FALSE(DynamicDetectorTestAccess::selectFrame(detector, ros::Time(2, 100000000), header));
    DynamicDetectorTestAccess::sourceFrames(detector, ros::Time(2, 400000000), ros::Time(2, 200000000));
    EXPECT_FALSE(DynamicDetectorTestAccess::selectFrame(detector, ros::Time(2, 400000000), header));
    DynamicDetectorTestAccess::sourceFrames(detector, ros::Time(2, 400000000), ros::Time(2, 380000000));
    EXPECT_FALSE(DynamicDetectorTestAccess::selectFrame(detector, ros::Time(3, 0), header));
    ASSERT_TRUE(DynamicDetectorTestAccess::selectFrame(detector, ros::Time(2, 400000000), header));
    EXPECT_EQ(ros::Time(2, 380000000), header.stamp);
}

TEST(DynamicDetectorTiming, YoloBoxesMustBeFreshAndCloseToBothSensorFrames) {
    dynamicDetector detector;
    const ros::Time now(2, 200000000);
    DynamicDetectorTestAccess::sourceFrames(detector, ros::Time(2, 0), ros::Time(2, 100000000));
    EXPECT_TRUE(DynamicDetectorTestAccess::usesYolo(detector, ros::Time(1, 950000000), now));
    EXPECT_FALSE(DynamicDetectorTestAccess::usesYolo(detector, ros::Time(1, 720000000), now));
    EXPECT_FALSE(DynamicDetectorTestAccess::usesYolo(detector, ros::Time(2, 0), ros::Time(2, 600000000)));
    EXPECT_FALSE(DynamicDetectorTestAccess::usesYolo(detector, ros::Time(2, 300000000), now));
    EXPECT_FALSE(DynamicDetectorTestAccess::usesYolo(detector, ros::Time(2, 0), now, false));
}

TEST(DynamicDetectorGeometry, YoloProjectionSkipsNearPlaneAndKeepsLidarBoxIndices) {
    dynamicDetector detector;
    const auto makeBox = [](double x, double z, double width) {
        box3D box{};
        box.x = x;
        box.z = z;
        box.x_width = box.y_width = width;
        return box;
    };
    const std::vector<box3D> lidarBoxes{
        makeBox(1.0, 0.0, 0.5),
        makeBox(0.0, -1.0, 0.5),
        makeBox(0.0, 0.05, 0.0125),
        makeBox(0.0, 0.10, 0.025),
        makeBox(0.0, 2.0, 0.6),
    };
    const auto matched = DynamicDetectorTestAccess::matchLidarBoxesWithYolo(detector, lidarBoxes);
    ASSERT_EQ(lidarBoxes.size(), matched.size());
    for (size_t i = 0; i < matched.size(); ++i) {
        EXPECT_DOUBLE_EQ(lidarBoxes[i].x, matched[i].x);
        EXPECT_DOUBLE_EQ(lidarBoxes[i].z, matched[i].z);
        EXPECT_EQ(i == 4, matched[i].is_human) << "LiDAR box " << i;
        EXPECT_EQ(i == 4, matched[i].is_dynamic) << "LiDAR box " << i;
    }
}

TEST(DynamicDetectorTracking, OldYoloLabelsDoNotClassifyAnUnmovingTrackAsDynamic) {
    dynamicDetector detector;
    DynamicDetectorTestAccess::configure(detector);
    DynamicDetectorTestAccess::configureClassification(detector);
    for (int i = 0; i < 31; ++i) {
        DynamicDetectorTestAccess::observe(detector, 1.0 + 0.1*i, 2.0, true);
        DynamicDetectorTestAccess::updateTracks(detector);
        ASSERT_EQ(1u, DynamicDetectorTestAccess::classifyTracks(detector));
    }
    DynamicDetectorTestAccess::observe(detector, 4.1, 2.0, false);
    DynamicDetectorTestAccess::updateTracks(detector);
    ASSERT_EQ(32u, DynamicDetectorTestAccess::trackLength(detector));
    EXPECT_EQ(0u, DynamicDetectorTestAccess::classifyTracks(detector));
}

TEST(DynamicDetectorPublication, KeepsNearestFiveByHorizontalDistance) {
    ros::CallbackQueue callbacks;
    dynamicDetector detector;
    ros::NodeHandle nh;
    nh.setCallbackQueue(&callbacks);
    const auto publisher = nh.advertise<onboard_detector::DynamicObstacles>("test_dynamic_obstacles_info", 1);
    onboard_detector::DynamicObstacles::ConstPtr received;
    const auto subscriber = nh.subscribe<onboard_detector::DynamicObstacles>("test_dynamic_obstacles_info", 1,
        [&](const onboard_detector::DynamicObstacles::ConstPtr& msg) { received = msg; });
    const auto deadline = ros::WallTime::now() + ros::WallDuration(2.0);
    while (publisher.getNumSubscribers() == 0 && ros::WallTime::now() < deadline) {
        ros::WallDuration(0.01).sleep();
    }
    ASSERT_GT(publisher.getNumSubscribers(), 0u);

    const std::vector<Eigen::Vector2d> positions{
        {16.0, -4.0}, {10.0, -2.0}, {10.0, -9.0}, {11.0, -4.0},
        {10.0, -7.0}, {6.0, -4.0}, {15.0, -4.0}
    };
    std::vector<box3D> boxes(positions.size(), box3D{});
    for (size_t i = 0; i < boxes.size(); ++i) {
        boxes[i].x = positions[i].x();
        boxes[i].y = positions[i].y();
        boxes[i].z = i == 3 ? 10.0 : 0.0;
        boxes[i].Vx = 0.1 * i;
        boxes[i].x_width = 0.2 + 0.1 * i;
        boxes[i].y_width = boxes[i].z_width = 0.5;
    }

    const auto checkPublication = [&](const std::vector<size_t>& expected) {
        received.reset();
        DynamicDetectorTestAccess::publishClassifiedBoxes(detector, publisher, boxes);
        const auto receiveDeadline = ros::WallTime::now() + ros::WallDuration(2.0);
        while (!received && ros::WallTime::now() < receiveDeadline) {
            callbacks.callAvailable(ros::WallDuration(0.01));
        }
        ASSERT_TRUE(received);
        ASSERT_EQ(expected.size(), received->num);
        ASSERT_EQ(expected.size(), received->position.size());
        ASSERT_EQ(expected.size(), received->velocity.size());
        ASSERT_EQ(expected.size(), received->size.size());
        for (size_t i = 0; i < expected.size(); ++i) {
            const auto& box = boxes[expected[i]];
            EXPECT_DOUBLE_EQ(box.x, received->position[i].x);
            EXPECT_DOUBLE_EQ(box.y, received->position[i].y);
            EXPECT_DOUBLE_EQ(box.Vx, received->velocity[i].x);
            EXPECT_DOUBLE_EQ(box.x_width, received->size[i].x);
        }
    };
    checkPublication({3, 1, 4, 5, 2});
    boxes.resize(5);
    checkPublication({0, 1, 2, 3, 4});
    boxes.clear();
    checkPublication({});
}

TEST(DynamicDetectorGeometry, BodyCloudUsesOnlyOdometryAndRawCloudUsesExtrinsics) {
    dynamicDetector detector;
    geometry_msgs::Pose pose;
    pose.orientation.z = pose.orientation.w = std::sqrt(0.5);
    pose.position.x = 2.0;
    pose.position.y = 3.0;
    const Eigen::Vector4d point(1.0, 0.0, 1.0, 1.0);
    const Eigen::Vector4d body = DynamicDetectorTestAccess::lidarPose(detector, false, pose) * point;
    const Eigen::Vector4d raw = DynamicDetectorTestAccess::lidarPose(detector, true, pose) * point;
    EXPECT_TRUE(body.isApprox(Eigen::Vector4d(2.0, 4.0, 1.0, 1.0)));
    EXPECT_TRUE(raw.isApprox(Eigen::Vector4d(2.03, 4.0, 1.05, 1.0)));
}

TEST(DynamicDetectorGeometry, NearDepthPixelDoesNotSkipOtherColumns) {
    dynamicDetector detector;
    const auto points = DynamicDetectorTestAccess::projectDepth(detector);
    ASSERT_EQ(3u, points.size());
    EXPECT_TRUE(points[0].isApprox(Eigen::Vector3d(0.0, 0.0, 1.0)));
    EXPECT_TRUE(points[1].isApprox(Eigen::Vector3d(4.8, 0.0, 1.2)));
    EXPECT_TRUE(points[2].isApprox(Eigen::Vector3d(7.8, 0.0, 1.3)));
}

TEST(DynamicDetectorGeometry, UvDepthRunMustFitInsideImage) {
    UVdetector detector;
    detector.col_scale = 1.0;
    detector.row_downsample = 1;
    detector.min_dist = 500;
    detector.max_dist = 3700;
    detector.depthScale_ = 1000.0;
    detector.fx = detector.fy = 1.0;
    detector.px = detector.py = 0.0;
    detector.bounding_box_U = {cv::Rect(3, 4, 1, 6)};
    detector.depth = cv::Mat::zeros(32, 8, CV_16UC1);
    detector.depth.rowRange(24, 32).setTo(1100);
    detector.extract_3Dbox();
    EXPECT_TRUE(detector.box3Ds.empty());
    EXPECT_TRUE(detector.bounding_box_D.empty());

    detector.depth.rowRange(10, 32).setTo(1100);
    detector.extract_3Dbox();
    ASSERT_EQ(1u, detector.box3Ds.size());
    ASSERT_EQ(1u, detector.bounding_box_D.size());
    EXPECT_EQ(10, detector.bounding_box_D[0].y);
    EXPECT_EQ(6, detector.bounding_box_D[0].height);
}
}  // namespace onboardDetector

int main(int argc, char** argv) {
    ros::init(argc, argv, "test_dynamic_detector", ros::init_options::AnonymousName | ros::init_options::NoRosout);
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
