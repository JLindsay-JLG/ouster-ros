#include <gtest/gtest.h>
#include <ouster/lidar_scan.h>

// prevent clang-format from altering the location of "ouster_ros/os_ros.h", the
// header file needs to be the first include due to PCL_NO_PRECOMPILE flag
// clang-format off
#include "ouster_ros/os_ros.h"
// clang-format on
#include "ouster_ros/sensor_point_types.h"
#include "ouster_ros/common_point_types.h"
#include "ouster_ros/os_point.h"
#include "../src/point_meta_helpers.h"
#include "../src/point_cloud_compose.h"

class PointCloudComposeTest : public ::testing::Test {
   protected:
    void SetUp() override {}

    void TearDown() override {}
};

using namespace std;
using namespace ouster_ros;
using namespace ouster::sdk::core;

// TODO: generalize the test case!

TEST_F(PointCloudComposeTest, MapLidarScanFields) {
    const auto WIDTH = 5U;
    const auto HEIGHT = 3U;
    const auto SAMPLES = WIDTH * HEIGHT;
    UDPProfileLidar lidar_udp_profile =
        UDPProfileLidar::RNG19_RFL8_SIG16_NIR16_DUAL;

    LidarScan ls(WIDTH, HEIGHT, lidar_udp_profile);

    auto fill_data = [](auto& img, auto base, auto count) {
        auto* p = img.data();
        for (auto i = 0U; i < count; ++i)
            p[i] =
                static_cast<std::remove_reference_t<decltype(p[0])>>(base + i);
    };

    auto range = ls.field<uint32_t>(ChanField::RANGE);
    auto signal = ls.field<uint16_t>(ChanField::SIGNAL);
    auto reflect = ls.field<uint8_t>(ChanField::REFLECTIVITY);
    auto near_ir = ls.field<uint16_t>(ChanField::NEAR_IR);

    // choose a base value that could ultimately wrap around
    fill_data(range, static_cast<uint32_t>(1 + (1ULL << 32) - SAMPLES / 2),
              SAMPLES);
    fill_data(signal, static_cast<uint16_t>(3 + (1 << 16) - SAMPLES / 2),
              SAMPLES);
    fill_data(reflect, static_cast<uint8_t>(5 + (1 << 8) - SAMPLES / 2),
              SAMPLES);
    fill_data(near_ir, static_cast<uint16_t>(7 + (1 << 16) - SAMPLES / 2),
              SAMPLES);

    ouster_ros::Cloud<Point_RNG19_RFL8_SIG16_NIR16_DUAL> cloud{WIDTH, HEIGHT};

    auto ls_tuple =
        make_lidar_scan_tuple<0, Profile_RNG19_RFL8_SIG16_NIR16_DUAL.size(),
                              Profile_RNG19_RFL8_SIG16_NIR16_DUAL>(ls);

    ouster_ros::Point_RNG19_RFL8_SIG16_NIR16_DUAL pt;

    for (auto src_idx = 0U; src_idx < SAMPLES; ++src_idx) {
        copy_lidar_scan_fields_to_point<0>(pt, ls_tuple, src_idx);
        EXPECT_EQ(point::get<5>(pt), range(0, src_idx));
        EXPECT_EQ(point::get<6>(pt), signal(0, src_idx));
        EXPECT_EQ(point::get<7>(pt), reflect(0, src_idx));
        EXPECT_EQ(point::get<8>(pt), near_ir(0, src_idx));
    }

}

TEST_F(PointCloudComposeTest, MissingWindowOnOlderFirmware) {
    auto check_point = [](auto point, const auto& fields) {
        point.window = 99;
        copy_lidar_scan_fields_to_point<0>(point, fields, 17);
        EXPECT_EQ(point.range, 1234U);
        EXPECT_EQ(point.window, 0U);
    };

    LidarScan single(16, 2, UDPProfileLidar::RNG19_RFL8_SIG16_NIR16);
    single.del_field(ChanField::WINDOW);
    single.field<uint32_t>(ChanField::RANGE).setConstant(1234);
    check_point(Point_RNG19_RFL8_SIG16_NIR16{},
                make_lidar_scan_tuple<
                    0, Profile_RNG19_RFL8_SIG16_NIR16.size(),
                    Profile_RNG19_RFL8_SIG16_NIR16>(single));

    LidarScan dual(16, 2, UDPProfileLidar::RNG19_RFL8_SIG16_NIR16_DUAL);
    dual.del_field(ChanField::WINDOW);
    dual.field<uint32_t>(ChanField::RANGE).setConstant(1234);
    dual.field<uint32_t>(ChanField::RANGE2).setConstant(1234);
    check_point(Point_RNG19_RFL8_SIG16_NIR16_DUAL{},
                make_lidar_scan_tuple<
                    0, Profile_RNG19_RFL8_SIG16_NIR16_DUAL.size(),
                    Profile_RNG19_RFL8_SIG16_NIR16_DUAL>(dual));
    check_point(Point_RNG19_RFL8_SIG16_NIR16_DUAL{},
                make_lidar_scan_tuple<
                    0, Profile_RNG19_RFL8_SIG16_NIR16_DUAL_2ND_RETURN.size(),
                    Profile_RNG19_RFL8_SIG16_NIR16_DUAL_2ND_RETURN>(dual));
}

TEST_F(PointCloudComposeTest, PreservesAvailableWindow) {
    LidarScan ls(16, 2, UDPProfileLidar::RNG19_RFL8_SIG16_NIR16);
    ls.field<uint8_t>(ChanField::WINDOW).setConstant(42);

    auto fields = make_lidar_scan_tuple<
        0, Profile_RNG19_RFL8_SIG16_NIR16.size(),
        Profile_RNG19_RFL8_SIG16_NIR16>(ls);
    Point_RNG19_RFL8_SIG16_NIR16 point;
    copy_lidar_scan_fields_to_point<0>(point, fields, 17);
    EXPECT_EQ(point.window, 42U);
}

TEST_F(PointCloudComposeTest, MissingRequiredFieldStillThrows) {
    LidarScan ls(16, 2, UDPProfileLidar::RNG19_RFL8_SIG16_NIR16);
    ls.del_field(ChanField::RANGE);

    EXPECT_THROW(
        (make_lidar_scan_tuple<0, Profile_RNG19_RFL8_SIG16_NIR16.size(),
                              Profile_RNG19_RFL8_SIG16_NIR16>(ls)),
        std::out_of_range);
}
