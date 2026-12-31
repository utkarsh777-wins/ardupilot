#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if HAL_ENABLE_DRONECAN_DRIVERS
#include <AP_DroneCAN/AP_DroneCAN.h>
#include <AP_ADSB/AP_ADSB.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Param/AP_Param.h>

#if HAL_ADSB_ENABLED

namespace
{

__attribute__((noinline)) static void poison_stack()
{
    volatile uint8_t scratch[512];
    for (size_t i = 0; i < sizeof(scratch); i++) {
        scratch[i] = 0xFF;
    }
}

static AP_ADSB &get_adsb()
{
#if HAL_LOGGING_ENABLED
    static AP_Logger logger;
    (void)logger;
#endif
    static AP_ADSB adsb;
    static bool initialized;
    if (!initialized) {
        EXPECT_TRUE(AP_Param::set_object_value(&adsb, AP_ADSB::var_info, "TYPE", float(AP_ADSB::Type::MAVLink)));
        EXPECT_TRUE(adsb.healthy());
        EXPECT_TRUE(adsb.enabled());
        initialized = true;
    }
    return adsb;
}

static AP_DroneCAN &get_dronecan()
{
    static AP_DroneCAN dronecan(0);
    return dronecan;
}

} // namespace

class AP_DroneCAN_Test
{
public:
    static void handle_traffic(const ardupilot_equipment_trafficmonitor_TrafficReport &msg)
    {
        CanardRxTransfer transfer{};
        poison_stack();
        get_dronecan().handle_traffic_report(transfer, msg);
    }
};

namespace
{

TEST(DroneCAN_ADSBTraffic, ZeroInitializesFlagsAndHandlesAltUnknown)
{
    AP_ADSB &adsb = get_adsb();

    ardupilot_equipment_trafficmonitor_TrafficReport msg{};
    msg.icao_address = 0x112233U;
    msg.tslc = 0;
    msg.latitude_deg_1e7 = 374220000;
    msg.longitude_deg_1e7 = -1220840000;
    msg.alt_m = 1234.5f;
    msg.alt_type = ARDUPILOT_EQUIPMENT_TRAFFICMONITOR_TRAFFICREPORT_ALT_TYPE_ALT_UNKNOWN;
    msg.lat_lon_valid = true;

    AP_DroneCAN_Test::handle_traffic(msg);

    AP_ADSB::adsb_vehicle_t out{};
    ASSERT_TRUE(adsb.get_vehicle_by_ICAO(0x112233U, out));
    EXPECT_EQ(out.info.flags, uint16_t(ADSB_FLAGS_VALID_COORDS));
    EXPECT_EQ(out.info.altitude_type, uint8_t(ADSB_ALTITUDE_TYPE_PRESSURE_QNH));
    EXPECT_EQ(out.info.altitude, 0);
    EXPECT_EQ(out.info.lat, 374220000);
    EXPECT_EQ(out.info.lon, -1220840000);
}

TEST(DroneCAN_ADSBTraffic, MapsPressureAndWgs84AltitudeTypesAndFlags)
{
    AP_ADSB &adsb = get_adsb();

    ardupilot_equipment_trafficmonitor_TrafficReport pressure_msg{};
    pressure_msg.icao_address = 0x223344U;
    pressure_msg.tslc = 0;
    pressure_msg.latitude_deg_1e7 = 374220000;
    pressure_msg.longitude_deg_1e7 = -1220840000;
    pressure_msg.alt_m = 250.0f;
    pressure_msg.heading = radians(90.0f);
    pressure_msg.alt_type = ARDUPILOT_EQUIPMENT_TRAFFICMONITOR_TRAFFICREPORT_ALT_TYPE_PRESSURE_AMSL;
    pressure_msg.lat_lon_valid = true;
    pressure_msg.heading_valid = true;
    pressure_msg.baro_valid = true;
    memcpy(pressure_msg.callsign, "TEST1234", 9);

    AP_DroneCAN_Test::handle_traffic(pressure_msg);

    AP_ADSB::adsb_vehicle_t out{};
    ASSERT_TRUE(adsb.get_vehicle_by_ICAO(0x223344U, out));
    const uint16_t expected_pressure_flags =
        ADSB_FLAGS_VALID_COORDS |
        ADSB_FLAGS_VALID_ALTITUDE |
        ADSB_FLAGS_VALID_HEADING |
        ADSB_FLAGS_BARO_VALID;
    EXPECT_EQ(out.info.flags, expected_pressure_flags);
    EXPECT_EQ(out.info.altitude_type, uint8_t(ADSB_ALTITUDE_TYPE_PRESSURE_QNH));
    EXPECT_EQ(out.info.altitude, 250000);
    EXPECT_STREQ(out.info.callsign, "TEST1234");

    ardupilot_equipment_trafficmonitor_TrafficReport wgs84_msg{};
    wgs84_msg.icao_address = 0x334455U;
    wgs84_msg.tslc = 0;
    wgs84_msg.latitude_deg_1e7 = 374230000;
    wgs84_msg.longitude_deg_1e7 = -1220850000;
    wgs84_msg.alt_m = 400.0f;
    wgs84_msg.velocity[0] = 10.0f;
    wgs84_msg.velocity[1] = 0.0f;
    wgs84_msg.velocity[2] = -2.0f;
    wgs84_msg.squawk = 1200;
    wgs84_msg.alt_type = ARDUPILOT_EQUIPMENT_TRAFFICMONITOR_TRAFFICREPORT_ALT_TYPE_WGS84;
    wgs84_msg.lat_lon_valid = true;
    wgs84_msg.velocity_valid = true;
    wgs84_msg.vertical_velocity_valid = true;
    wgs84_msg.callsign_valid = true;
    wgs84_msg.ident_valid = true;
    wgs84_msg.simulated_report = true;

    AP_DroneCAN_Test::handle_traffic(wgs84_msg);

    ASSERT_TRUE(adsb.get_vehicle_by_ICAO(0x334455U, out));
    const uint16_t expected_wgs84_flags =
        ADSB_FLAGS_VALID_COORDS |
        ADSB_FLAGS_VALID_ALTITUDE |
        ADSB_FLAGS_VALID_VELOCITY |
        ADSB_FLAGS_VERTICAL_VELOCITY_VALID |
        ADSB_FLAGS_VALID_CALLSIGN |
        ADSB_FLAGS_VALID_SQUAWK |
        ADSB_FLAGS_SIMULATED;
    EXPECT_EQ(out.info.flags, expected_wgs84_flags);
    EXPECT_EQ(out.info.altitude_type, uint8_t(ADSB_ALTITUDE_TYPE_GEOMETRIC));
    EXPECT_EQ(out.info.altitude, 400000);
    EXPECT_EQ(out.info.hor_velocity, 1000U);
    EXPECT_EQ(out.info.ver_velocity, 200);
    EXPECT_EQ(out.info.squawk, 1200U);
}

TEST(DroneCAN_ADSBTraffic, RejectsReportWithoutValidPositionOrAltitude)
{
    AP_ADSB &adsb = get_adsb();

    ardupilot_equipment_trafficmonitor_TrafficReport invalid_msg{};
    invalid_msg.icao_address = 0x445566U;
    invalid_msg.tslc = 0;
    invalid_msg.latitude_deg_1e7 = 374220000;
    invalid_msg.longitude_deg_1e7 = -1220840000;
    invalid_msg.alt_type = ARDUPILOT_EQUIPMENT_TRAFFICMONITOR_TRAFFICREPORT_ALT_TYPE_ALT_UNKNOWN;
    invalid_msg.lat_lon_valid = false;

    AP_DroneCAN_Test::handle_traffic(invalid_msg);

    AP_ADSB::adsb_vehicle_t out{};
    EXPECT_FALSE(adsb.get_vehicle_by_ICAO(0x445566U, out));
}

} // namespace
#endif // HAL_ADSB_ENABLED
#endif // HAL_ENABLE_DRONECAN_DRIVERS

AP_GTEST_MAIN()
