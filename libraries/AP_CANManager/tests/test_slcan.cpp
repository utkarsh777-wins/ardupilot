#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_CANManager/AP_SLCANIface.h>
#include <AP_SerialManager/AP_SerialManager.h>

#include <memory>
#include <string>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if AP_CAN_SLCAN_ENABLED && AP_SERIALMANAGER_REGISTER_ENABLED

namespace {

class MockSLCANPort : public AP_SerialManager::RegisteredPort {
public:
    bool is_initialized() override { return true; }
    bool tx_pending() override { return false; }
    uint32_t txspace() override { return 1024; }

    void reset()
    {
        rx.clear();
        rx_pos = 0;
        tx.clear();
    }

    void feed(const std::string &data)
    {
        rx.append(data);
    }

    std::string rx;
    size_t rx_pos;
    std::string tx;

protected:
    uint32_t _available() override { return uint32_t(rx.size() - rx_pos); }
    void _begin(uint32_t baud, uint16_t rxSpace, uint16_t txSpace) override {}
    void _end() override {}
    void _flush() override {}
    ssize_t _read(uint8_t *buf, uint16_t count) override
    {
        uint16_t n = 0;
        while (n < count && rx_pos < rx.size()) {
            buf[n++] = uint8_t(rx[rx_pos++]);
        }
        return n;
    }
    bool _discard_input() override
    {
        rx.clear();
        rx_pos = 0;
        return true;
    }
    size_t _write(const uint8_t *buffer, size_t size) override
    {
        tx.append(reinterpret_cast<const char *>(buffer), size);
        return size;
    }
};

class MockPassthroughCANIface : public AP_HAL::CANIface {
public:
    bool init(const uint32_t bitrate) override { return true; }
    bool is_initialized() const override { return true; }

    int16_t send(const AP_HAL::CANFrame &frame, uint64_t tx_deadline, CanIOFlags flags) override
    {
        return 1;
    }

    int16_t receive(AP_HAL::CANFrame &out_frame, uint64_t &out_ts_monotonic, CanIOFlags &out_flags) override
    {
        if (!has_rx_frame) {
            return 0;
        }
        out_frame = next_rx_frame;
        out_ts_monotonic = 1234000ULL;
        out_flags = 0;
        has_rx_frame = false;
        return 1;
    }

    bool has_rx_frame;
    AP_HAL::CANFrame next_rx_frame;

protected:
    int8_t get_iface_num() const override { return 0; }
    bool add_to_rx_queue(const CanRxItem &rx_item) override { return true; }
};

static AP_SerialManager serial_manager;
static MockSLCANPort mock_port;
static bool port_registered;

static void ensure_slcan_port_registered()
{
    if (!port_registered) {
        mock_port.state.idx = 10;
        mock_port.state.protocol.set(AP_SerialManager::SerialProtocol_SLCAN);
        serial_manager.register_port(&mock_port);
        port_registered = true;
    }
    mock_port.reset();
}

TEST(SLCAN, StandardRTRFrameParsing)
{
    ensure_slcan_port_registered();
    std::unique_ptr<SLCAN::CANIface> slcan(NEW_NOTHROW SLCAN::CANIface());
    ASSERT_NE(slcan, nullptr);

    AP_HAL::CANFrame frame{};
    uint64_t rx_time = 0;
    AP_HAL::CANIface::CanIOFlags flags = 0;

    // Valid standard RTR with DLC 0
    mock_port.feed("r1230\r");
    EXPECT_EQ(slcan->receive(frame, rx_time, flags), 1);
    EXPECT_EQ(mock_port.tx, "z\r");
    EXPECT_EQ(frame.id, 0x123U | AP_HAL::CANFrame::FlagRTR);
    EXPECT_EQ(frame.dlc, 0U);
    EXPECT_FALSE(frame.isExtended());
    EXPECT_TRUE(frame.isRemoteTransmissionRequest());

    // Valid standard RTR with max classic DLC 8
    mock_port.reset();
    mock_port.feed("r7FF8\r");
    EXPECT_EQ(slcan->receive(frame, rx_time, flags), 1);
    EXPECT_EQ(mock_port.tx, "z\r");
    EXPECT_EQ(frame.id, 0x7FFU | AP_HAL::CANFrame::FlagRTR);
    EXPECT_EQ(frame.dlc, 8U);

    // Invalid DLC 9 and invalid hex ID must be rejected
    mock_port.reset();
    mock_port.feed("r1239\r");
    EXPECT_EQ(slcan->receive(frame, rx_time, flags), 0);
    EXPECT_EQ(mock_port.tx, "\a");

    mock_port.reset();
    mock_port.feed("r12G4\r");
    EXPECT_EQ(slcan->receive(frame, rx_time, flags), 0);
    EXPECT_EQ(mock_port.tx, "\a");
}

TEST(SLCAN, StandardAndExtendedFrames)
{
    ensure_slcan_port_registered();
    std::unique_ptr<SLCAN::CANIface> slcan(NEW_NOTHROW SLCAN::CANIface());
    ASSERT_NE(slcan, nullptr);

    AP_HAL::CANFrame frame{};
    uint64_t rx_time = 0;
    AP_HAL::CANIface::CanIOFlags flags = 0;

    // Classic standard data frame
    mock_port.feed("t1232ABCD\r");
    EXPECT_EQ(slcan->receive(frame, rx_time, flags), 1);
    EXPECT_EQ(mock_port.tx, "z\r");
    EXPECT_EQ(frame.id, 0x123U);
    EXPECT_EQ(frame.dlc, 2U);
    EXPECT_FALSE(frame.isCanFDFrame());
    EXPECT_EQ(frame.data[0], 0xABU);
    EXPECT_EQ(frame.data[1], 0xCDU);

    // Classic extended data frame
    mock_port.reset();
    mock_port.feed("T123456784DEADBEEF\r");
    EXPECT_EQ(slcan->receive(frame, rx_time, flags), 1);
    EXPECT_EQ(mock_port.tx, "Z\r");
    EXPECT_EQ(frame.id, 0x12345678U | AP_HAL::CANFrame::FlagEFF);
    EXPECT_EQ(frame.dlc, 4U);
    EXPECT_FALSE(frame.isCanFDFrame());
    EXPECT_EQ(frame.data[0], 0xDEU);
    EXPECT_EQ(frame.data[1], 0xADU);
    EXPECT_EQ(frame.data[2], 0xBEU);
    EXPECT_EQ(frame.data[3], 0xEFU);

    // Classic extended frame with DLC > 8 must be rejected
    mock_port.reset();
    mock_port.feed("T12345678900112233445566778899AABB\r");
    EXPECT_EQ(slcan->receive(frame, rx_time, flags), 0);
    EXPECT_EQ(mock_port.tx, "\a");

    // Extended RTR frame
    mock_port.reset();
    mock_port.feed("R123456785\r");
    EXPECT_EQ(slcan->receive(frame, rx_time, flags), 1);
    EXPECT_EQ(mock_port.tx, "Z\r");
    EXPECT_EQ(frame.id, 0x12345678U | AP_HAL::CANFrame::FlagEFF | AP_HAL::CANFrame::FlagRTR);
    EXPECT_EQ(frame.dlc, 5U);
}

TEST(SLCAN, CANFDExtendedFrameHandling)
{
    ensure_slcan_port_registered();
    std::unique_ptr<SLCAN::CANIface> slcan(NEW_NOTHROW SLCAN::CANIface());
    ASSERT_NE(slcan, nullptr);

    std::string fd_cmd = "D12345678F";
    static const char hex_digits[] = "0123456789ABCDEF";
    for (uint8_t i = 0; i < 64; i++) {
        fd_cmd.push_back(hex_digits[i >> 4]);
        fd_cmd.push_back(hex_digits[i & 0x0F]);
    }
    fd_cmd.push_back('\r');

    AP_HAL::CANFrame frame{};
    uint64_t rx_time = 0;
    AP_HAL::CANIface::CanIOFlags flags = 0;

    mock_port.feed(fd_cmd);
#if HAL_CANFD_SUPPORTED
    EXPECT_EQ(slcan->receive(frame, rx_time, flags), 1);
    EXPECT_EQ(mock_port.tx, "Z\r");
    EXPECT_TRUE(frame.isCanFDFrame());
    EXPECT_EQ(frame.id, 0x12345678U | AP_HAL::CANFrame::FlagEFF);
    EXPECT_EQ(frame.dlc, 15U);
    for (uint8_t i = 0; i < 64; i++) {
        EXPECT_EQ(frame.data[i], i);
    }
#else
    // On non-CANFD builds, CAN-FD commands must be rejected cleanly without overflowing f.data[8].
    EXPECT_EQ(slcan->receive(frame, rx_time, flags), 0);
    EXPECT_EQ(mock_port.tx, "\a");
#endif
}

TEST(SLCAN, ReportFrameEncodingAndClamping)
{
    ensure_slcan_port_registered();
    std::unique_ptr<SLCAN::CANIface> slcan(NEW_NOTHROW SLCAN::CANIface());
    ASSERT_NE(slcan, nullptr);

    const uint8_t payload[2] = {0xAB, 0xCD};
    AP_HAL::CANFrame std_frame(0x123U, payload, sizeof(payload), false);
    slcan->send(std_frame, 1000, 0);
    // 't' + 3 hex ID + 1 DLC + 4 hex payload + 4 hex timestamp + '\r' = 14 bytes
    ASSERT_EQ(mock_port.tx.size(), 14U);
    EXPECT_EQ(mock_port.tx.substr(0, 9), "t1232ABCD");
    EXPECT_EQ(mock_port.tx.back(), '\r');

    // Passthrough receive with malformed oversized DLC must clamp safely to MaxDataLen.
    mock_port.reset();
    std::unique_ptr<MockPassthroughCANIface> passthrough(NEW_NOTHROW MockPassthroughCANIface());
    ASSERT_NE(passthrough, nullptr);
    passthrough->has_rx_frame = true;
    passthrough->next_rx_frame.id = 0x12345678U | AP_HAL::CANFrame::FlagEFF;
    passthrough->next_rx_frame.dlc = 255;
    passthrough->next_rx_frame.canfd = false;
    for (uint8_t i = 0; i < AP_HAL::CANFrame::MaxDataLen; i++) {
        passthrough->next_rx_frame.data[i] = i;
    }
    slcan->set_can_iface(passthrough.get());

    AP_HAL::CANFrame out_frame{};
    uint64_t rx_time = 0;
    AP_HAL::CANIface::CanIOFlags flags = 0;
    EXPECT_EQ(slcan->receive(out_frame, rx_time, flags), 1);

    // 'T' + 8 hex ID + 1 DLC + 2*MaxDataLen hex payload + 4 hex timestamp + '\r'
    const size_t expected_len = 1 + 8 + 1 + (2U * AP_HAL::CANFrame::MaxDataLen) + 4 + 1;
    ASSERT_EQ(mock_port.tx.size(), expected_len);
    EXPECT_EQ(mock_port.tx.substr(0, 10), "T12345678F");
    EXPECT_EQ(mock_port.tx.back(), '\r');
}

} // namespace

#endif // AP_CAN_SLCAN_ENABLED && AP_SERIALMANAGER_REGISTER_ENABLED

AP_GTEST_MAIN()
