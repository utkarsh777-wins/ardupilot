#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/CANIface.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

TEST(CANFrame, DlcConversion)
{
    for (uint8_t i = 0; i <= 8; i++) {
        EXPECT_EQ(AP_HAL::CANFrame::dlcToDataLength(i), i);
        EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(i), i);
    }

    EXPECT_EQ(AP_HAL::CANFrame::dlcToDataLength(9), 12U);
    EXPECT_EQ(AP_HAL::CANFrame::dlcToDataLength(10), 16U);
    EXPECT_EQ(AP_HAL::CANFrame::dlcToDataLength(11), 20U);
    EXPECT_EQ(AP_HAL::CANFrame::dlcToDataLength(12), 24U);
    EXPECT_EQ(AP_HAL::CANFrame::dlcToDataLength(13), 32U);
    EXPECT_EQ(AP_HAL::CANFrame::dlcToDataLength(14), 48U);
    EXPECT_EQ(AP_HAL::CANFrame::dlcToDataLength(15), 64U);
    // out-of-range DLC saturates to 64
    EXPECT_EQ(AP_HAL::CANFrame::dlcToDataLength(16), 64U);
    EXPECT_EQ(AP_HAL::CANFrame::dlcToDataLength(255), 64U);

    // intermediate CAN-FD lengths round up to next valid DLC
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(9), 9U);
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(12), 9U);
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(13), 10U);
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(16), 10U);
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(17), 11U);
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(20), 11U);
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(21), 12U);
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(24), 12U);
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(25), 13U);
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(32), 13U);
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(33), 14U);
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(48), 14U);
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(49), 15U);
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(64), 15U);
    // out-of-range data length saturates to DLC 15
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(65), 15U);
    EXPECT_EQ(AP_HAL::CANFrame::dataLengthToDlc(255), 15U);
}

TEST(CANFrame, ConstructorAndEquality)
{
    // default constructor zeroes all fields
    AP_HAL::CANFrame empty;
    EXPECT_EQ(empty.id, 0U);
    EXPECT_EQ(empty.dlc, 0U);
    EXPECT_FALSE(empty.isCanFDFrame());
    for (uint8_t i = 0; i < AP_HAL::CANFrame::MaxDataLen; i++) {
        EXPECT_EQ(empty.data[i], 0U);
    }

    // nullptr data, zero length, and exceeding NonFDCANMaxDataLen yield dlc=0
    const uint8_t payload[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    AP_HAL::CANFrame null_data(0x123, nullptr, 4, false);
    EXPECT_EQ(null_data.dlc, 0U);

    AP_HAL::CANFrame zero_len(0x123, payload, 0, false);
    EXPECT_EQ(zero_len.dlc, 0U);

    AP_HAL::CANFrame over_classic(0x123, payload, 9, false);
    EXPECT_EQ(over_classic.dlc, 0U);

    // valid classic frame zero-pads trailing bytes
    AP_HAL::CANFrame a(0x123, payload, 4, false);
    AP_HAL::CANFrame b(0x123, payload, 4, false);
    EXPECT_EQ(a.dlc, 4U);
    EXPECT_EQ(a, b);
    EXPECT_FALSE(a != b);
    for (uint8_t i = 4; i < AP_HAL::CANFrame::MaxDataLen; i++) {
        EXPECT_EQ(a.data[i], 0U);
    }

    // differing data byte makes frames unequal
    b.data[3] = 0xFF;
    EXPECT_NE(a, b);

    // differing canfd flag makes frames unequal even with identical ID/DLC/data
    AP_HAL::CANFrame c(0x123, payload, 4, true);
    EXPECT_NE(a, c);

#if HAL_CANFD_SUPPORTED
    uint8_t fd_payload1[64];
    uint8_t fd_payload2[64];
    for (uint8_t i = 0; i < 64; i++) {
        fd_payload1[i] = i;
        fd_payload2[i] = i;
    }
    AP_HAL::CANFrame fd1(0x12345678U | AP_HAL::CANFrame::FlagEFF, fd_payload1, 64, true);
    AP_HAL::CANFrame fd2(0x12345678U | AP_HAL::CANFrame::FlagEFF, fd_payload2, 64, true);
    EXPECT_EQ(fd1.dlc, 15U);
    EXPECT_EQ(fd1, fd2);

    // regression test: differences beyond byte 15 (DLC value) must be detected
    fd2.data[20] ^= 0xFF;
    EXPECT_NE(fd1, fd2);
    fd2.data[20] ^= 0xFF;
    EXPECT_EQ(fd1, fd2);

    fd2.data[63] ^= 0x01;
    EXPECT_NE(fd1, fd2);

    // length > MaxDataLen (64) rejected cleanly
    AP_HAL::CANFrame over_fd(0x123, fd_payload1, 65, true);
    EXPECT_EQ(over_fd.dlc, 0U);
#endif

    // operator== must clamp cmp_len to MaxDataLen even for malformed/oversized DLC
    AP_HAL::CANFrame max_dlc_a;
    AP_HAL::CANFrame max_dlc_b;
    max_dlc_a.id = 0x321U;
    max_dlc_b.id = 0x321U;
    max_dlc_a.dlc = 15;
    max_dlc_b.dlc = 15;
    for (uint8_t i = 0; i < AP_HAL::CANFrame::MaxDataLen; i++) {
        max_dlc_a.data[i] = i;
        max_dlc_b.data[i] = i;
    }
    EXPECT_EQ(max_dlc_a, max_dlc_b);
    max_dlc_b.data[AP_HAL::CANFrame::MaxDataLen - 1] ^= 0x55;
    EXPECT_NE(max_dlc_a, max_dlc_b);
    max_dlc_b.data[AP_HAL::CANFrame::MaxDataLen - 1] ^= 0x55;
    max_dlc_a.dlc = 255;
    max_dlc_b.dlc = 255;
    EXPECT_EQ(max_dlc_a, max_dlc_b);
}

TEST(CANFrame, FlagsAndSignedId)
{
    AP_HAL::CANFrame std_frame;
    std_frame.id = 0x7FFU;
    EXPECT_FALSE(std_frame.isExtended());
    EXPECT_FALSE(std_frame.isRemoteTransmissionRequest());
    EXPECT_FALSE(std_frame.isErrorFrame());
    EXPECT_EQ(std_frame.id_signed(), 0x7FF);

    AP_HAL::CANFrame ext_frame;
    ext_frame.id = AP_HAL::CANFrame::FlagEFF | AP_HAL::CANFrame::FlagRTR | 0x1ABCDEF0U;
    EXPECT_TRUE(ext_frame.isExtended());
    EXPECT_TRUE(ext_frame.isRemoteTransmissionRequest());
    EXPECT_FALSE(ext_frame.isErrorFrame());
    EXPECT_EQ(ext_frame.id_signed(), 0x1ABCDEF0);

    AP_HAL::CANFrame err_frame;
    err_frame.id = AP_HAL::CANFrame::FlagERR | 0x123U;
    EXPECT_TRUE(err_frame.isErrorFrame());
    EXPECT_FALSE(err_frame.isExtended());
    EXPECT_EQ(err_frame.id_signed(), 0x123);
}

TEST(CANFrame, PriorityArbitration)
{
    AP_HAL::CANFrame std_low;
    std_low.id = 0x100U;
    AP_HAL::CANFrame std_high;
    std_high.id = 0x200U;

    // lower numeric ID wins arbitration (higher priority)
    EXPECT_TRUE(std_low.priorityHigherThan(std_high));
    EXPECT_FALSE(std_high.priorityHigherThan(std_low));
    EXPECT_TRUE(std_high.priorityLowerThan(std_low));
    EXPECT_FALSE(std_low.priorityHigherThan(std_low));

    // STD vs EXT: identical top 11 bits -> STD beats EXT
    AP_HAL::CANFrame ext_same_top11;
    ext_same_top11.id = AP_HAL::CANFrame::FlagEFF | (0x100U << 18);
    EXPECT_TRUE(std_low.priorityHigherThan(ext_same_top11));
    EXPECT_FALSE(ext_same_top11.priorityHigherThan(std_low));

    // STD vs EXT: different top 11 bits -> smaller top 11 bits wins
    AP_HAL::CANFrame ext_smaller_top11;
    ext_smaller_top11.id = AP_HAL::CANFrame::FlagEFF | (0x0FFU << 18) | 0x3FFFFU;
    EXPECT_TRUE(ext_smaller_top11.priorityHigherThan(std_low));
    EXPECT_FALSE(std_low.priorityHigherThan(ext_smaller_top11));

    // Data frame beats RTR frame when IDs and frame types are equal
    AP_HAL::CANFrame std_rtr;
    std_rtr.id = 0x100U | AP_HAL::CANFrame::FlagRTR;
    EXPECT_TRUE(std_low.priorityHigherThan(std_rtr));
    EXPECT_FALSE(std_rtr.priorityHigherThan(std_low));

    // CanTxItem ordering: higher priority sorts greater (for max-heap/priority queue),
    // and equal priority breaks ties by lower index (FIFO)
    AP_HAL::CANIface::CanTxItem item1;
    item1.frame = std_low;
    item1.index = 1;
    AP_HAL::CANIface::CanTxItem item2;
    item2.frame = std_high;
    item2.index = 2;
    EXPECT_TRUE(item2 < item1);
    EXPECT_FALSE(item1 < item2);

    AP_HAL::CANIface::CanTxItem item1_later;
    item1_later.frame = std_low;
    item1_later.index = 5;
    EXPECT_TRUE(item1_later < item1);
    EXPECT_FALSE(item1 < item1_later);
}

namespace {

class MockCANIface : public AP_HAL::CANIface
{
public:
    bool init(const uint32_t bitrate) override { return true; }
    bool is_initialized() const override { return true; }

    void on_frame(uint8_t iface_num, const AP_HAL::CANFrame &frame, CanIOFlags flags)
    {
        cb_calls++;
        last_iface_num = iface_num;
        last_flags = flags;
    }

    uint32_t cb_calls = 0;
    uint32_t rx_queued = 0;
    uint8_t last_iface_num = 0xFF;
    CanIOFlags last_flags = 0;

protected:
    int8_t get_iface_num() const override { return 2; }
    bool add_to_rx_queue(const CanRxItem &rx_item) override
    {
        rx_queued++;
        return true;
    }
};

} // namespace

TEST(CANIface, CallbackRegistrationAndForwarding)
{
    // static so HAL_Semaphore and CANIface members start zeroed (like real drivers)
    static MockCANIface iface;
    iface.cb_calls = 0;
    iface.rx_queued = 0;
    iface.last_iface_num = 0xFF;
    iface.last_flags = 0;
    auto cb = FUNCTOR_BIND(&iface, &MockCANIface::on_frame, void, uint8_t, const AP_HAL::CANFrame &, AP_HAL::CANIface::CanIOFlags);

    uint8_t id1 = 0, id2 = 0, id3 = 0, id4 = 0;
    EXPECT_TRUE(iface.register_frame_callback(cb, id1));
    EXPECT_TRUE(iface.register_frame_callback(cb, id2));
    EXPECT_TRUE(iface.register_frame_callback(cb, id3));
    EXPECT_NE(id1, 0U);
    EXPECT_NE(id2, 0U);
    EXPECT_NE(id3, 0U);
    // fourth callback must be rejected when all 3 slots are full
    EXPECT_FALSE(iface.register_frame_callback(cb, id4));

    // invalid callback IDs (0 underflows to 255, and > 3) must be ignored safely
    iface.unregister_frame_callback(0);
    iface.unregister_frame_callback(4);
    EXPECT_FALSE(iface.register_frame_callback(cb, id4));

    // unregistering one slot allows re-registration
    iface.unregister_frame_callback(id2);
    EXPECT_TRUE(iface.register_frame_callback(cb, id4));
    EXPECT_EQ(id4, id2);

    // keep two callbacks registered to verify multi-callback forwarding behavior
    iface.unregister_frame_callback(id3);

    AP_HAL::CANFrame frame;
    frame.id = 0x123U;
    uint64_t ts = 0;
    AP_HAL::CANIface::CanIOFlags flags = 0;
    EXPECT_EQ(iface.receive(frame, ts, flags), 1);
    EXPECT_EQ(iface.cb_calls, 2U);
    EXPECT_EQ(iface.last_iface_num, 2U);
    EXPECT_TRUE((iface.last_flags & AP_HAL::CANIface::IsForwardedFrame) != 0);

    // already-forwarded frames must not be forwarded back
    flags = AP_HAL::CANIface::IsForwardedFrame;
    EXPECT_EQ(iface.receive(frame, ts, flags), 1);
    EXPECT_EQ(iface.cb_calls, 2U);

    // send() with IsForwardedFrame queues into RX exactly once across multiple callbacks
    EXPECT_EQ(iface.send(frame, 1000, AP_HAL::CANIface::IsForwardedFrame), 1);
    EXPECT_EQ(iface.cb_calls, 2U);
    EXPECT_EQ(iface.rx_queued, 1U);

    // send() without IsForwardedFrame invokes all registered callbacks
    EXPECT_EQ(iface.send(frame, 1000, 0), 1);
    EXPECT_EQ(iface.cb_calls, 4U);

    // with no callbacks registered, send() neither invokes callbacks nor queues RX
    iface.unregister_frame_callback(id1);
    iface.unregister_frame_callback(id4);
    EXPECT_EQ(iface.send(frame, 1000, AP_HAL::CANIface::IsForwardedFrame), 1);
    EXPECT_EQ(iface.send(frame, 1000, 0), 1);
    EXPECT_EQ(iface.cb_calls, 4U);
    EXPECT_EQ(iface.rx_queued, 1U);
}

AP_GTEST_MAIN()
