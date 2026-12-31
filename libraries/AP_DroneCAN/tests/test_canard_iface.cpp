#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if HAL_ENABLE_DRONECAN_DRIVERS
#include <AP_DroneCAN/AP_Canard_iface.h>
#include <memory>

namespace {

class MockCANIface : public AP_HAL::CANIface {
public:
    bool init(const uint32_t bitrate) override { return true; }
    bool is_initialized() const override { return true; }

    bool set_event_handle(AP_HAL::BinarySemaphore *sem_handle) override
    {
        set_event_handle_calls++;
        if (fail_set_event_handle) {
            return false;
        }
        last_sem_handle = sem_handle;
        return true;
    }

    int16_t send(const AP_HAL::CANFrame &frame, uint64_t tx_deadline, CanIOFlags flags) override
    {
        send_calls++;
        last_sent_frame = frame;
        return 1;
    }

    int16_t receive(AP_HAL::CANFrame &out_frame, uint64_t &out_ts_monotonic, CanIOFlags &out_flags) override
    {
        return 0;
    }

    bool fail_set_event_handle = false;
    uint32_t set_event_handle_calls = 0;
    AP_HAL::BinarySemaphore *last_sem_handle = nullptr;
    uint32_t send_calls = 0;
    AP_HAL::CANFrame last_sent_frame{};

protected:
    int8_t get_iface_num() const override { return 0; }
    bool add_to_rx_queue(const CanRxItem &rx_item) override { return true; }
};

TEST(CanardInterface, AddInterfaceNullRejected)
{
    std::unique_ptr<CanardInterface> canard(NEW_NOTHROW CanardInterface(0));
    ASSERT_NE(canard, nullptr);

    EXPECT_FALSE(canard->add_interface(nullptr));

    std::unique_ptr<MockCANIface> iface(NEW_NOTHROW MockCANIface());
    ASSERT_NE(iface, nullptr);
    EXPECT_TRUE(canard->add_interface(iface.get()));
    EXPECT_EQ(iface->set_event_handle_calls, 1U);
    EXPECT_NE(iface->last_sem_handle, nullptr);
}

TEST(CanardInterface, AddInterfaceEventHandleFailureDoesNotPoisonSlot)
{
    std::unique_ptr<CanardInterface> canard(NEW_NOTHROW CanardInterface(0));
    ASSERT_NE(canard, nullptr);

    std::unique_ptr<MockCANIface> failing_iface(NEW_NOTHROW MockCANIface());
    std::unique_ptr<MockCANIface> good_iface(NEW_NOTHROW MockCANIface());
    ASSERT_NE(failing_iface, nullptr);
    ASSERT_NE(good_iface, nullptr);

    failing_iface->fail_set_event_handle = true;
    EXPECT_FALSE(canard->add_interface(failing_iface.get()));
    EXPECT_EQ(failing_iface->set_event_handle_calls, 1U);

    // A subsequent valid interface must still succeed in the same slot.
    EXPECT_TRUE(canard->add_interface(good_iface.get()));
    EXPECT_EQ(good_iface->set_event_handle_calls, 1U);

    // Confirm frames go only to the interface that succeeded, not the failed one.
    const uint8_t payload[2] = {0x12, 0x34};
    AP_HAL::CANFrame frame(0x123U, payload, sizeof(payload));
    EXPECT_TRUE(canard->write_aux_frame(frame, 1000));
    EXPECT_EQ(failing_iface->send_calls, 0U);
    EXPECT_EQ(good_iface->send_calls, 1U);
}

TEST(CanardInterface, AddInterfaceEnforcesMaxIfacesLimit)
{
    std::unique_ptr<CanardInterface> canard(NEW_NOTHROW CanardInterface(0));
    ASSERT_NE(canard, nullptr);

    std::unique_ptr<MockCANIface> ifaces[HAL_NUM_CAN_IFACES + 1];
    for (uint8_t i = 0; i <= HAL_NUM_CAN_IFACES; i++) {
        ifaces[i].reset(NEW_NOTHROW MockCANIface());
        ASSERT_NE(ifaces[i], nullptr);
    }

    for (uint8_t i = 0; i < HAL_NUM_CAN_IFACES; i++) {
        EXPECT_TRUE(canard->add_interface(ifaces[i].get()));
        EXPECT_EQ(ifaces[i]->set_event_handle_calls, 1U);
    }

    // Adding one past HAL_NUM_CAN_IFACES must fail cleanly without touching the extra interface.
    EXPECT_FALSE(canard->add_interface(ifaces[HAL_NUM_CAN_IFACES].get()));
    EXPECT_EQ(ifaces[HAL_NUM_CAN_IFACES]->set_event_handle_calls, 0U);

    // All valid registered interfaces must remain intact and receive aux frames.
    const uint8_t payload[1] = {0xAB};
    AP_HAL::CANFrame frame(0x321U, payload, sizeof(payload));
    EXPECT_TRUE(canard->write_aux_frame(frame, 1000));
    for (uint8_t i = 0; i < HAL_NUM_CAN_IFACES; i++) {
        EXPECT_EQ(ifaces[i]->send_calls, 1U);
    }
    EXPECT_EQ(ifaces[HAL_NUM_CAN_IFACES]->send_calls, 0U);
}

} // namespace
#endif // HAL_ENABLE_DRONECAN_DRIVERS

AP_GTEST_MAIN()
