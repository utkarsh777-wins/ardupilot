#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if HAL_ENABLE_DRONECAN_DRIVERS
#include <AP_DroneCAN/AP_DroneCAN.h>
#include <AP_Logger/AP_Logger.h>
#include <memory>

#if HAL_LOGGING_ENABLED
static AP_Logger logger;
#endif

namespace
{

class MemoryStorage : public AP_HAL::Storage
{
public:
    void init() override {}
    void read_block(void *dst, uint16_t src, size_t size) override
    {
        ASSERT_LE(size_t(src) + size, sizeof(bytes));
        memcpy(dst, &bytes[src], size);
    }
    void write_block(uint16_t dst, const void *src, size_t size) override
    {
        ASSERT_LE(size_t(dst) + size, sizeof(bytes));
        memcpy(&bytes[dst], src, size);
    }

private:
    uint8_t bytes[HAL_STORAGE_SIZE];
};

class AllocationInterface : public CanardInterface
{
public:
    AllocationInterface() : CanardInterface(1) {}

    bool broadcast(const Canard::Transfer &transfer) override
    {
        CanardRxTransfer rx{};
        rx.payload_head = static_cast<const uint8_t *>(transfer.payload);
        rx.payload_len = transfer.payload_len;
#if CANARD_ENABLE_TAO_OPTION
        rx.tao = true;
#endif
        replies++;
        return !uavcan_protocol_dynamic_node_id_Allocation_decode(&rx, &reply);
    }

    unsigned replies = 0;
    uavcan_protocol_dynamic_node_id_Allocation reply{};
};

static void check_shared_prefix(bool overlapping_followup)
{
    // Keep the allocation database in memory, not in a local storage file.
    static MemoryStorage storage;
    AP_HAL::get_HAL_mutable().storage = &storage;
    static AP_DroneCAN dronecan(0);
    static AllocationInterface iface;
    static AP_DroneCAN_DNA_Server server(dronecan, iface, 1);
    uint8_t server_uid[16] = {1};
    ASSERT_TRUE(server.init(server_uid, sizeof(server_uid), 10));

    // Use separate UID pairs for the two tests sharing the allocation database.
    const uint8_t prefix = overlapping_followup ? 1 : 0;
    const uint8_t uid_a[16] = {prefix, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    const uint8_t uid_b[16] = {prefix, 1, 2, 3, 4, 5, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25};
    const auto request = [&](const uint8_t *uid, uint8_t offset, uint8_t len) {
        CanardRxTransfer transfer{};
        uavcan_protocol_dynamic_node_id_Allocation msg{};
        msg.first_part_of_unique_id = offset == 0;
        msg.unique_id.len = len;
        memcpy(msg.unique_id.data, &uid[offset], len);
        server.handle_allocation(transfer, msg);
    };

    request(uid_a, 0, 6);
    request(uid_b, 0, 6);
    request(uid_a, 6, 6);
    ASSERT_EQ(iface.reply.unique_id.len, 12);
    ASSERT_EQ(memcmp(iface.reply.unique_id.data, uid_a, 12), 0);
    const unsigned replies = iface.replies;

    if (overlapping_followup) {
        // Both nodes matched the six-byte acknowledgement and sent a continuation.
        request(uid_b, 6, 6);
        ASSERT_EQ(iface.replies, replies);
    }
    request(uid_a, 12, 4);
    ASSERT_EQ(iface.replies, replies + 1);
    ASSERT_EQ(iface.reply.unique_id.len, sizeof(uid_a));
    ASSERT_EQ(memcmp(iface.reply.unique_id.data, uid_a, sizeof(uid_a)), 0);
    ASSERT_NE(iface.reply.node_id, 0);
    const uint8_t node_a = iface.reply.node_id;

    // The second node can now retry and obtain a different node ID.
    request(uid_b, 0, 6);
    request(uid_b, 6, 6);
    request(uid_b, 12, 4);
    ASSERT_EQ(iface.reply.unique_id.len, sizeof(uid_b));
    ASSERT_EQ(memcmp(iface.reply.unique_id.data, uid_b, sizeof(uid_b)), 0);
    ASSERT_NE(iface.reply.node_id, 0);
    ASSERT_NE(iface.reply.node_id, node_a);
}

TEST(DroneCAN_DNA, SharedPrefix)
{
    check_shared_prefix(false);
}

TEST(DroneCAN_DNA, SharedPrefixOverlappingFollowup)
{
    check_shared_prefix(true);
}

TEST(DroneCAN_DNA, DuplicateNodeNameTerminationAndPersistence)
{
    static MemoryStorage storage;
    AP_HAL::get_HAL_mutable().storage = &storage;
    static AP_DroneCAN dronecan(0);
    static AllocationInterface iface;
    std::unique_ptr<AP_DroneCAN_DNA_Server> server(NEW_NOTHROW AP_DroneCAN_DNA_Server(dronecan, iface, 1));
    ASSERT_NE(server, nullptr);

    uint8_t server_uid[16] = {2};
    ASSERT_TRUE(server->init(server_uid, sizeof(server_uid), 10));

    // Populate rcvd_unique_id (adjacent to fault_node_name) with non-NUL bytes so
    // an unterminated fault_node_name would leak into prearm_check().
    {
        CanardRxTransfer alloc_tx{};
        uavcan_protocol_dynamic_node_id_Allocation alloc_msg{};
        alloc_msg.first_part_of_unique_id = true;
        alloc_msg.unique_id.len = 6;
        memset(alloc_msg.unique_id.data, 'X', 6);
        server->handle_allocation(alloc_tx, alloc_msg);
    }

    const uint8_t node_id = 20;
    const uint8_t uid_orig[16] = {0x20, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    const uint8_t uid_dup[16] = {0x21, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};

    CanardRxTransfer transfer{};
    transfer.source_node_id = node_id;

    // Register original node 20 and mark it healthy.
    uavcan_protocol_GetNodeInfoResponse info{};
    info.status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    info.status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
    memcpy(info.hardware_version.unique_id, uid_orig, sizeof(uid_orig));
    const char *orig_name = "org.ardupilot.orig";
    info.name.len = strlen(orig_name);
    memcpy(info.name.data, orig_name, info.name.len);
    server->handleNodeInfo(transfer, info);

    uavcan_protocol_NodeStatus healthy_status{};
    healthy_status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    healthy_status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
    server->handleNodeStatus(transfer, healthy_status);

    char fail_msg[64] {};
    EXPECT_TRUE(server->prearm_check(fail_msg, sizeof(fail_msg)));

    // Duplicate device responds on node 20 with a >= 15-byte name.
    uavcan_protocol_GetNodeInfoResponse dup_info{};
    dup_info.status = healthy_status;
    memcpy(dup_info.hardware_version.unique_id, uid_dup, sizeof(uid_dup));
    const char *long_name = "org.ardupilot.ap_periph";
    dup_info.name.len = strlen(long_name);
    memcpy(dup_info.name.data, long_name, dup_info.name.len);
    server->handleNodeInfo(transfer, dup_info);

    EXPECT_FALSE(server->prearm_check(fail_msg, sizeof(fail_msg)));
    EXPECT_STREQ(fail_msg, "Duplicate Node org.ardupilot.../20!");

    // Healthy NodeStatus heartbeat must not silently clear DUPLICATE_NODES.
    server->handleNodeStatus(transfer, healthy_status);
    EXPECT_FALSE(server->prearm_check(fail_msg, sizeof(fail_msg)));
    EXPECT_STREQ(fail_msg, "Duplicate Node org.ardupilot.../20!");

    // Unhealthy -> healthy heartbeat cycle must not downgrade and clear DUPLICATE_NODES.
    uavcan_protocol_NodeStatus unhealthy_status{};
    unhealthy_status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_ERROR;
    unhealthy_status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
    server->handleNodeStatus(transfer, unhealthy_status);
    EXPECT_FALSE(server->prearm_check(fail_msg, sizeof(fail_msg)));
    EXPECT_STREQ(fail_msg, "Duplicate Node org.ardupilot.../20!");

    server->handleNodeStatus(transfer, healthy_status);
    EXPECT_FALSE(server->prearm_check(fail_msg, sizeof(fail_msg)));
    EXPECT_STREQ(fail_msg, "Duplicate Node org.ardupilot.../20!");

    // Short duplicate name with non-NUL trailing bytes must honor rsp.name.len.
    memset(dup_info.name.data, 'Z', sizeof(dup_info.name.data));
    memcpy(dup_info.name.data, "gps", 3);
    dup_info.name.len = 3;
    server->handleNodeInfo(transfer, dup_info);
    EXPECT_FALSE(server->prearm_check(fail_msg, sizeof(fail_msg)));
    EXPECT_STREQ(fail_msg, "Duplicate Node gps../20!");
}

TEST(DroneCAN_DNA, UnhealthyNodeRecoversToHealthy)
{
    static MemoryStorage storage;
    AP_HAL::get_HAL_mutable().storage = &storage;
    static AP_DroneCAN dronecan(0);
    static AllocationInterface iface;
    std::unique_ptr<AP_DroneCAN_DNA_Server> server(NEW_NOTHROW AP_DroneCAN_DNA_Server(dronecan, iface, 1));
    ASSERT_NE(server, nullptr);

    uint8_t server_uid[16] = {3};
    ASSERT_TRUE(server->init(server_uid, sizeof(server_uid), 10));

    const uint8_t node_id = 21;
    const uint8_t uid[16] = {0x30, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};

    CanardRxTransfer transfer{};
    transfer.source_node_id = node_id;

    uavcan_protocol_GetNodeInfoResponse info{};
    info.status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    info.status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
    memcpy(info.hardware_version.unique_id, uid, sizeof(uid));
    server->handleNodeInfo(transfer, info);

    uavcan_protocol_NodeStatus status{};
    status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
    server->handleNodeStatus(transfer, status);

    char fail_msg[64] {};
    EXPECT_TRUE(server->prearm_check(fail_msg, sizeof(fail_msg)));

    status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_WARNING;
    server->handleNodeStatus(transfer, status);
    EXPECT_FALSE(server->prearm_check(fail_msg, sizeof(fail_msg)));
    EXPECT_STREQ(fail_msg, "Node 21 unhealthy!");

    status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    server->handleNodeStatus(transfer, status);
    EXPECT_TRUE(server->prearm_check(fail_msg, sizeof(fail_msg)));
}

} // namespace
#endif // HAL_ENABLE_DRONECAN_DRIVERS

AP_GTEST_MAIN()
