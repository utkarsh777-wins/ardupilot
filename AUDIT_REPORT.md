# ArduPilot `AP_DroneCAN` & Adjacent CAN/Common/Math Audit Report

- **Branch**: `audit/dronecan-gtest`
- **Base commit**: `460f76262d` (`autotest: check plane_follow.lua's fail mode when the target is lost`)
- **Scope**: `libraries/AP_DroneCAN/`, `libraries/AP_HAL/CANIface.*`, `libraries/AP_CANManager/`, `libraries/AP_Common/`, `libraries/AP_Math/`

---

## 1. Local Toolchain & Dependency Status

| Check | Result | Notes |
|---|---|---|
| `./waf configure --board sitl` (venv) | **PASS** (3.7s) | `~/venvs/ardupilot/bin/python3` (`3.15.3`), `g++ 16.2.1`, `Unit tests: enabled`, `DC_DSDL compiler` detected |
| `./waf --targets tests/test_sorting,tests/test_canframe,tests/test_crc,tests/test_dna_server` | **PASS** (1m48s) | All 4 targets compiled, linked against `libap.a` + `libgtest.a`, and passed symbol checks (`1401/1401`) |
| `./build/sitl/tests/test_sorting` | **PASS** | `6/6` tests passed (`119 ms`) |
| `./build/sitl/tests/test_canframe --gtest_repeat=3` | **PASS** | `5/5` tests passed across 3 repeats (`0–1 ms` each) |
| `./build/sitl/tests/test_crc` | **PASS** | `6/6` tests passed (`0 ms`) |
| `./build/sitl/tests/test_dna_server` | **PASS** | `2/2` tests passed (`0 ms`) |

### Virtual Environment & Dependency Notes

1. **System Python blocker (resolved via isolated venv)**:
   - System `/usr/bin/python3` lacked `empy==3.3.4` (`ModuleNotFoundError: No module named 'em'` at `Tools/AP_Periph/wscript:9` and `modules/DroneCAN/dronecan_dsdlc/dronecan_dsdlc.py:12`).
   - Created an isolated virtual environment outside the repo at `~/venvs/ardupilot` (leaving system Python untouched) and installed only the packages required by Waf: `setuptools`, `empy==3.3.4`, and `pexpect` (explicitly requested by `Tools/AP_Periph/wscript:15` inside the isolated venv).
2. **Optional (CI formatting/linting & full SITL/autotest, not installed)**:
   - `astyle` (C++ style check per `Tools/CodeStyle/astylerc`)
   - `flake8` (Python linting for `AP_FLAKE8_CLEAN` files)
   - `future`, `lxml` (silences `pymavlink` XML-validation warning), `pyserial`, `intelhex`, `dronecan`, `pymavlink` (for SITL autotest scripts / hardware builds)

> **Verification Policy Note**: All 3 implemented C++ test suites (`tests/test_sorting`, `tests/test_canframe`, `tests/test_crc`) and baseline `tests/test_dna_server` are now **Waf-verified** (built with `./waf --targets ...` using `~/venvs/ardupilot` and executed cleanly). `test_canframe.cpp` was also verified standalone under `HAL_BOARD_LINUX` with `HAL_CANFD_SUPPORTED=0`. Unimplemented patch drafts in Ranks 1–4 and 7–10 remain static-analysis drafts.

---

## 2. Top 10 GSoC-Worthy Starter PR Candidates

### Rank 1 — `CanardInterface::add_interface()` off-by-one OOB write & failure state leak
- **Severity**: **High**
- **Subsystem**: `AP_DroneCAN`
- **Location**: `libraries/AP_DroneCAN/AP_Canard_iface.cpp:418-437`, `libraries/AP_DroneCAN/AP_Canard_iface.h:72`
- **Root-Cause Hypothesis**:
  1. `ifaces` is declared as `AP_HAL::CANIface* ifaces[HAL_NUM_CAN_IFACES];`, yet line 420 checks `if (num_ifaces > HAL_NUM_CAN_IFACES)` instead of `>=`. When `num_ifaces == HAL_NUM_CAN_IFACES`, lines 426 and 429 read and write `ifaces[HAL_NUM_CAN_IFACES]` out of bounds (corrupting adjacent member fields).
  2. Line 429 assigns `ifaces[num_ifaces] = can_iface;` **before** checking `if (!can_iface->set_event_handle(&sem_handle))` at line 433. If `set_event_handle()` returns `false`, `ifaces[num_ifaces]` stays non-null without incrementing `num_ifaces`, causing all future `add_interface()` calls to permanently fail at line 426 (`if (ifaces[num_ifaces] != nullptr)`).
  3. Lines 430–432 (`if (ifaces[num_ifaces] == nullptr)`) are dead code right after checking `can_iface == nullptr`.
- **Missing GoogleTest Coverage**: Zero tests exist for `CanardInterface`.
- **Ready-to-Compile Patch Draft**:
```diff
--- a/libraries/AP_DroneCAN/AP_Canard_iface.cpp
+++ b/libraries/AP_DroneCAN/AP_Canard_iface.cpp
@@ -417,22 +417,19 @@ void CanardInterface::process(uint32_t duration_ms) {
 
 bool CanardInterface::add_interface(AP_HAL::CANIface *can_iface)
 {
-    if (num_ifaces > HAL_NUM_CAN_IFACES) {
+    if (num_ifaces >= HAL_NUM_CAN_IFACES) {
         return false;
     }
     if (can_iface == nullptr) {
         return false;
     }
     if (ifaces[num_ifaces] != nullptr) {
         return false;
     }
-    ifaces[num_ifaces] = can_iface;
-    if (ifaces[num_ifaces] == nullptr) {
-        return false;
-    }
     if (!can_iface->set_event_handle(&sem_handle)) {
         return false;
     }
+    ifaces[num_ifaces] = can_iface;
     num_ifaces++;
     return true;
 }
```

---

### Rank 2 — `AP_DroneCAN::gnss_send_yaw()` inverted condition floods CAN bus & broadcasts uninitialized yaw
- **Severity**: **High**
- **Subsystem**: `AP_DroneCAN`
- **Location**: `libraries/AP_DroneCAN/AP_DroneCAN.cpp:1203-1225` (specifically line `1212`)
- **Root-Cause Hypothesis**:
  ```cpp
  float yaw_deg, yaw_acc_deg;
  uint32_t yaw_time_ms;
  if (!gps.gps_yaw_deg(yaw_deg, yaw_acc_deg, yaw_time_ms) && yaw_time_ms != _gnss.last_lib_yaw_time_ms) {
      return;
  }
  ```
  The guard uses `&&` and `!=` where `||` and `==` were intended:
  1. When `gps.gps_yaw_deg()` succeeds (`true`) with the **same** `yaw_time_ms`, `!true` is `false` so the function never returns—broadcasting duplicate `ardupilot.gnss.Heading` packets on every `AP_DroneCAN::loop()` iteration (~1 kHz).
  2. When `gps.gps_yaw_deg()` returns `false`, `yaw_time_ms` may be left uninitialized (or equal to `_gnss.last_lib_yaw_time_ms`); if it equals `_gnss.last_lib_yaw_time_ms`, the condition is `false` and the function broadcasts uninitialized `yaw_deg`/`yaw_acc_deg` with `pkt_heading.heading_valid = true`.
- **Missing GoogleTest Coverage**: No unit tests for `AP_DroneCAN` GNSS forwarding helpers.
- **Ready-to-Compile Patch Draft**:
```diff
--- a/libraries/AP_DroneCAN/AP_DroneCAN.cpp
+++ b/libraries/AP_DroneCAN/AP_DroneCAN.cpp
@@ -1209,7 +1209,7 @@ void AP_DroneCAN::gnss_send_yaw()
 
     float yaw_deg, yaw_acc_deg;
     uint32_t yaw_time_ms;
-    if (!gps.gps_yaw_deg(yaw_deg, yaw_acc_deg, yaw_time_ms) && yaw_time_ms != _gnss.last_lib_yaw_time_ms) {
+    if (!gps.gps_yaw_deg(yaw_deg, yaw_acc_deg, yaw_time_ms) || yaw_time_ms == _gnss.last_lib_yaw_time_ms) {
         return;
     }
```

---

### Rank 3 — `AP_DroneCAN_DNA_Server`: unterminated `fault_node_name` OOB read & `DUPLICATE_NODES` prearm fault silently cleared
- **Severity**: **High**
- **Subsystem**: `AP_DroneCAN`
- **Location**:
  - `libraries/AP_DroneCAN/AP_DroneCAN_DNA_Server.h:120` (`char fault_node_name[15];`)
  - `libraries/AP_DroneCAN/AP_DroneCAN_DNA_Server.cpp:494` (`memcpy`) & `575` (`snprintf`)
  - `libraries/AP_DroneCAN/AP_DroneCAN_DNA_Server.cpp:424-426` (`handleNodeStatus`)
- **Root-Cause Hypothesis**:
  1. **OOB string read**: Line 494 executes `memcpy(fault_node_name, rsp.name.data, sizeof(fault_node_name));` (copying all 15 bytes without reserving a NUL terminator). DroneCAN node names (`uint8[<=80]`, e.g., `"org.ardupilot.ap_periph"`) are routinely ≥ 15 bytes and not NUL-terminated at index 14. Line 575 then passes `fault_node_name` to `snprintf(..., "Duplicate Node %s../%d!", fault_node_name, fault_node_id)`, reading past `fault_node_name[15]` into `rcvd_unique_id[16]`.
  2. **Prearm bypass on duplicate node**: When a duplicate node responds on an already-verified `source_node_id`, `handleNodeInfo()` sets `server_state = DUPLICATE_NODES` while both `node_healthy` and `node_verified` already have that node's bit set. On the very next healthy `NodeStatus` heartbeat, `handleNodeStatus()` line 424 evaluates `if (node_healthy == node_verified) { server_state = HEALTHY; }`, silently wiping out `DUPLICATE_NODES` so `prearm_check()` returns `true`! Furthermore, line 419 unconditionally sets `server_state = NODE_STATUS_UNHEALTHY` on any unhealthy `NodeStatus`, which can also overwrite `DUPLICATE_NODES` and then transition to `HEALTHY` once that node recovers.
- **Missing GoogleTest Coverage**: `libraries/AP_DroneCAN/tests/test_dna_server.cpp` only tests shared-prefix `handle_allocation()`. It has zero tests for `handleNodeStatus()`, `handleNodeInfo()`, `prearm_check()`, `DUPLICATE_NODES`, or `NODE_STATUS_UNHEALTHY`. (Note: `handleNodeInfo()` / `update_node_status()` call `AP::logger()` directly without checking `AP_Logger::get_singleton() != nullptr`, which also needs guarding or a logger fixture for isolated unit tests.)
- **Ready-to-Compile Patch Draft**:
```diff
--- a/libraries/AP_DroneCAN/AP_DroneCAN_DNA_Server.cpp
+++ b/libraries/AP_DroneCAN/AP_DroneCAN_DNA_Server.cpp
@@ -415,13 +415,15 @@ void AP_DroneCAN_DNA_Server::handleNodeStatus(const CanardRxTransfer& transfer,
     if ((msg.health != UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK ||
         msg.mode != UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL) &&
         !_ap_dronecan.option_is_set(AP_DroneCAN::Options::DNA_IGNORE_UNHEALTHY_NODE)) {
         //if node is not healthy or operational, clear resp health mask, and set fault_node_id
-        fault_node_id = transfer.source_node_id;
-        server_state = NODE_STATUS_UNHEALTHY;
+        if (server_state != DUPLICATE_NODES) {
+            fault_node_id = transfer.source_node_id;
+            server_state = NODE_STATUS_UNHEALTHY;
+        }
         node_healthy.clear(transfer.source_node_id);
     } else {
         node_healthy.set(transfer.source_node_id);
-        if (node_healthy == node_verified) {
+        if (server_state == NODE_STATUS_UNHEALTHY && node_healthy == node_verified) {
             server_state = HEALTHY;
         }
     }
@@ -491,7 +493,9 @@ void AP_DroneCAN_DNA_Server::handleNodeInfo(const CanardRxTransfer& transfer, co
             for another device */
             server_state = DUPLICATE_NODES;
             fault_node_id = transfer.source_node_id;
-            memcpy(fault_node_name, rsp.name.data, sizeof(fault_node_name));
+            const uint8_t copy_len = MIN(rsp.name.len, uint8_t(sizeof(fault_node_name) - 1));
+            memcpy(fault_node_name, rsp.name.data, copy_len);
+            fault_node_name[copy_len] = '\0';
         }
     } else {
```

---

### Rank 4 — `SLCAN::CANIface`: 56-byte stack overflow on non-CANFD builds & broken standard RTR parser
- **Severity**: **High**
- **Subsystem**: `AP_CANManager`
- **Location**: `libraries/AP_CANManager/AP_SLCANIface.cpp:93-139, 180-195, 283-287, 328-341`
- **Root-Cause Hypothesis**:
  1. **Stack buffer overflow**: `processCommand()` (line 328–329) routes `'D'` frames to `handle_FrameDataExt(cmd, true)` unconditionally, even when `!HAL_CANFD_SUPPORTED` (`AP_HAL::CANFrame::MaxDataLen == 8`). `handle_FrameDataExt()` allows `f.dlc` up to 15 (`dlen = 64`) and calls `hex_charpairs_to_uint8s(&cmd[10], dlen, f.data)`, writing up to 64 bytes into an 8-byte stack buffer `f.data[8]`!
  2. **Dead/inverted `handle_FDFrameDataExt()`**: Line 339 (`else if (cmd[0] == 'D')`) is unreachable because line 328 already matched `cmd[0] == 'D'`, and `handle_FDFrameDataExt()` (line 123) has `#if HAL_CANFD_SUPPORTED return false; #else ...` inverted.
  3. **Broken standard RTR parsing**: `handle_FrameRTRStd()` (line 186) validates `cmd[4]` is in `'0'..'8'`, sets `f.dlc = cmd[4] - '0'`, and then line 191 checks `if (f.dlc <= AP_HAL::CANFrame::NonFDCANMaxDataLen) { return false; }` (inverted `<=` instead of `>`), causing **all** valid standard RTR frames to be rejected.
  4. **`reportFrame()` non-CANFD overflow**: Line 283 loops up to `dlcToDataLength(frame.dlc)` (up to 64 bytes) without clamping to `AP_HAL::CANFrame::MaxDataLen`, overflowing `buffer[40]` if `dlc > 8` on non-CANFD builds.
- **Missing GoogleTest Coverage**: `libraries/AP_CANManager/` has **no `tests/` directory at all**.
- **Ready-to-Compile Patch Draft**:
```diff
--- a/libraries/AP_CANManager/AP_SLCANIface.cpp
+++ b/libraries/AP_CANManager/AP_SLCANIface.cpp
@@ -102,7 +102,11 @@ bool SLCAN::CANIface::handle_FrameDataExt(const char* cmd, bool canfd)
     if (!hex_char_to_nibble(cmd[9], f.dlc)) {
         return false;
     }
-    if (f.dlc > (canfd?15:8)) {
+#if !HAL_CANFD_SUPPORTED
+    if (canfd) {
+        return false;
+    }
+#endif
+    if (f.dlc > (canfd ? AP_HAL::CANFrame::dataLengthToDlc(AP_HAL::CANFrame::MaxDataLen) : AP_HAL::CANFrame::NonFDCANMaxDataLen)) {
         // invalid dlc in frame
         return false;
     }
@@ -188,7 +192,7 @@ bool SLCAN::CANIface::handle_FrameRTRStd(const char* cmd)
         return false;
     }
     f.dlc = cmd[4] - '0';
-    if (f.dlc <= AP_HAL::CANFrame::NonFDCANMaxDataLen) {
+    if (f.dlc > AP_HAL::CANFrame::NonFDCANMaxDataLen) {
         return false;
     }
     return push_Frame(f);
@@ -280,7 +284,8 @@ int16_t SLCAN::CANIface::reportFrame(const AP_HAL::CANFrame& frame, uint64_t tim
     /*
     * Data
     */
-    for (unsigned i = 0; i < AP_HAL::CANFrame::dlcToDataLength(frame.dlc); i++) {
+    const unsigned dlen = MIN(AP_HAL::CANFrame::dlcToDataLength(frame.dlc), AP_HAL::CANFrame::MaxDataLen);
+    for (unsigned i = 0; i < dlen; i++) {
         const uint8_t byte = frame.data[i];
         *p++ = nibble2hex(byte >> 4);
         *p++ = nibble2hex(byte);
@@ -335,11 +340,6 @@ const char* SLCAN::CANIface::processCommand(char* cmd)
         // See long commands below
         return handle_FrameRTRStd(cmd) ? "z\r" : "\a";
     }
-#if HAL_CANFD_SUPPORTED 
-    else if (cmd[0] == 'D') {
-        return handle_FDFrameDataExt(cmd) ? "Z\r" : "\a";
-    }
-#endif
```

---

### Rank 5 — `AP_HAL::CANFrame::operator==` ignores CAN-FD bytes 15..63 and `canfd` flag (+ missing `CANFrame` tests)
- **Severity**: **High**
- **Subsystem**: `AP_HAL` (adjacent to `AP_DroneCAN` — `AP_Canard_iface.cpp:358` also affected on non-CANFD)
- **Location**: `libraries/AP_HAL/CANIface.h:66-69` (and `libraries/AP_DroneCAN/AP_Canard_iface.cpp:358-359`)
- **Root-Cause Hypothesis**:
  1. `CANFrame::operator==` executed `memcmp(data, rhs.data, dlc) == 0`, passing the raw DLC code (0..15) instead of `dlcToDataLength(dlc)` (0..64) and omitting `canfd == rhs.canfd`. For CAN-FD frames (`dlc` 9..15), payload bytes from index `dlc` to `data_len - 1` (e.g., bytes 15..63 for DLC 15) were never compared; on non-CANFD builds (`MaxDataLen == 8`), `dlc > 8` caused an out-of-bounds read.
  2. Relatedly, in `AP_Canard_iface.cpp:358-359`, `rx_frame.data_len = AP_HAL::CANFrame::dlcToDataLength(rxmsg.dlc); memcpy(rx_frame.data, rxmsg.data, rx_frame.data_len);` lacks a `rx_frame.data_len > sizeof(rx_frame.data)` guard on non-CANFD builds.
- **Missing GoogleTest Coverage**: `libraries/AP_HAL/tests/` previously had zero tests for `CANFrame` or `CANIface`.
- **Status**: **Implemented & Waf-verified on `audit/dronecan-gtest`** (`AP_HAL: fix CANFrame equality for CAN-FD and add CANFrame unit tests`, commits `58d124a969` and `62d4e4f57f`; `./waf --targets tests/test_canframe` + `./build/sitl/tests/test_canframe --gtest_repeat=3`: 5/5 passed × 3; standalone Linux non-CANFD `HAL_CANFD_SUPPORTED=0`: 5/5 passed).

---

### Rank 6 — `common_list_uint16()` infinite loop for `n2 >= 256` & `insertion_sort_uint16()` `int16_t` overflow
- **Severity**: **High**
- **Subsystem**: `AP_Common` (directly used by `libraries/AP_CANManager/AP_MAVLinkCAN.cpp:243, 261`)
- **Location**: `libraries/AP_Common/sorting.cpp:28, 103`
- **Root-Cause Hypothesis**:
  1. `common_list_uint16(..., uint16_t n2)` looped with `for (uint8_t i=0; i<n2; i++)`. Because `uint8_t` wraps from 255 to 0, any `n2 >= 256` causes an **infinite loop** (watchdog reset on flight controllers).
  2. `insertion_sort_uint16(uint16_t *data, uint16_t n)` declared `int16_t j = i - 1;` for `uint16_t i`, which wraps negative at `i == 32769`, writing `data[-32767]` out of bounds.
- **Missing GoogleTest Coverage**: `libraries/AP_Common/tests/test_sorting.cpp` did not test `common_list_uint16()` at all, nor `n = 0` / `n = 1` / `n >= 256` boundary inputs.
- **Status**: **Implemented & Waf-verified on `audit/dronecan-gtest`** (`AP_Common: fix common_list_uint16 overflow and expand sorting tests`, commits `ceb8f1b4ef` and `a258a41fa7`; `./waf --targets tests/test_sorting` + `./build/sitl/tests/test_sorting`: 6/6 passed).

---

### Rank 7 — `AP_DroneCAN::handle_traffic_report()` leaves `vehicle.info.flags` and `altitude_type` uninitialized
- **Severity**: **High**
- **Subsystem**: `AP_DroneCAN`
- **Location**: `libraries/AP_DroneCAN/AP_DroneCAN.cpp:1331-1384` (verified against `libraries/AP_ADSB/AP_ADSB.h:77-80`)
- **Root-Cause Hypothesis**:
  `AP_ADSB::adsb_vehicle_t vehicle;` is a plain POD struct (`mavlink_adsb_vehicle_t info; uint32_t last_update_ms;`) declared on the stack without zero-initialization (`{}`). Lines 1349–1378 only perform bitwise OR (`pkt.flags |= ...`), so arbitrary stack garbage remains in `pkt.flags` (spuriously setting `ADSB_FLAGS_VALID_COORDS`, `ADSB_FLAGS_VALID_ALTITUDE`, `ADSB_FLAGS_SIMULATED`, etc.) and `pkt.altitude_type` is left uninitialized if `msg.alt_type` is neither `PRESSURE_AMSL` nor `WGS84`.
- **Missing GoogleTest Coverage**: No unit tests for DroneCAN ADS-B traffic report translation.
- **Ready-to-Compile Patch Draft**:
```diff
--- a/libraries/AP_DroneCAN/AP_DroneCAN.cpp
+++ b/libraries/AP_DroneCAN/AP_DroneCAN.cpp
@@ -1328,7 +1328,7 @@ void AP_DroneCAN::handle_traffic_report(const CanardRxTransfer& transfer, const
         return;
     }
 
-    AP_ADSB::adsb_vehicle_t vehicle;
+    AP_ADSB::adsb_vehicle_t vehicle {};
     mavlink_adsb_vehicle_t &pkt = vehicle.info;
```

---

### Rank 8 — `AP_DroneCAN` parameter division-by-zero (`_servo_rate_hz`), negative rate handling, & `SRV_send_himark()` OOB
- **Severity**: **Medium-High**
- **Subsystem**: `AP_DroneCAN`
- **Location**:
  - `libraries/AP_DroneCAN/AP_DroneCAN.cpp:547` (`1000000UL / unsigned(_servo_rate_hz.get())`)
  - `libraries/AP_DroneCAN/AP_DroneCAN.cpp:795` (`for (int8_t i = 16; i >= 0; i--)`)
  - `libraries/AP_DroneCAN/AP_DroneCAN.cpp:972, 1276` (`_notify_state_hz == 0`, `_relay.rate_hz == 0`)
- **Root-Cause Hypothesis**:
  1. `_servo_rate_hz` is an `AP_Int16` (parameters are not runtime-clamped to `@Range`). Setting `CAN_D1_UC_SRV_RT = 0` triggers integer division by zero (`SIGFPE` in SITL, `UsageFault` on Cortex-M with `DIV_0_TRP`); a negative value converts to a huge `unsigned`, producing `servo_period_us == 0` and flooding the CAN bus.
  2. `_notify_state_hz` (line 972) and `_relay.rate_hz` (line 1276) are also signed `AP_Int16` and only check `== 0` instead of `<= 0`.
  3. `SRV_send_himark()` starts at `i = 16`, reading `_SRV_conf[16]` out of bounds on boards where `DRONECAN_SRV_NUMBER` (`NUM_SERVO_CHANNELS`) `< 17`.
- **Ready-to-Compile Patch Draft**:
```diff
--- a/libraries/AP_DroneCAN/AP_DroneCAN.cpp
+++ b/libraries/AP_DroneCAN/AP_DroneCAN.cpp
@@ -543,8 +543,9 @@ void AP_DroneCAN::loop(void)
         if (_SRV_armed_mask != 0) {
             // we have active servos
             uint32_t now = AP_HAL::micros();
-            const uint32_t servo_period_us = 1000000UL / unsigned(_servo_rate_hz.get());
-            if (now - _SRV_last_send_us >= servo_period_us) {
+            const int16_t servo_rate_hz = _servo_rate_hz.get();
+            const uint32_t servo_period_us = servo_rate_hz > 0 ? (1000000UL / uint32_t(servo_rate_hz)) : 0;
+            if (servo_period_us > 0 && now - _SRV_last_send_us >= servo_period_us) {
                 _SRV_last_send_us = now;
@@ -791,7 +792,7 @@ void AP_DroneCAN::SRV_send_himark(void)
 
     // ServoCmd can hold maximum of 17 commands. First find the highest pending servo < 17
     int8_t highest_to_send = -1;
-    for (int8_t i = 16; i >= 0; i--) {
+    for (int8_t i = MIN(16, DRONECAN_SRV_NUMBER - 1); i >= 0; i--) {
         if (_SRV_conf[i].servo_pending && ((1U<<i) & _SRV_armed_mask) != 0) {
@@ -969,7 +970,7 @@ void AP_DroneCAN::notify_state_send()
 {
     uint32_t now = AP_HAL::millis();
 
-    if (_notify_state_hz == 0 || (now - _last_notify_state_ms) < uint32_t(1000 / _notify_state_hz)) {
+    if (_notify_state_hz <= 0 || (now - _last_notify_state_ms) < uint32_t(1000 / _notify_state_hz)) {
         return;
     }
@@ -1273,7 +1274,7 @@ void AP_DroneCAN::relay_hardpoint_send()
 {
     const uint32_t now = AP_HAL::millis();
-    if ((_relay.rate_hz == 0) || ((now - _relay.last_send_ms) < uint32_t(1000 / _relay.rate_hz))) {
+    if ((_relay.rate_hz <= 0) || ((now - _relay.last_send_ms) < uint32_t(1000 / _relay.rate_hz))) {
         // Rate limit per user config
         return;
     }
```

---

### Rank 9 — `AP_DroneCAN` param get/set/save client bugs, `handle_debug()` `%s` over-read, & `is_esc_data_index_valid()` off-by-one
- **Severity**: **Medium**
- **Subsystem**: `AP_DroneCAN`
- **Location**:
  - `libraries/AP_DroneCAN/AP_DroneCAN.cpp:1886, 1899, 1913` (`handle_param_get_set_response`)
  - `libraries/AP_DroneCAN/AP_DroneCAN.cpp:1940-1953, 1956-1964` (`save_parameters_on_node` / `handle_param_save_response`)
  - `libraries/AP_DroneCAN/AP_DroneCAN.cpp:1685, 1693` (`handle_debug`)
  - `libraries/AP_DroneCAN/AP_DroneCAN.cpp:1587-1592` (`is_esc_data_index_valid`)
- **Root-Cause Hypothesis**:
  1. `handle_param_get_set_response()` copies `rsp.name.data` into `param_getset_req.name.data` across all 3 type branches (int/float/string) without setting `param_getset_req.name.len = rsp.name.len;`, and passes `rsp.name.data` as a NUL-terminated C string despite DSDL `uint8[<=92]` having no NUL-termination guarantee.
  2. `save_parameters_on_node()` sets `save_param_cb` with **no timeout**, unlike `check_parameter_callback_timeout()`; a single dropped response permanently locks out all subsequent parameter saves until reboot.
  3. `handle_debug()` formats `msg.text.data` (`uint8[<=90]`) with `%s` instead of `%.*s` (`(int)MIN(msg.text.len, sizeof(msg.text.data))`), risking OOB read on full 90-byte debug messages.
  4. `is_esc_data_index_valid()` checks `index > DRONECAN_SRV_NUMBER` instead of `index >= DRONECAN_SRV_NUMBER` (off-by-one; mitigated downstream by `AP_ESC_Telem` bounds checking).

---

### Rank 10 — `AP_DroneCAN_Serial` underflow / OOM state bugs & missing `AP_Math` CRC/FNV-1a unit tests
- **Severity**: **Medium**
- **Subsystem**: `AP_DroneCAN` & `AP_Math`
- **Location**:
  - `libraries/AP_DroneCAN/AP_DroneCAN_serial.cpp:111, 207-225, 234-241`
  - `libraries/AP_Math/crc.cpp:84-94, 506-515` (`crc_crc8`, `hash_fnv_1a`) & `libraries/AP_Math/tests/test_crc8.cpp`
- **Root-Cause Hypothesis**:
  1. `AP_DroneCAN_Serial::Port::receive_time_constraint_us()` (line 239) computes `last_receive_us -= transport_time_us;` on `uint64_t` without clamping; before the first packet arrives (`last_recv_us == 0`) or when `last_recv_us < transport_time_us`, this underflows to `~UINT64_MAX`.
  2. `AP_DroneCAN_Serial::Port::init_buffers()` (lines 207–225) updates `last_size_rx` and `last_size_tx` even when `NEW_NOTHROW ByteBuffer(...)` returns `nullptr`, so subsequent retries hit the early-exit equality check at line 209 and falsely return `true` with null buffers.
  3. `AP_DroneCAN_Serial::update()` (line 111) calls `targetted->broadcast(pkt)` without null-checking `targetted`.
  4. `libraries/AP_Math/tests/test_crc8.cpp` (14 lines) only tested one 2-byte call to `crc8_generic()`, leaving `crc_crc8()` and `hash_fnv_1a()` (the exact integrity/hash functions used by `AP_DroneCAN_DNA_Server::Database`), plus `crc_crc32`/`crc32_small`/`crc16_ccitt`/`crc_crc24`, completely untested by GoogleTest.
- **Status**: `AP_Math` CRC & FNV-1a unit test suite **implemented & Waf-verified on `audit/dronecan-gtest`** (`AP_Math: add unit tests for CRC and FNV-1a helpers`, commit `2b8b388bb8`; `./waf --targets tests/test_crc` + `./build/sitl/tests/test_crc`: 6/6 passed). `AP_DroneCAN_serial.cpp` fixes left as a clean follow-up starter PR.

---

## 3. Secondary / Bonus Findings Worth Tracking

| File & Line | Issue | Risk |
|---|---|---|
| `libraries/AP_DroneCAN/AP_Canard_iface.cpp:93, 130, 162, 393, 399` | `timeout_ms * 1000` and `duration_ms * 1000` multiply `uint32_t * int` before adding to `uint64_t` (32-bit overflow above ~71 min; use `* 1000ULL`) | Minor Robustness |
| `libraries/AP_DroneCAN/AP_DroneCAN.cpp:673-681` | `send_node_status()` initializes `auto* iface = hal.can[0];` and searches `hal.can[]` instead of directly using `canard_iface.ifaces[i]`; dereferences `nullptr` if `hal.can[0] == nullptr` and interface is not in `hal.can[]` | Medium |
| `libraries/AP_DroneCAN/AP_DroneCAN_DNA_Server.cpp:63-66` | `Database::init()` sets bits in `node_registered` when `check_registration(i)` is true, but never clears stale bits if `node_registered` was previously populated | Minor Robustness |
| `libraries/AP_DroneCAN/AP_DroneCAN_DNA_Server.cpp:213-223` | `Database::check_registration(node_id)` leaves stack `NodeRecord record` uninitialized if `node_id > MAX_NODE_ID` (because `read_record()` returns early) | Minor Robustness |
| `libraries/AP_CANManager/AP_CANSensor.cpp:94-114` | `CANSensor::add_interface()` leaves `_can_iface` non-null when `is_initialized()` or `set_event_handle()` returns `false`, blocking future retries | Medium |

---

## 4. Commits Implemented on `audit/dronecan-gtest`

1. **`ceb8f1b4ef` + `a258a41fa7` (`AP_Common`) — Waf-verified**
   - Fixes `uint8_t` loop overflow in `common_list_uint16()` (`n2 >= 256` infinite loop) and `int16_t` overflow in `insertion_sort_uint16()` (`n > 32768`), and adds regression (`n2 = 300`, `n = 32770`) & edge-case tests in `libraries/AP_Common/tests/test_sorting.cpp`.
   - *Verification*: `./waf --targets tests/test_sorting` built cleanly; `./build/sitl/tests/test_sorting` passed `6/6` (`119 ms`).
2. **`58d124a969` + `62d4e4f57f` (`AP_HAL`) — Waf-verified**
   - Fixes `CANFrame::operator==` to short-circuit on `id`/`dlc`/`canfd` and compare `MIN(dlcToDataLength(dlc), MaxDataLen)` bytes, and adds `libraries/AP_HAL/tests/test_canframe.cpp` (with `static MockCANIface` to avoid uninitialized stack `HALSITL::Semaphore` UB, oversized-DLC clamping tests, and multi-callback forwarding tests).
   - *Verification*: `./waf --targets tests/test_canframe` built cleanly; `./build/sitl/tests/test_canframe --gtest_repeat=3` passed `5/5` × 3 (`0–1 ms`); standalone Linux non-CANFD (`HAL_CANFD_SUPPORTED=0`) passed `5/5`.
3. **`2b8b388bb8` (`AP_Math`) — Waf-verified**
   - Adds `libraries/AP_Math/tests/test_crc.cpp` covering `crc_crc8`, `hash_fnv_1a` (DroneCAN DNA server primitives), CRC-8 variants, CRC-16 variants, Fletcher-16, CRC-24Q, CRC-32/`crc32_small`, checksums, and `parity()`.
   - *Verification*: `./waf --targets tests/test_crc` built cleanly; `./build/sitl/tests/test_crc` passed `6/6` (`0 ms`).
4. **Baseline `AP_DroneCAN` test (`tests/test_dna_server`) — Waf-verified**
   - `./waf --targets tests/test_dna_server` built cleanly; `./build/sitl/tests/test_dna_server` passed `2/2` (`0 ms`).
