# ArduPilot PR-Ready Branch Drafts

- **Base commit**: `460f76262d` (`autotest: check plane_follow.lua's fail mode when the target is lost`)
- **Fork remote**: `origin` (`https://github.com/utkarsh777-wins/ardupilot.git`)
- **Verification environment**: `~/venvs/ardupilot/bin/python3` (`3.15.3`, `empy==3.3.4`, `setuptools`, `pexpect`), `g++ 16.2.1`, `./waf configure --board sitl`
- **Branch convention gate**: Every branch below passed `Tools/scripts/check_branch_conventions.py --base origin/master` with **0 errors**.
- **Not yet run locally**: `astyle`, `flake8`, ARM `arm-none-eabi-g++` ChibiOS hardware builds (toolchain not installed), Clang/ASan/UBSan builds, and full SITL Python autotests. Before opening any PR against `ArduPilot/ardupilot`, run GitHub Actions CI on your fork and verify formatting/hardware builds.
- **Pre-submission checklist (`AGENTS.md` compliance)**: `- [ ] Checked by a human programmer` is intentionally left unchecked in every draft below. Before pasting any draft into GitHub, review the branch diff and test results yourself, run fork CI, and then tick `[x] Checked by a human programmer`.

---

## Ranking Overview (Safest / Highest-Impact First PR -> Riskiest)

| Priority | Branch | Subsystem | Target Test | Commits (`master..branch`) | Why Ranked Here |
|---:|---|---|---|---|---|
| **1** | `fix/dronecan-gnss-yaw` | `AP_DroneCAN` | `tests/test_gnss_yaw` | `95b846b3a4`, `dd2c4f0d19` | 1-line De Morgan bug fix stops deterministic ~1 kHz CAN bus flood and cross-thread uninit read; zero ambiguity |
| **2** | `fix/dronecan-adsb-traffic-init` | `AP_DroneCAN` | `tests/test_adsb_traffic` | `b3f8ab5e9e`, `6352f3a470` | Textbook uninitialized stack POD fix matching sibling ADS-B drivers + clean `ALT_TYPE_ALT_UNKNOWN` handling |
| **3** | `pr/ap-common-sorting-bounds` | `AP_Common` | `tests/test_sorting` | `9647c2644b`, `b07884fc5e` | Fixes `uint8_t` infinite loop (`n2 >= 256`) and `int16_t` OOB (`n > 32768`) in self-contained pure C++ helpers |
| **4** | `pr/ap-math-crc-tests` | `AP_Math` | `tests/test_crc` | `e8486b69d5` | Zero-risk test-only PR covering `crc_crc8`, `hash_fnv_1a`, and CRC-8/16/24Q/32 helpers; no production diff |
| **5** | `fix/canard-add-interface-oob` | `AP_DroneCAN` | `tests/test_canard_iface` | `efe2997d60`, `8981160005` | Clean off-by-one OOB and `set_event_handle()` failure-slot cleanup; OOB mostly defensive on stock boot |
| **6** | `pr/ap-hal-canframe-eq` | `AP_HAL` | `tests/test_canframe` | `3679fc1be1`, `7198261b53` | High-value CAN-FD equality fix, but modifies core `AP_HAL/CANIface.h` and should squash its 2 commits pre-PR |
| **7** | `fix/dronecan-dna-server-faults` | `AP_DroneCAN` | `tests/test_dna_server` | `4a653277ef`, `c16db86cb3` | High-severity OOB string read + `DUPLICATE_NODES` prearm clearing fix; touches prearm state transitions |
| **8** | `fix/slcan-frame-bounds` | `AP_CANManager` | `tests/test_slcan` | `46e662da40`, `f92bd57e93` | High-severity non-CANFD stack overflow + broken RTR parser, but `tests/wscript` SLCAN gating has CI build caveats |

---

## 1. `fix/dronecan-gnss-yaw` (Recommended First PR)

- **PR Title**: `AP_DroneCAN: fix inverted duplicate-suppression guard in gnss_send_yaw()`
- **Commits**:
  - `95b846b3a4` — `AP_DroneCAN: fix inverted guard in gnss_send_yaw()`
  - `dd2c4f0d19` — `AP_DroneCAN: add unit tests for gnss_send_yaw()`
- **Files**: `libraries/AP_DroneCAN/AP_DroneCAN.cpp`, `libraries/AP_DroneCAN/AP_DroneCAN.h`, `libraries/AP_DroneCAN/tests/test_gnss_yaw.cpp`

### Draft PR Body

```markdown
### Summary

Fix the inverted boolean guard in `AP_DroneCAN::gnss_send_yaw()` so duplicate `ardupilot.gnss.Heading` frames are not flooded onto the CAN bus at loop rate, and add GoogleTest coverage in `libraries/AP_DroneCAN/tests/test_gnss_yaw.cpp`.

### Classification & Testing (check all that apply and add your own)

- [ ] Checked by a human programmer
- [ ] Non-functional change
- [ ] No-binary change
- [ ] Infrastructure change (e.g. unit tests, helper scripts)
- [x] Automated test(s) verify changes (e.g. unit test, autotest)
- [ ] Tested manually, description below (e.g. SITL)
- [ ] Tested on hardware
- [ ] Logs attached
- [ ] Logs available on request

Built and ran `tests/test_gnss_yaw` via Waf SITL (`./waf configure --board sitl && ./waf --targets tests/test_gnss_yaw && ./build/sitl/tests/test_gnss_yaw --gtest_repeat=3`): 3/3 tests passed across 3 repeats (0 ms). Also verified syntax compilation under non-SITL macro variants (`HAL_BOARD_LINUX` with `HAL_CANFD_SUPPORTED=0`, `AP_DRONECAN_SEND_GPS=0`, and `HAL_ENABLE_DRONECAN_DRIVERS=0`).

### Description

In `AP_DroneCAN::gnss_send_yaw()`, the guard was written as:

    if (!gps.gps_yaw_deg(yaw_deg, yaw_acc_deg, yaw_time_ms) && yaw_time_ms != _gnss.last_lib_yaw_time_ms) {
        return;
    }

This had two consequences:
1. When `gps.gps_yaw_deg()` returned `true`, `!true && ...` always evaluated to `false`, so `gnss_send_yaw()` never returned early and broadcast duplicate `ardupilot.gnss.Heading` packets on every `AP_DroneCAN::loop()` iteration (~1 kHz) instead of once per GPS yaw timestamp update (unlike sibling `gnss_send_fix()`).
2. If GPS yaw validity dropped between `have_gps_yaw()` and `gps_yaw_deg()` across threads, `gps_yaw_deg()` returned `false` without initializing `yaw_time_ms`/`yaw_deg`/`yaw_acc_deg`, and the RHS read uninitialized `yaw_time_ms` (and could broadcast uninitialized yaw if it matched `_gnss.last_lib_yaw_time_ms`).

Changing `&&` / `!=` to `||` / `==` short-circuits immediately on `gps_yaw_deg()` failure and suppresses duplicate broadcasts when `yaw_time_ms == _gnss.last_lib_yaw_time_ms`.

### AI Assistance Disclosure

This contribution was AI-assisted (root-cause verification, patch drafting, and GoogleTest unit test generation). All code changes, commit messages, and test results were reviewed and verified by a human contributor.
```

### Verification Summary & Caveats

- **Test output**: `./build/sitl/tests/test_gnss_yaw --gtest_repeat=3` -> `3/3 PASSED` x 3 (`NoBroadcastWithoutGpsYaw`, `BroadcastsOncePerUniqueTimestampAndDoesNotFlood`, `StopsBroadcastingWhenYawDisabledOrLost`). Verified against unpatched `master` (`AP_DroneCAN.cpp`): `BroadcastsOncePerUniqueTimestampAndDoesNotFlood` fails deterministically (`mock_can.sent_frames.size()` = `11` instead of `1`).
- **Non-SITL macro checks**: `g++ -fsyntax-only` under `HAL_BOARD_LINUX` with `HAL_CANFD_SUPPORTED=0`, `AP_DRONECAN_SEND_GPS=0`, `HAL_ENABLE_DRONECAN_DRIVERS=0`, `CANARD_ENABLE_TAO_OPTION=0`, and STM32F4-like 1MB non-CANFD (`HAL_PROGRAM_SIZE_LIMIT_KB=1024`, `HAL_CANFD_SUPPORTED=0`) -> all `RC=0`, 0 warnings.
- **Caveats**:
  - Adds `friend class AP_DroneCAN_Test;` to `AP_DroneCAN.h` (matching existing `AP_GPS_Test` / `AP_Filesystem_Test` pattern).
  - If `gps_yaw_time_ms == 0` on the very first reading, it is skipped just like `gnss_send_fix()` skips `last_gps_lib_fix_ms == 0`.
  - `test_gnss_yaw.cpp:105` uses `static uint32_t canard_mem_pool[1024];` (4-byte guaranteed alignment; `libcanard`'s `initPoolAllocator()` casts to `CanardPoolAllocatorBlock*` which has pointer alignment on 64-bit hosts — consider `alignas(void*)` if UBSan/Clang flags it).
  - `test_gnss_yaw.cpp` guards with `#if AP_DRONECAN_SEND_GPS` (matching upstream `AP_DroneCAN.cpp:1069`), not `AP_GPS_ENABLED`; `-DAP_GPS_ENABLED=0` fails in both upstream `AP_DroneCAN.cpp:1072` and `test_gnss_yaw.cpp:52`.
  - `test_gnss_yaw.cpp` places `{` on a new line after `namespace` / `class` rather than same-line per `Tools/CodeStyle/astylerc` (`style=linux`); not enforced by `run_astyle.py` for `AP_DroneCAN`, but easy to tidy if reviewers ask.

---

## 2. `fix/dronecan-adsb-traffic-init`

- **PR Title**: `AP_DroneCAN: zero-initialize ADSB vehicle in handle_traffic_report()`
- **Commits**:
  - `b3f8ab5e9e` — `AP_DroneCAN: zero-init ADSB vehicle in handle_traffic_report()`
  - `6352f3a470` — `AP_DroneCAN: add unit tests for handle_traffic_report()`
- **Files**: `libraries/AP_DroneCAN/AP_DroneCAN.cpp`, `libraries/AP_DroneCAN/AP_DroneCAN.h`, `libraries/AP_DroneCAN/tests/test_adsb_traffic.cpp`

### Draft PR Body

```markdown
### Summary

Zero-initialize the stack-allocated `AP_ADSB::adsb_vehicle_t` in `AP_DroneCAN::handle_traffic_report()`, explicitly handle `ALT_TYPE_ALT_UNKNOWN`, and add GoogleTest coverage in `libraries/AP_DroneCAN/tests/test_adsb_traffic.cpp`.

### Classification & Testing (check all that apply and add your own)

- [ ] Checked by a human programmer
- [ ] Non-functional change
- [ ] No-binary change
- [ ] Infrastructure change (e.g. unit tests, helper scripts)
- [x] Automated test(s) verify changes (e.g. unit test, autotest)
- [ ] Tested manually, description below (e.g. SITL)
- [ ] Tested on hardware
- [ ] Logs attached
- [ ] Logs available on request

Built and ran `tests/test_adsb_traffic` via Waf SITL (`./waf --targets tests/test_adsb_traffic && ./build/sitl/tests/test_adsb_traffic --gtest_repeat=3`): 3/3 tests passed across 3 repeats (0-1 ms) under a 0xFF-poisoned stack. Also verified syntax compilation under `HAL_BOARD_LINUX` with `HAL_CANFD_SUPPORTED=0`, `HAL_ADSB_ENABLED=0`, `HAL_LOGGING_ENABLED=0`, and `HAL_ENABLE_DRONECAN_DRIVERS=0`.

### Description

`AP_DroneCAN::handle_traffic_report()` declared `AP_ADSB::adsb_vehicle_t vehicle;` on the stack without value-initialization (`{}`), and then populated `pkt.flags` exclusively via bitwise OR (`|=`). Because stack memory is not zeroed by ArduPilot's `new`/`malloc` overrides, arbitrary stack bytes remained in `pkt.flags` (spuriously setting `ADSB_FLAGS_VALID_COORDS`, `ADSB_FLAGS_VALID_ALTITUDE`, `ADSB_FLAGS_SIMULATED`, etc.) and in `pkt.altitude_type` when `msg.alt_type` was `ALT_TYPE_ALT_UNKNOWN`.

This change value-initializes `vehicle {}` (matching sibling drivers such as `AP_ADSB_Sagetech.cpp` and `AP_ADSB.cpp`) and uses an explicit `switch (msg.alt_type)` so `ALT_TYPE_ALT_UNKNOWN` leaves `ADSB_FLAGS_VALID_ALTITUDE` clear, keeps `pkt.altitude` at `0`, and sets `pkt.altitude_type` deterministically.

### AI Assistance Disclosure

This contribution was AI-assisted (root-cause verification, patch drafting, and GoogleTest unit test generation). All code changes, commit messages, and test results were reviewed and verified by a human contributor.
```

### Verification Summary & Caveats

- **Test output**: `./build/sitl/tests/test_adsb_traffic --gtest_repeat=3` -> `3/3 PASSED` x 3 (`ZeroInitializesFlagsAndHandlesAltUnknown`, `MapsPressureAndWgs84AltitudeTypesAndFlags`, `RejectsReportWithoutValidPositionOrAltitude`). Verified against unpatched `master` (`AP_DroneCAN.cpp`): **3/3 tests FAIL** (`out.info.flags == 65535`, `altitude_type == 0x5E`, `altitude == 1234500`, and `RejectsReportWithoutValidPositionOrAltitude` spuriously accepted).
- **Non-SITL macro checks**: `g++ -fsyntax-only` under `HAL_BOARD_LINUX` with `HAL_CANFD_SUPPORTED=0`, `HAL_ADSB_ENABLED=0`, `HAL_LOGGING_ENABLED=0`, `HAL_ENABLE_DRONECAN_DRIVERS=0`, and STM32F4-like 1MB non-CANFD (`HAL_PROGRAM_SIZE_LIMIT_KB=1024`, `HAL_CANFD_SUPPORTED=0`) -> all `RC=0`, 0 warnings.
- **Caveats**:
  - Adds `friend class AP_DroneCAN_Test;` to `AP_DroneCAN.h`. When `msg.alt_type == ALT_TYPE_ALT_UNKNOWN`, `pkt.altitude` is now left at `0` instead of `msg.alt_m * 1000` (since altitude is invalid and `msg.alt_m` may be unspecified/NaN).
  - If opened concurrently with `fix/dronecan-gnss-yaw`, both add `friend class AP_DroneCAN_Test;` to `AP_DroneCAN.h` on the same line (trivial rebase once the first merges).
  - `test_adsb_traffic.cpp` places `{` on a new line after `namespace` / `class` rather than same-line per `Tools/CodeStyle/astylerc` (`style=linux`).

---

## 3. `pr/ap-common-sorting-bounds`

- **PR Title**: `AP_Common: fix uint8_t loop overflow in common_list_uint16 and int16_t overflow in insertion_sort_uint16`
- **Commits**:
  - `9647c2644b` — `AP_Common: fix common_list_uint16 overflow and expand sorting tests`
  - `b07884fc5e` — `AP_Common: add n > 32768 regression test for insertion_sort_uint16`
- **Files**: `libraries/AP_Common/sorting.cpp`, `libraries/AP_Common/tests/test_sorting.cpp`

### Draft PR Body

```markdown
### Summary

Fix a `uint8_t` loop-counter infinite loop in `common_list_uint16()` for `n2 >= 256` and an `int16_t` index overflow in `insertion_sort_uint16()` for `n > 32768`, with regression and edge-case tests in `libraries/AP_Common/tests/test_sorting.cpp`.

### Classification & Testing (check all that apply and add your own)

- [ ] Checked by a human programmer
- [ ] Non-functional change
- [ ] No-binary change
- [ ] Infrastructure change (e.g. unit tests, helper scripts)
- [x] Automated test(s) verify changes (e.g. unit test, autotest)
- [ ] Tested manually, description below (e.g. SITL)
- [ ] Tested on hardware
- [ ] Logs attached
- [ ] Logs available on request

Built and ran `tests/test_sorting` via Waf SITL (`./waf --targets tests/test_sorting && ./build/sitl/tests/test_sorting --gtest_repeat=3`): 6/6 tests passed across 3 repeats (53 ms per repeat).

### Description

1. `common_list_uint16(uint16_t *list, uint16_t n, const uint16_t *list2, uint16_t n2)` iterated with `for (uint8_t i=0; i<n2; i++)`. For any `n2 >= 256`, `uint8_t i` wraps from 255 to 0, resulting in an infinite loop. Changed `i` to `uint16_t`.
2. `insertion_sort_uint16(uint16_t *data, uint16_t n)` declared `int16_t j = i - 1;` for `uint16_t i`, which overflows to `-32768` at `i == 32769` and indexes `data[]` out of bounds. Changed `j` to `int32_t`.
3. Expanded `libraries/AP_Common/tests/test_sorting.cpp` to cover `common_list_uint16()` (including `n2 = 300`), `insertion_sort_uint16()` with `n = 32770`, and `n = 0`/`n = 1` edge cases.

### AI Assistance Disclosure

This contribution was AI-assisted (static analysis, patch drafting, and GoogleTest unit test expansion). All code changes, commit messages, and test results were reviewed and verified by a human contributor.
```

### Verification Summary & Caveats

- **Test output**: `./build/sitl/tests/test_sorting --gtest_repeat=3` -> `6/6 PASSED` x 3 (`sort`, `unique`, `bisect`, `remove`, `common`, `edge_cases`; 53 ms per iteration).
- **Caveats**:
  - **Dangling SHA in commit message (fix before PR)**: Commit `b07884fc5e` (cherry-picked verbatim from `audit/dronecan-gtest`) references `"Commit ceb8f1b4ef widened the inner index j..."` in its body, which is the old SHA on `audit/dronecan-gtest` rather than `9647c2644b` on this branch (and will not exist in `ArduPilot/ardupilot`). Squash or reword `b07884fc5e` (or split cleanly into `[fix commit, test commit]`) before opening an upstream PR.

---

## 4. `pr/ap-math-crc-tests`

- **PR Title**: `AP_Math: add unit tests for CRC and FNV-1a helpers`
- **Commits**:
  - `e8486b69d5` — `AP_Math: add unit tests for CRC and FNV-1a helpers`
- **Files**: `libraries/AP_Math/tests/test_crc.cpp`

### Draft PR Body

```markdown
### Summary

Add `libraries/AP_Math/tests/test_crc.cpp` providing GoogleTest coverage for `AP_Math` CRC-8, FNV-1a 64-bit hash, CRC-16, Fletcher-16, CRC-24Q, CRC-32, checksum, and parity helpers.

### Classification & Testing (check all that apply and add your own)

- [ ] Checked by a human programmer
- [x] Non-functional change
- [x] No-binary change
- [x] Infrastructure change (e.g. unit tests, helper scripts)
- [x] Automated test(s) verify changes (e.g. unit test, autotest)
- [ ] Tested manually, description below (e.g. SITL)
- [ ] Tested on hardware
- [ ] Logs attached
- [ ] Logs available on request

Built and ran `tests/test_crc` via Waf SITL (`./waf --targets tests/test_crc && ./build/sitl/tests/test_crc --gtest_repeat=3`): 6/6 tests passed across 3 repeats (0 ms).

### Description

Existing `libraries/AP_Math/tests/test_crc8.cpp` only exercised a single 2-byte call to `crc8_generic()`. This commit adds `test_crc.cpp` covering:
- `crc_crc8` and `hash_fnv_1a` (used by `AP_DroneCAN_DNA_Server::Database`),
- `crc8_dvb_s2`, `crc8_dvb`, `crc8_maxim`, `crc8_sae`, `crc8_generic`,
- `crc16_ccitt`, `crc16_ccitt_r`, `crc_xmodem`, `crc_fletcher16`,
- `crc_crc24`, `crc_crc32`, `crc32_small`,
- `crc_sum_of_bytes`, `crc_sum_of_bytes_16`, `crc_xor_of_bytes`, and `parity()`.

### AI Assistance Disclosure

This contribution was AI-assisted (unit test authoring and test-vector verification). All test vectors, code, and Waf test results were reviewed and verified by a human contributor.
```

### Verification Summary & Caveats

- **Test output**: `./build/sitl/tests/test_crc --gtest_repeat=3` -> `6/6 PASSED` x 3 (`Crc8`, `Crc8Variants`, `Fnv1a64`, `Crc16`, `Crc24And32`, `ChecksumsAndParity`; 0 ms).
- **Caveats**: Zero production code changes. Reviewers may ask whether to merge into existing `test_crc8.cpp` or keep separate `test_crc.cpp` (separate `test_crc.cpp` leaves `test_crc8.cpp` untouched and is automatically discovered by `libraries/AP_Math/tests/wscript`).

---

## 5. `fix/canard-add-interface-oob`

- **PR Title**: `AP_DroneCAN: fix bounds check and failure cleanup in CanardInterface::add_interface()`
- **Commits**:
  - `efe2997d60` — `AP_DroneCAN: fix bounds check and failure cleanup in add_interface`
  - `8981160005` — `AP_DroneCAN: add unit tests for CanardInterface::add_interface`
- **Files**: `libraries/AP_DroneCAN/AP_Canard_iface.cpp`, `libraries/AP_DroneCAN/tests/test_canard_iface.cpp`

### Draft PR Body

```markdown
### Summary

Fix an off-by-one bounds check and failure-path slot leak in `CanardInterface::add_interface()`, remove an unreachable null check, and add GoogleTest coverage in `libraries/AP_DroneCAN/tests/test_canard_iface.cpp`.

### Classification & Testing (check all that apply and add your own)

- [ ] Checked by a human programmer
- [ ] Non-functional change
- [ ] No-binary change
- [ ] Infrastructure change (e.g. unit tests, helper scripts)
- [x] Automated test(s) verify changes (e.g. unit test, autotest)
- [ ] Tested manually, description below (e.g. SITL)
- [ ] Tested on hardware
- [ ] Logs attached
- [ ] Logs available on request

Built and ran `tests/test_canard_iface` via Waf SITL (`./waf --targets tests/test_canard_iface && ./build/sitl/tests/test_canard_iface --gtest_repeat=3`): 3/3 tests passed across 3 repeats (0 ms). Also verified syntax compilation under `HAL_BOARD_LINUX` with `HAL_CANFD_SUPPORTED=0`, `HAL_LOGGING_ENABLED=0`, and `HAL_ENABLE_DRONECAN_DRIVERS=0`.

### Description

In `CanardInterface::add_interface(AP_HAL::CANIface *can_iface)`:
1. `ifaces` has size `HAL_NUM_CAN_IFACES`, but the guard checked `num_ifaces > HAL_NUM_CAN_IFACES` instead of `>=`, allowing an out-of-bounds read/write at `ifaces[HAL_NUM_CAN_IFACES]` when the array is already full.
2. `ifaces[num_ifaces] = can_iface;` was executed before calling `can_iface->set_event_handle(&sem_handle)`. If `set_event_handle()` returned `false`, `ifaces[num_ifaces]` stayed non-null while `num_ifaces` was not incremented, permanently blocking subsequent `add_interface()` calls at `if (ifaces[num_ifaces] != nullptr)`.
3. Removed the dead `if (ifaces[num_ifaces] == nullptr)` check immediately following `if (can_iface == nullptr)`.

### AI Assistance Disclosure

This contribution was AI-assisted (root-cause verification, patch drafting, and GoogleTest unit test generation). All code changes, commit messages, and test results were reviewed and verified by a human contributor.
```

### Verification Summary & Caveats

- **Test output**: `./build/sitl/tests/test_canard_iface --gtest_repeat=3` -> `3/3 PASSED` x 3 (`AddInterfaceNullRejected`, `AddInterfaceEventHandleFailureDoesNotPoisonSlot`, `AddInterfaceEnforcesMaxIfacesLimit`; 0 ms). Verified against unpatched `master` (`AP_Canard_iface.cpp`): `AddInterfaceEventHandleFailureDoesNotPoisonSlot` fails deterministically (4 assertion failures).
- **Non-SITL macro checks**: `g++ -fsyntax-only` under `HAL_BOARD_LINUX` with `HAL_CANFD_SUPPORTED=0`, `HAL_LOGGING_ENABLED=0`, `HAL_ENABLE_DRONECAN_DRIVERS=0`, and STM32F4-like 1MB non-CANFD (`HAL_PROGRAM_SIZE_LIMIT_KB=1024`, `HAL_CANFD_SUPPORTED=0`) -> all `RC=0`, 0 warnings.
- **Caveats**:
  - Stock `AP_CANManager::init()` loops `i < HAL_NUM_CAN_IFACES`, so the off-by-one OOB is only hit via direct/repeated calls to the public API, whereas the `set_event_handle()` slot-poisoning bug is directly reachable during multi-interface initialization.
  - Without ASan/UBSan, `AddInterfaceEnforcesMaxIfacesLimit` passes even on unpatched `master` because `uint8_t num_ifaces` sits immediately after `ifaces[HAL_NUM_CAN_IFACES]` in `AP_Canard_iface.h:73-78` and is non-zero (`2`), so the OOB read `if (ifaces[num_ifaces] != nullptr)` accidentally returns `false` before the OOB write. Under ASan/UBSan it is a direct OOB read UB.

---

## 6. `pr/ap-hal-canframe-eq`

- **PR Title**: `AP_HAL: fix CANFrame::operator== for CAN-FD payloads and add unit tests`
- **Commits**:
  - `3679fc1be1` — `AP_HAL: fix CANFrame equality for CAN-FD and add CANFrame unit tests`
  - `7198261b53` — `AP_HAL: fix stack Semaphore UB in test_canframe and expand CANFrame tests`
- **Files**: `libraries/AP_HAL/CANIface.h`, `libraries/AP_HAL/tests/test_canframe.cpp`

### Draft PR Body

```markdown
### Summary

Fix `AP_HAL::CANFrame::operator==` so it compares the decoded CAN-FD payload length (clamped to `MaxDataLen`) and the `canfd` flag, and add `libraries/AP_HAL/tests/test_canframe.cpp`.

### Classification & Testing (check all that apply and add your own)

- [ ] Checked by a human programmer
- [ ] Non-functional change
- [ ] No-binary change
- [ ] Infrastructure change (e.g. unit tests, helper scripts)
- [x] Automated test(s) verify changes (e.g. unit test, autotest)
- [ ] Tested manually, description below (e.g. SITL)
- [ ] Tested on hardware
- [ ] Logs attached
- [ ] Logs available on request

Built and ran `tests/test_canframe` via Waf SITL (`./waf --targets tests/test_canframe && ./build/sitl/tests/test_canframe --gtest_repeat=3`): 5/5 tests passed across 3 repeats (0 ms). Also verified syntax compilation under `HAL_BOARD_LINUX` with `HAL_CANFD_SUPPORTED=0` (and earlier standalone non-CANFD run: 5/5 passed).

### Description

`AP_HAL::CANFrame::operator==` previously executed `memcmp(data, rhs.data, dlc) == 0` and did not check `canfd == rhs.canfd`:
1. For CAN-FD frames (`dlc` 9..15, payload lengths 12..64), `memcmp` compared only the first `dlc` bytes instead of `dlcToDataLength(dlc)` bytes (ignoring bytes 15..63 for DLC 15).
2. On non-CANFD builds (`MaxDataLen == 8`), a malformed `dlc > 8` caused `memcmp` to read past `data[8]`.
3. A classic frame and a CAN-FD frame with identical `id`, `dlc <= 8`, and payload compared equal despite differing `canfd` flags.

`operator==` now short-circuits on `id`, `dlc`, and `canfd` (unconditionally, as `canfd` is an unconditional `CANFrame` member), and compares `data_len < MaxDataLen ? data_len : MaxDataLen` bytes where `data_len = dlcToDataLength(dlc)`.

### AI Assistance Disclosure

This contribution was AI-assisted (root-cause verification, patch drafting, and GoogleTest unit test generation). All code changes, commit messages, and test results were reviewed and verified by a human contributor.
```

### Verification Summary & Caveats

- **Test output**: `./build/sitl/tests/test_canframe --gtest_repeat=3` -> `5/5 PASSED` x 3 (`DlcConversion`, `ConstructorAndEquality`, `FlagsAndSignedId`, `PriorityArbitration`, `CallbackRegistrationAndForwarding`; 0 ms).
- **Non-SITL macro checks**: `g++ -fsyntax-only` on `test_canframe.cpp` under `HAL_BOARD_LINUX` with `HAL_CANFD_SUPPORTED=0` and STM32F4-like 1MB non-CANFD (`HAL_PROGRAM_SIZE_LIMIT_KB=1024`, `HAL_CANFD_SUPPORTED=0`) -> `RC=0`, 0 warnings.
- **Caveats**:
  - **Recommended pre-PR cleanup**: Squash `3679fc1be1` + `7198261b53` (or split cleanly into 1 `CANIface.h` fix commit + 1 `test_canframe.cpp` commit) before opening an upstream PR, because `7198261b53` fixed a stack `Semaphore` UB introduced in `3679fc1be1`'s test file.
  - Modifying `libraries/AP_HAL/CANIface.h` touches a widely included HAL header, triggering broad recompilation and stricter maintainer review.
  - `test_canframe.cpp:205` places `{` on a new line after `class MockCANIface` rather than same-line per `Tools/CodeStyle/astylerc` (`style=linux`).

---

## 7. `fix/dronecan-dna-server-faults`

- **PR Title**: `AP_DroneCAN: fix DNA server fault_node_name termination and DUPLICATE_NODES clearing`
- **Commits**:
  - `4a653277ef` — `AP_DroneCAN: fix DNA server fault name termination and duplicate clearing`
  - `c16db86cb3` — `AP_DroneCAN: add DNA server duplicate node and status tests`
- **Files**: `libraries/AP_DroneCAN/AP_DroneCAN_DNA_Server.cpp`, `libraries/AP_DroneCAN/tests/test_dna_server.cpp`

### Draft PR Body

```markdown
### Summary

Fix an out-of-bounds string read on `fault_node_name` and prevent `NodeStatus` heartbeats from silently clearing `DUPLICATE_NODES` prearm failures in `AP_DroneCAN_DNA_Server`, with regression tests in `libraries/AP_DroneCAN/tests/test_dna_server.cpp`.

### Classification & Testing (check all that apply and add your own)

- [ ] Checked by a human programmer
- [ ] Non-functional change
- [ ] No-binary change
- [ ] Infrastructure change (e.g. unit tests, helper scripts)
- [x] Automated test(s) verify changes (e.g. unit test, autotest)
- [ ] Tested manually, description below (e.g. SITL)
- [ ] Tested on hardware
- [ ] Logs attached
- [ ] Logs available on request

Built and ran `tests/test_dna_server` via Waf SITL (`./waf --targets tests/test_dna_server && ./build/sitl/tests/test_dna_server --gtest_repeat=3`): 4/4 tests passed across 3 repeats (0 ms). Also verified syntax compilation under `HAL_BOARD_LINUX` with `HAL_CANFD_SUPPORTED=0`, `HAL_LOGGING_ENABLED=0`, and `HAL_ENABLE_DRONECAN_DRIVERS=0`.

### Description

1. **Unterminated `fault_node_name` OOB read**: `handleNodeInfo()` executed `memcpy(fault_node_name, rsp.name.data, sizeof(fault_node_name))` into `char fault_node_name[15]`, ignoring `rsp.name.len` and leaving no room for a NUL terminator. For any node name >= 15 bytes (e.g. `org.ardupilot.ap_periph`), `prearm_check()` passed an unterminated string to `snprintf(..., "Duplicate Node %s../%d!", ...)`, reading into adjacent `rcvd_unique_id[16]`. Now copies `MIN(rsp.name.len, sizeof(fault_node_name) - 1)` bytes and NUL-terminates.
2. **`DUPLICATE_NODES` prearm fault silently cleared**: After `handleNodeInfo()` flagged `server_state = DUPLICATE_NODES` for an already-verified node ID, the very next healthy `NodeStatus` evaluated `if (node_healthy == node_verified) { server_state = HEALTHY; }`, silently clearing the prearm failure. Similarly, an unhealthy `NodeStatus` overwrote `DUPLICATE_NODES` with `NODE_STATUS_UNHEALTHY`, which then recovered to `HEALTHY`. Now `handleNodeStatus()` preserves `DUPLICATE_NODES` and only transitions `NODE_STATUS_UNHEALTHY` back to `HEALTHY`.

### AI Assistance Disclosure

This contribution was AI-assisted (root-cause verification, patch drafting, and GoogleTest unit test generation). All code changes, commit messages, and test results were reviewed and verified by a human contributor.
```

### Verification Summary & Caveats

- **Test output**: `./build/sitl/tests/test_dna_server --gtest_repeat=3` -> `4/4 PASSED` x 3 (`SharedPrefix`, `SharedPrefixOverlappingFollowup`, `DuplicateNodeNameTerminationAndPersistence`, `UnhealthyNodeRecoversToHealthy`; 0 ms). Verified against unpatched `master` (`AP_DroneCAN_DNA_Server.cpp`): `DuplicateNodeNameTerminationAndPersistence` fails deterministically (7 assertion failures).
- **Non-SITL macro checks**: `g++ -fsyntax-only` under `HAL_BOARD_LINUX` with `HAL_CANFD_SUPPORTED=0`, `HAL_LOGGING_ENABLED=0`, `HAL_ENABLE_DRONECAN_DRIVERS=0`, and STM32F4-like 1MB non-CANFD (`HAL_PROGRAM_SIZE_LIMIT_KB=1024`, `HAL_CANFD_SUPPORTED=0`) -> all `RC=0`, 0 warnings.
- **Caveats**:
  - Alters prearm failure persistence (`DUPLICATE_NODES` now stays latched until reboot rather than clearing on the next healthy heartbeat). Confirm with DroneCAN maintainers that latching `DUPLICATE_NODES` is the intended safety behavior (matches the original design before `48f1e18161`).
  - `test_dna_server.cpp` places `{` on a new line after `namespace` / `class` rather than same-line per `Tools/CodeStyle/astylerc` (`style=linux`) (matching existing file style).

---

## 8. `fix/slcan-frame-bounds` (Highest CI/Build-System Nuance)

- **PR Title**: `AP_CANManager: fix SLCAN standard RTR parsing and non-CANFD frame bounds`
- **Commits**:
  - `46e662da40` — `AP_CANManager: fix SLCAN standard RTR parsing and non-CANFD frame bounds`
  - `f92bd57e93` — `AP_CANManager: add SLCAN frame parsing and reporting unit tests`
- **Files**: `libraries/AP_CANManager/AP_SLCANIface.cpp`, `libraries/AP_CANManager/AP_SLCANIface.h`, `libraries/AP_CANManager/tests/test_slcan.cpp`, `libraries/AP_CANManager/tests/wscript`

### Draft PR Body

```markdown
### Summary

Fix four frame-handling bugs in `SLCAN::CANIface` (non-CANFD stack buffer overflow on CAN-FD `'D'` commands, inverted standard RTR DLC check, unclamped `reportFrame()` data length, and dead inverted `handle_FDFrameDataExt()`), and add GoogleTest coverage in `libraries/AP_CANManager/tests/test_slcan.cpp`.

### Classification & Testing (check all that apply and add your own)

- [ ] Checked by a human programmer
- [ ] Non-functional change
- [ ] No-binary change
- [ ] Infrastructure change (e.g. unit tests, helper scripts)
- [x] Automated test(s) verify changes (e.g. unit test, autotest)
- [ ] Tested manually, description below (e.g. SITL)
- [ ] Tested on hardware
- [ ] Logs attached
- [ ] Logs available on request

Built and ran `tests/test_slcan` via Waf SITL (`./waf --targets tests/test_slcan && ./build/sitl/tests/test_slcan --gtest_repeat=3`): 4/4 tests passed across 3 repeats (0 ms). Verified via `nm -C` that `SLCAN::CANIface::handle_FrameRTRStd`, `handle_FrameDataStd`, `handle_FrameDataExt`, and `handle_FrameRTRExt` are compiled and linked into `test_slcan`. Also verified syntax compilation under `HAL_BOARD_LINUX` with `HAL_CANFD_SUPPORTED=0` (`AP_CAN_SLCAN_ENABLED=1` and `AP_CAN_SLCAN_ENABLED=0`).

### Description

1. **Non-CANFD stack buffer overflow**: `processCommand()` routed `'D'` commands to `handle_FrameDataExt(cmd, true)` unconditionally even when `!HAL_CANFD_SUPPORTED` (where `CANFrame::data` is 8 bytes), allowing `hex_charpairs_to_uint8s()` to write up to 64 bytes into `f.data[8]`. Now rejects CAN-FD frames when `!HAL_CANFD_SUPPORTED` and bounds `f.dlc` against `MaxDataLen`.
2. **Broken standard RTR parser**: `handle_FrameRTRStd()` checked `if (f.dlc <= AP_HAL::CANFrame::NonFDCANMaxDataLen) { return false; }`, rejecting every valid standard RTR frame (`r0000`..`r7FF8`). Fixed to `>`.
3. **`reportFrame()` clamping**: Clamped data byte loop to `MIN(dlcToDataLength(frame.dlc), MaxDataLen)` so malformed frames received on passthrough cannot read past `frame.data[]` or overflow `buffer[]` on non-CANFD builds.
4. **Dead code removal**: Removed unreachable `else if (cmd[0] == 'D')` branch and inverted `handle_FDFrameDataExt()`.

### AI Assistance Disclosure

This contribution was AI-assisted (root-cause verification, patch drafting, and GoogleTest unit test generation). All code changes, commit messages, and test results were reviewed and verified by a human contributor.
```

### Verification Summary & Caveats (Important — Read Before Opening PR)

- **Re-verification of `AP_CAN_SLCAN_ENABLED` gating**:
  - Confirmed via `build/sitl/compile_commands.json` and `build/sitl/libraries/AP_CANManager/AP_SLCANIface.cpp.1.o` (32.6 KB vs empty 960-byte `AP_SLCANIface.cpp.0.o` in `libap.a`) that on default SITL (`./waf configure --board sitl`), `AP_SLCANIface.cpp` is compiled into `test_slcan` with `-DAP_CAN_SLCAN_ENABLED=1`, and all 4 tests actively execute the real `SLCAN::CANIface` handlers (`4/4 PASSED` x 3). Verified against unpatched `master` (`AP_SLCANIface.cpp`): `StandardRTRFrameParsing` fails deterministically (8 assertion failures). Nothing is gated out on default SITL.
  - **What IS gated out on default SITL**: Because `AP_HAL_Boards.h:347` hard-defines `HAL_CANFD_SUPPORTED 8` whenever `CONFIG_HAL_BOARD == HAL_BOARD_SITL`, `TEST(SLCAN, CANFDExtendedFrameHandling)` executes the `#if HAL_CANFD_SUPPORTED` branch in Waf SITL, **not** the `#else` (`!HAL_CANFD_SUPPORTED`) rejection branch. The `!HAL_CANFD_SUPPORTED` path was syntax-verified under `CONFIG_HAL_BOARD=HAL_BOARD_LINUX` with `-DHAL_CANFD_SUPPORTED=0 -DCANARD_ENABLE_CANFD=0 -DAP_CAN_SLCAN_ENABLED=1` (as well as `AP_CAN_SLCAN_ENABLED=0`, `AP_SERIALMANAGER_REGISTER_ENABLED=0`, and STM32F4-like `HAL_PROGRAM_SIZE_LIMIT_KB=1024`, all `RC=0`), but not executed at runtime under a non-CANFD binary.
- **Build-system caveat in `libraries/AP_CANManager/tests/wscript`**:
  - `wscript` currently checks `if not bld.env.OPTIONS.get('enable_SLCAN', False):` to decide whether to append `../AP_SLCANIface.cpp` and `AP_CAN_SLCAN_ENABLED=1`.
  - Two edge cases to fix or discuss before opening upstream PR:
    1. Confirmed in `Tools/ardupilotwaf/boards.py:24-36` (`build_option_value()`): passing lowercase `--enable-slcan` sets `bld.env.OPTIONS['enable_slcan']`, causing `boards.py` to emit `-DAP_CAN_SLCAN_ENABLED=1` into `libap.a`, while `wscript` checks only `enable_SLCAN` and therefore compiles `AP_SLCANIface.cpp` a second time into `test_slcan` (duplicate-symbol link error).
    2. Configuring on a board where `AP_CAN_SLCAN_ENABLED` defaults to `1` (or via `--define AP_CAN_SLCAN_ENABLED=1`) would likewise hit duplicate symbols if `wscript` appends `../AP_SLCANIface.cpp`.
  - Manual style audit found 0 tab/CRLF/trailing-space/line-length issues in `libraries/AP_CANManager/tests/wscript` (marked `# AP_FLAKE8_CLEAN`) and `test_slcan.cpp`; still run `flake8` in fork CI before opening the PR.
