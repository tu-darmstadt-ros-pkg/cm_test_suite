# Controller manager test suite

Finds bugs in a ros2_control controller manager (CM). Works with upstream's CM and with custom CMs
that meet the [requirements](#requirements-on-the-cm).

The suite gives the CM a test robot made of mock hardware and controller plugins. It then loads,
switches and unloads controllers, injects faults and cuts power, and checks for things like:
- a command from an inactive controller reaching the hardware
- two controllers writing the same interface
- a controller activated before the controller it depends on
- crashes, hangs and slow control cycles

Every check is described in [doc/checks.md](doc/checks.md). `cm_test_suite_legacy` runs the suite
against upstream's CM and is the reference adapter.

## Requirements on the CM

Your CM does not need upstream's API. You write a small adapter (`CmUnderTest`) that maps the
suite's calls onto your CM. The CM must
- load standard ros2_control plugins through pluginlib (`SystemInterface`, `ControllerInterface`,
  `ChainableControllerInterface`) from a URDF robot description
- support controller chaining
- run in the test process, with one read, update and write callable per control cycle
- load, configure, clean up, unload and switch controllers with STRICT strictness
- report controller and hardware states

Optional capabilities enable more tests: AUTO and FORCE_AUTO switches, bringing up the startup
controllers itself, and recovering faulted hardware (needed for power cuts).

## Writing an adapter

Implement `cm_test_suite::CmUnderTest` from `cm_under_test.hpp` and register it in your test's
`main`.

```cmake
ament_add_gtest_executable(test_my_cm test/test_my_cm.cpp SKIP_LINKING_MAIN_LIBRARIES)
target_link_libraries(test_my_cm cm_test_suite::cm_test_suite my_cm::my_cm)
```

```cpp
int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  cm_test_suite::Capabilities capabilities;
  capabilities.auto_switch = capabilities.force_auto_switch = true;
  capabilities.startup = capabilities.recover_hardware = true;
  cm_test_suite::register_suite(
    "MyCm", capabilities,
    [](const cm_test_suite::CmConfig & config) { return std::make_unique<MyCm>(config); });
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
```

What the adapter must do:
- **Construction.** Create the CM from `CmConfig::robot_description` and bring every hardware
  component up to active. The harness never activates hardware. A description with duplicate
  interfaces must make the constructor throw or leave every component unconfigured.
- **`cycle()`** runs read, update and write once with a fixed period (the legacy adapter advances
  time by 10 ms). Only one thread calls it at a time. Allocating inside it is reported, since
  linking `cm_test_suite` replaces `operator new`.
- **Operations** (`load`, `configure`, `cleanup`, `unload`, `switch_controllers`,
  `recover_hardware`) are called from another thread, block until done and return whether the CM
  accepted. In stepped mode the harness only cycles while an operation runs, so never wait on wall
  clock time alone.
- **`load(name)`** gets only the controller name. Find the plugin with
  `rig::plugin_type(rig::controller(name))`. Controllers need no parameters.
- **`switch_controllers`** must return within `CmConfig::switch_timeout` plus 500 ms, even if a
  controller callback hangs.
- **`reported()`** returns what your list services return, may be called from any thread and lists
  loaded controllers only. Put names shown in a transition state into `transitioning`.
- **`activity()`** returns the state from the last message on your activity topic.
- **`shutdown()`** brings everything down as on process exit, while cycles may still run.
- **Spinning.** Spin your nodes on your own executor thread, as `ros2_control_node` would.

Capabilities you set to `true` must work:
- `startup`: the CM loads and activates `CmConfig::startup` itself within 10 s. Otherwise the
  harness does it through the operations.
- `recover_hardware`: required for power cut tests.
- `restart_readers_after_fault`: a broadcaster like `joint_state_broadcaster` restarts after a
  hardware fault stopped it.

The adapter must use your CM's real services and topics and the CM must not behave differently
under test. Your CM library must not link `cm_test_suite`, only the test executable does.

## Running

```bash
colcon build --packages-select cm_test_suite cm_test_suite_legacy \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
source install/setup.bash
export ROS_DOMAIN_ID=<free domain> ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./build/cm_test_suite_legacy/test_legacy_cm --gtest_filter='Legacy*'
```

`register_suite("MyCm", ...)` creates the gtest suites `MyCmAcceptance`, `MyCmFuzz`, `MyCmReplay`
(with `CM_FUZZ_SCRIPT`) and `MyCmCapabilities` (with `CM_FUZZ_REQUIRE_ALL`). Each test runs in a
stepped mode, where the harness cycles as fast as possible, and a threaded mode with a 1 ms control
loop.

The legacy test is not run by `colcon test` because upstream fails many checks.
`-DCM_TEST_SUITE_LEGACY_TESTS=ON` registers it with ctest.

One process runs its tests sequentially. Parallel runs need separate processes with separate
`ROS_DOMAIN_ID`s. For long runs call the executable directly instead of ctest, and shard seeds over
processes with `CM_FUZZ_SEED` and `CM_FUZZ_SEEDS`.

| Variable | Default | Meaning |
|---|---|---|
| `CM_FUZZ_SEED` | 0 | first seed |
| `CM_FUZZ_SEEDS` | 20 | stepped fuzz seeds |
| `CM_FUZZ_THREADED_SEEDS` | 5 | threaded fuzz seeds |
| `CM_FUZZ_STEPS` | 100 | steps per seed |
| `CM_FUZZ_SHRINK` | 1 | shrink a failing script |
| `CM_FUZZ_SHRINK_SECONDS` | 60 | time budget of one shrink |
| `CM_FUZZ_SKIP` | | comma separated categories to ignore, e.g. `event:stale_value,rt_allocation` or `event` |
| `CM_FUZZ_TIER` | | `gates` reports only gate failures |
| `CM_FUZZ_REQUIRE_ALL` | 0 | `1` fails scripts needing a capability the CM lacks instead of skipping them |
| `CM_FUZZ_SCRIPT` | | replay a script file in both modes |
| `CM_FUZZ_VERBOSE` | | keep ROS logging |
| `CM_FUZZ_ASYNC_GRACE_CYCLES` | 1 | cycles async hardware may apply a stopped writer's command |
| `CM_FUZZ_ALL_ASYNC` | 0 | `1` makes every test robot component async |
| `CM_FUZZ_STATS` | 0 | `1` prints statistics of each script run |

Skipping is for investigation only. For an official result run with nothing skipped, without
`CM_FUZZ_TIER` and with `CM_FUZZ_REQUIRE_ALL=1`.

**Sanitizers.** Build separate ASan and TSan trees of your CM and this suite. TSan needs
`sudo sysctl vm.mmap_rnd_bits=28`. Run with `TSAN_OPTIONS="halt_on_error=0 report_signal_unsafe=0"`
and `ASAN_OPTIONS=detect_leaks=0`.

## Reading a failure

```
[gate] [event:inactive_writer] step 3 'switch strict +teleop -nav': hardware base: value written
by an inactive or restarted controller in wl/velocity concerning nav (cycle 412 to 418, 7 times)
```

Each failure starts with its tier.
- `gate`: a safety violation, such as an inactive controller's command reaching hardware, a crash
  or a hang. Always a CM bug.
- `provisional`: depends on time bounds or expected outcomes that may themselves be wrong. Dispute
  it if you think the suite is wrong.

Then follow the check category, the phase (`setup`, `shutdown` or `step <n>` with its script line)
and the message. A fuzz failure is followed by a shrunk script. Save it and replay it with
`CM_FUZZ_SCRIPT=<file>`.

## Scripts

One step per line, syntax in `script.hpp`. Scripts in `cm_test_suite/scripts/` run as acceptance
tests for every CM. Example:

```
switch strict +teleop -nav fault=hardware:base:write:error@3 expect=accept
```
