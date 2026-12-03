# What the suite checks

Reference for suite maintainers and for disputing a finding. The README covers running the suite and
adding a controller manager.

## Rig

One fixed robot, complex enough to reach most failure combinations. Plugins look up their
configuration in `rig.cpp` by name, so they need no parameters.

```
hardware   arm (sync)       a1 a2 a3   position | velocity   (one mode per joint)
           base (async)     wl wr      velocity
           flipper (sync)   f1         position | velocity   keeps running without power
           imu (async)      imu/yaw    state only

teleop ─► whole_body ─┬─► arm_ik ─┐
                      ├─► wrist ──┴─► arm_vel ─► arm velocity     two writers on arm_vel
nav ──────────────────┼─► diff_drive ─► base_vel ─► base          nav and whole_body compete
                      └─► flipper_pos ─► flipper position
arm_pos ─► arm position          flipper_vel ─► flipper velocity  mode conflicts
jsb ◄ joint positions            monitor (no interfaces)
odom_pub ◄ diff_drive/odom (exported state), imu/yaw
```

- Startup profile: all hardware active, all controllers loaded, active
  `jsb arm_vel arm_ik wrist base_vel diff_drive flipper_pos odom_pub`.
- `CM_FUZZ_ALL_ASYNC=1` makes every component async, with arm in velocity mode and flipper in
  position mode, without a watchdog.
- Joint limits are velocity 10^30 and position ±2^53 (wheels wl and wr are continuous). States start
  at 0. Tokens lie within these limits, so enforcing them changes no token.

## Time bounds

| Bound | Normal | Sanitizer |
|---|---|---|
| control cycle (`rt_blocking`), preemption by other threads excluded | 20 ms | 200 ms |
| switch and shutdown return | switch timeout + 500 ms | switch timeout + 2.5 s |
| controllers on faulted hardware stop updating after a power cut | 400 ms | 2 s |
| inconsistency or unapplied claim while settling | 200 ms | 1 s |
| minimum age of a stale value on async hardware | 5 ms | 50 ms |
| list services and activity topic lag behind the truth | 500 ms | 500 ms |
| CM with `startup` capability brings up the profile | 10 s | 10 s |

## Tokens

Every command a controller writes is a token, a unique integer stored in the double. The truth
records who minted it, in which activation (epoch) and cycle, and for which interface. A chainable
controller derives each command token from the token in its reference and adds itself as a link.

When hardware applies a command, it walks the chain down to the original writer. Every link must be
active, in the activation that minted it, at most `MAX_COMMAND_AGE_CYCLES` (5) old, and routed to the
right interface. NaN means no command and is always allowed.

Async hardware gets two allowances.
- It may apply data latched one cycle earlier, so a writer that stopped in the previous cycle still
  counts (`CM_FUZZ_ASYNC_GRACE_CYCLES`, default 1, use 0 for a CM that holds async hardware before
  its writer stops).
- It runs on its own clock, so a value is stale only if it is also older than 5 ms. Otherwise the
  microsecond cycles of the stepped mode would count the async thread's scheduling delay as age.

The 5 ms exclude run queue wait, so only sleeping, blocking or an old command ages a value.
- Excluded is the wait of the async thread since its last write, mostly its wakeup on a loaded
  machine, and the wait of the control loop in the whole cycle that minted the value, including
  read only cycles and the part before the mint.
- The two waits add up even where they overlap.
- The age is taken at the start of the write, so a preemption between the two is not age.
- Only the fuzz runs cover this per write baseline.

The truth keeps a ring of the last 65536 tokens. A token that dropped out is stale for sync
hardware. For async hardware it ages like the younger token in its slot, a lower bound, so a value
applied once may pass while one applied repeatedly is caught. Its chain is not walked.

## Hardware model

`TraceSystem` behaves like a drive without watchdog.
- A command interface is applied only between a start and a stop of its mode in
  `perform_command_mode_switch`. A stop holds it.
- `prepare` rejects two modes on one joint.
- Reads of inactive hardware are allowed, writes are not.

## Limit probes

Instead of every 16th token a controller writes 10^31 into a hardware command, beyond every limit.
Hardware must apply every command within its joint limits from the robot description, so the probe
may only arrive clamped onto a limit, or below it by a limiter that keeps the position in range
within one cycle. Such a value lies beyond every token and is not traced.

The velocity of an async joint with position limits is not probed. A limiter may predict such a
joint from its last command, so a clamped probe would take it onto its position limit and the
limiter would hold the next commands there. Under `CM_FUZZ_ALL_ASYNC=1` this leaves the arm and
flipper velocity limits to the CM's own tests.

Known blind spot. If a stopped writer's last command was a probe, the inactive writer check cannot
see it applied.

## Rules every CM must follow

These go beyond the rulebook text. The oracle encodes them, the outcome checks only bound
everything else.

- A pause of a running controller longer than 5 cycles requires its hardware to hold.
- Chained mode is set before the user is activated.
- A controller whose update failed is not updated again in the same activation.
- A best effort reader claims the states of every readable component when it starts. It may skip a
  component whose fault is still being handled (a slow on_error, say) or whose call hangs.
- A controller may write no command in its first 3 updates after an activation (`quiet`). The
  hardware must never apply a command of an earlier activation meanwhile, also not through a chain.
- A controller whose on_deactivate returns FAILURE counts as stopped. It is not updated any more,
  its interfaces are released and held, and it is reported inactive or finalized.
- A load is rejected while a callback of the previous instance still runs, for example an abandoned
  on_cleanup (rulebook 2.2.5).
- Inactive hardware is read while an active controller reads its states, but never written.
- A failure may stop at most its active unit, everything connected to the failed controller or
  hardware through controllers that were active before or started by the step.
- FORCE_AUTO may also stop the active unit of what conflicts with the request, controllers claiming
  the same command interfaces or another mode of the same joint. STRICT and AUTO never stop anything
  that was not requested.
- A switch rejected only after its timeout may leave stopped the request, the providers it claims,
  under FORCE_AUTO what conflicts with it, and with them every active user and every active provider
  a stopped controller writes. A rollback cut short at the deadline restores nothing more. A
  rejection never starts anything.
- A hardware recovery changes no controller. The exception is an accepted recovery that brought
  hardware up from not active or faulted, which may start inactive startup controllers as a startup
  switch would. The rig has no protected controller, so a recovery restarting one is not visible.
- Switch and shutdown return in time even if a callback hangs, also while the CM handles a fault
  whose on_deactivate or on_error is slow or hangs. `stall` stops the control loop until the call
  returned, `hold` keeps it inside the read of sync hardware. Cycle time is not checked in such a
  step.
- `prepare` and `perform` may take longer than a cycle (30 ms, like bus traffic). Only read and
  write of sync hardware run on the control loop (rulebook 2.2.1). The loop never waits for any
  other hardware call and skips read and write of a sync component while such a call runs.
- A lifecycle callback may use up nearly the whole switch timeout (`late`, 975 ms of 1 s), so the
  deadline passes in the prepare or perform after it. The switch still returns in time, and nothing
  a rejected or rolled back switch leaves stopped may reach the hardware. A late callback counts as
  a hang for the order checks (rulebook 2.2.5).
- Async hardware may be slow and still progress for 300 ms without any fault firing, so the CM must
  not fault it or stop anything.
  - `slowio`: read and write take 1 ms each
  - `slowio jitter`: up to 5 ms each, random
  - `slowio stall`: every write stalls the owner for 50 ms, half the hang threshold
  - `slowio long_stall`: 80 ms, just below the hang threshold
- Async hardware may hang in read or write (`hang`, 2.5 s). A hanging write sends nothing. The CM
  may fault it and stop what uses it, as on an error.

## Power cut

A power cut is the hard e-stop of rulebook section 5. The CM sees it only as hardware faults.
- It cuts the whole rig at once. arm, base and imu return OK for two more transfers and ERROR from
  the third on, like a bus driver tolerating a few failed transfers.
- flipper keeps running, so everything on it, new activations included, must keep working.
- Controllers on faulting hardware must stop being updated within the power cut bound, also for a
  cut during a switch, except at cycle 0 of a switch that stalls or holds the loop. For a controller
  inside a hung or late lifecycle callback the bound starts when that callback returns.
- No fault ever unloads a controller. Lifecycle may lag behind a slow callback of another
  controller.
- Once a transfer returned ERROR, the consistency check requires its controllers inactive. The
  `power_cut` check requires it too, but only after a waited cut.

Restoring power runs the recovery sequence of `hector_controller_spawner` through the adapter once
the faults settled.
1. `recover_hardware` for every component reported neither active nor finalized.
2. One AUTO switch for the startup controllers not reported active, STRICT for a CM without AUTO.

Each call is checked as its own step. Afterwards every hardware that is not finalized must be
active. There are no retries, so a rejection the AUTO rules allow leaves the startup set incomplete.

## Invalid descriptions

A robot description in which two components export the same interface must be rejected as a whole
and must never crash the CM. `<Name>Acceptance.duplicate_interfaces_rejected_{stepped,threaded}`
create the CM with it in a child process. A crash, an exception or a failed shutdown is a gate.

## Events

The plugins detect events when they happen (category `event:<kind>`).

| Kind | Meaning |
|---|---|
| `inactive_writer` | a command, reference or exported state from an inactive or restarted controller is applied or read |
| `stale_value` | a value older than 5 cycles is applied |
| `unknown_value`, `misrouted_value` | garbage in an interface, or a token minted for another interface |
| `limit_exceeded` | hardware applies a command outside its joint limits |
| `torn_command` | one write applies commands of one activation of a controller from different updates |
| `mode_conflict` | perform left two modes active on one joint |
| `io_while_inactive`, `io_after_fault` | write to inactive hardware, or read and write after a returned error before a lifecycle transition |
| `concurrent_hardware_call`, `concurrent_controller_call` | two threads inside one plugin at once |
| `update_while_inactive`, `update_after_failure`, `missing_interfaces` | update of an inactive or failed controller, or with the wrong interfaces |
| `activated_before_provider`, `activated_on_unchained_provider`, `activated_on_inactive_hardware` | activation order |
| `provider_stopped_under_user` | deactivation order. A user hanging in an injected callback is out of the running set, so its providers may stop |
| `shared_command_interface` | activated while another active controller claims one of its command or reference interfaces or another mode of a joint it commands. One hanging in an injected callback is out of the running set, one whose update failed is not, since it may still write in on_deactivate |
| `events_lost` | more events in one step than the truth holds, later checks may miss some |

## Settled checks

After every step the harness waits until no injected hang sleeps in a callback. Then it cycles until
all of the following hold.
- The truth (lifecycle states, chained modes, faults, applied interfaces) was unchanged for 10 ms.
- No hardware is faulted, no failed controller is active, no lifecycle or mode switch callback runs.
- The consistency checks pass and the hardware applies every claimed interface `liveness` checks.

The wait is bounded by the longest hang, so an inconsistency between two teardown steps or a mode
switch one step after an activation is waited out up to the consistency lag bound. Settling that is
still busy after the longest hang plus 1 s is a `settle` finding naming what kept it busy.

Then these checks run.
- `consistency`: one claimer per command interface, active providers, chained mode equals "has an
  active writer", usable hardware, no failed controller or hardware still active, no hardware
  applying an interface without an active claimer.
- `liveness`: over the last 10 cycles, extended by up to 100 ms for async hardware, every active
  hardware was read and written, every inactive hardware read by an active controller was read,
  every controller active in one activation throughout was updated, and every claimed interface
  whose chain reaches an active writer was applied with a command. A provider that lost the writer
  of a reference may hold that output or write nothing. Hangs, stalls and holds end before this
  window, so none of them excuses a controller that is not updated.
- `status`: the list services equal the truth within the lag bound, nothing is reported in a
  transition, and every report sampled during the step shows a state the truth passed through.
- `activity`: the same for the activity topic.
- `outcome`: the step lies within the bounds of its semantics, see `oracle_steps.cpp`.
  - A rejection changes nothing beyond what fired faults excuse.
  - Nothing is reactivated because of a fault. With `restart_readers_after_fault` a startup
    controller that only reads best effort states, like a joint state broadcaster, may start again
    after a hardware fault stopped it, also during a later step.
  - Hardware changes only where a fault hit or the step targets it.
  - A restart (`+x -x`) must change the epoch.
  - The oracle predicts no answer. Only `expect=accept|reject` in scripts is enforced. The acceptance
    scripts require valid requests of every strictness to be accepted, and the accept ratio in the
    run statistics shows a CM that rejects too much.
- `power_cut`, `power_recovery`, `timeout`, `rt_blocking`, `rt_allocation` (operator new inside the
  control cycle, not available under sanitizers), `shutdown` (nothing active, nothing applied),
  `hang`, `exception` (also of the final shutdown), `setup` (exactly the startup profile), `settle`.

Only faults that fired and made their call fail or hang excuse anything: error, failure,
deactivate, throw, hang and late. A delay or a quiet activation excuses nothing. A hanging
on_activate gives up with FAILURE, so no plugin becomes active after the CM gave up on it.

## Tiers

| Tier | Checks | Counts |
|---|---|---|
| gate | `consistency`, `shutdown`, `power_cut`, `exception`, `hang`, sanitizer reports and every `event:` except `stale_value`, `torn_command`, `activated_on_unchained_provider` and `events_lost` | right away |
| provisional | everything else | unless the referee rules it a suite bug |

Gates cover safety. Nothing of an inactive controller reaches hardware, chains are never
inconsistent, nothing crashes and errors are handled. `shared_command_interface` is a gate because
two writers on one interface are unsafe. On upstream's CM this holds only for runs that skip the
setup events, since a plain legacy fuzz run never gets past setup.

Provisional checks depend on oracle bounds or time limits that may themselves be wrong. Dispute such
a finding with the referee instead of working around it (rulebook section 7).

A gate that does not reproduce still counts if its step settled. A report matching the truth does
not prove that, because a CM may publish after each internal step. Show instead that the flagged
state is one teardown step short of the final one.

## Shrinking

A failing fuzz script is shrunk to one that still fails with the same tier, category, phase and
message, ignoring numbers and the entries of name lists. The shrinker drops steps, then faults,
stalls, holds, power cuts, `nowait` and single controllers of the remaining steps. A candidate counts
as failing if one of two runs fails.

## Running details

- In the stepped mode the harness cycles only while an operation runs, as fast as possible. In the
  threaded mode a thread cycles every millisecond like a real control loop.
- Every script test records what it exercised as gtest XML properties. These are accepted and
  rejected answers per step kind, armed and taken faults per hook and fault (delays included),
  steps with power cut, settling that hit its deadline and the longest checked cycle.
- A hang that never ends aborts the process after 30 s, because its thread still references the
  CM. The log names the step. The remaining seeds of that process did not run.

Sharded long run, one domain ID per shard.

```bash
for shard in 0 1 2 3 4 5 6 7; do
  ROS_DOMAIN_ID=$((BASE_DOMAIN + shard)) CM_FUZZ_SEED=$((shard * 1250)) CM_FUZZ_SEEDS=1250 \
    CM_FUZZ_THREADED_SEEDS=0 CM_FUZZ_SHRINK=0 \
    ./build/<package>/<test> --gtest_filter='*Fuzz.stepped*' > fuzz_$shard.log 2>&1 &
done
wait
```

## Sanitizers

Use `-fsanitize=address -fno-omit-frame-pointer -O1 -g` or
`-fsanitize=thread -fno-omit-frame-pointer -O2 -g` as `CMAKE_CXX_FLAGS`, with separate build and
install bases.

The suite itself is TSan clean, so every report is in the CM or its dependencies. A rare stall
inside the sanitizer runtime can exceed the cycle bound, so a single `rt_blocking` under a sanitizer
that does not replay is not a CM finding.

## Legacy baseline

When the suite was added on 2026-11-02, every acceptance and fuzz test failed on the existing
ros2_control CM.
- prepare and perform ran concurrently with read and write of the same hardware
- users were activated before their providers and deactivated after them on errors
- joint limits allocated in every update
- commands of stopped, restarted or paused controllers kept being applied, also through a provider
- async hardware wrote after a failed read
- shutdown did not stop the hardware
- AUTO stopped the users of a deactivated controller instead of rejecting
- a switch could not return while the control loop stalled

The legacy adapter declares neither AUTO nor FORCE_AUTO, because upstream answers both with
BEST_EFFORT. Its runs skip those modes, and the power recovery uses a STRICT switch.
