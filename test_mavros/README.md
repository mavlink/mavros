test\_mavros
============

Tests of MAVROS against a real autopilot that runs as a simulation (SITL).
The unit tests of `mavros` and `mavros_extras` feed plugins with hand-made
MAVLink; the tests here check that the result still talks to a real flight stack.

This package is not released. It is for CI and for testing by hand.


ArduPilot SITL
--------------

ArduPilot publishes its SITL builds for each stable release. They are single
static binaries with a built-in vehicle model, so no simulator is needed.

`apm_sitl` downloads the build pinned in
[`test_mavros/apm_sitl.py`](test_mavros/apm_sitl.py) and runs it:

```sh
ros2 run test_mavros apm_sitl fetch   # download only, prints the paths
ros2 run test_mavros apm_sitl run     # ArduCopter, MAVLink on tcp://localhost:5760
```

Then, in another terminal:

```sh
ros2 launch mavros apm.launch fcu_url:=tcp://localhost:5760
```

  - Every downloaded file is pinned by URL and SHA-256. A file with another
    digest is not kept and not run; the cached copy is checked on every use.
  - Downloads are kept in `~/.cache/mavros/apm_sitl` (`$MAVROS_SITL_CACHE`
    overrides the place).
  - Each run starts in a new empty directory with the default parameters.
  - Only Linux on x86\_64: there are no published builds for other hosts.

To move to another ArduPilot release, see the comment at the pins in `apm_sitl.py`.


Tests
-----

`test/test_apm_copter.py` starts the simulator and `mavros_node`, then:

  - waits for the connection,
  - asks for telemetry streams,
  - pulls all parameters,
  - uploads a mission and reads it back,
  - lists, reads, writes, renames and removes files by MAVLink FTP, also with
    `mav ftp`, and reads the packed parameters file,
  - arms in GUIDED, takes off to 10 m and lands.

It needs the network for the first download, so it is skipped unless asked for:

```sh
MAVROS_TEST_SITL=1 colcon test --packages-select test_mavros
colcon test-result --verbose
```

`MAVROS_TEST_SITL_SPEEDUP` sets how much faster than real time the simulation
runs (default 5).
