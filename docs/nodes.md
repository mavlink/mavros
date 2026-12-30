Nodes and Launch
================

MAVROS is composed of a set of *composable nodes* that can be run either as a
single all-in-one container or loaded individually into a component container.

The Router acts as a MAVLink switch between the external links (FCU, GCS) and
the UAS nodes, which in turn host the plugins that translate MAVLink to ROS 2:

```mermaid
flowchart LR
    subgraph FCUS["FCUs (left link)"]
        FCU1["FCU 1<br/>(autopilot)"]
        FCU2["FCU 2<br/>(autopilot)"]
    end

    subgraph ROUTER["mavros::router::Router"]
        E1["endpoint (UDP/TCP/serial)"]
        E2["endpoint (UDP/TCP/serial)"]
        E3["endpoint (UDP/TCP/serial)"]
        E4["endpoint (UAS bus 1)"]
        E5["endpoint (UAS bus 2)"]
        SW["route / select"]
    end

    subgraph UASES["mavros::uas::UAS (one per vehicle)"]
        UAS1["UAS 1"]
        UAS2["UAS 2"]
    end

    subgraph ROS["Your ROS 2 app"]
        T1["topics / services / params"]
    end

    subgraph GCS["GCS (right link)"]
        GCS1["GCS<br/>(ground station)"]
    end

    FCU1 <-->|MAVLink| E1
    FCU2 <-->|MAVLink| E2
    E3 <-->|MAVLink| GCS1
    E1 --> SW
    E2 --> SW
    E3 --> SW
    SW --> E4
    SW --> E5
    E4 --> UAS1
    E5 --> UAS2
    UAS1 -. plugins .-> T1
    UAS2 -. plugins .-> T1
    GCS1 ~~~ T1
```

- **Router** owns the raw transport endpoints and routes MAVLink messages between
  them. A typical setup has **one GCS and one or several FCUs** (e.g. multiple
  autopilots on the same link), and endpoints can be added/removed at runtime
  (services `~/add_endpoint`, `~/del_endpoint`).
- **UAS** subscribes to a single "UAS link" endpoint on the Router and hosts the
  plugins. You normally run **one UAS per vehicle**, each with its own set of
  plugins; each plugin handles specific MAVLink messages and exposes the
  corresponding ROS 2 topics, services and parameters.

Composite nodes
---------------

!!! tip "See also"
    [ROS 2 node composition](https://docs.ros.org/en/lyrical/Concepts/Intermediate/About-Composition.html)

### mavros::router::Router

This is the router node required to support connections to FCU(s), GCS(es) and
UAS nodes. The Router allows you to add/remove endpoints on the fly without node
restart.

#### Parameters

- `fcu_urls` (list of strings, default `[]`) - connection URLs for flight
  controllers, e.g. `["udp://0.0.0.0:14540@"]`.
- `gcs_urls` (list of strings, default `[]`) - connection URLs for ground
  stations, e.g. `["udp://127.0.0.1:14555@"]`.
- `uas_urls` (list of strings, default `[]`) - UAS link URLs, one per UAS/
  vehicle, e.g. `["/uas1", "/uas2"]`.
- `signing_key` (string, default `""`) - path to a file with a MAVLink v2
  signing key (32 bytes as 64 hex characters), used by links that do not set
  `signing_key` in their URL. Never put the key itself in a parameter.
- `signing_link_id` (int, default `0`) - MAVLink v2 signing link id (0..255)
  for links that do not set `signing_link_id` in their URL.
- `accept_unsigned` (bool, default `false`) - accept valid-CRC unsigned frames
  on signing links that do not set `accept_unsigned` in their URL. Wrong
  signatures are rejected even when this is true.
- `rt_sched_fifo_priority` (int, default `0`, read-only) - `SCHED_FIFO` priority
  (1..99) for the router io thread (`router-io`). `0` keeps the default
  scheduler. See [Real-time scheduling](#real-time-scheduling).
- `stale_remote_period` (double, default `60.0`, read-only) - period in seconds
  of the sweep that forgets remote systems. A system that stays silent for one
  to two periods is no longer a routing target. A UDP sender with no system
  left is dropped at the sweep after that.
- `max_remotes_per_peer` (int, default `1024`, read-only) - how many remote
  addresses (systems and their components) the router learns from one peer
  of an endpoint. Messages from further ones are still routed.

#### Services

- `~/add_endpoint` [type: [mavros_msgs::srv::EndpointAdd](https://docs.ros.org/en/rolling/p/mavros_msgs/srv/EndpointAdd.html)] - add a runtime endpoint
  without restarting the node.
- `~/del_endpoint` [type: [mavros_msgs::srv::EndpointDel](https://docs.ros.org/en/rolling/p/mavros_msgs/srv/EndpointDel.html)] - remove a runtime endpoint.

#### Topics

- `mavlink_source` / `mavlink_sink` - raw MAVLink frames ([mavros_msgs::msg::Mavlink](https://docs.ros.org/en/rolling/p/mavros_msgs/msg/Mavlink.html))
  used to connect to each UAS node over the UAS bus.

#### Diagnostics

The Router exposes a `MAVROS Router` diagnostic task with the routed/sent/dropped
message counters.
Each endpoint has a task of its own with the link counters, the remote systems
heard there and its peers. A client link that is not connected reports
`not connected`.

#### Message routing

The Router forwards MAVLink between endpoints with these rules:

1. FCU broadcast → GCS, UAS, but not to any other FCU.
2. FCU targeted system/component → GCS/UAS endpoint with matching address.
3. FCU targeted system → delivered to every GCS/UAS endpoint that has matched that system id, regardless of component.
4. GCS broadcast → FCU, UAS.
5. GCS targeted → FCU/UAS with matching address.
6. UAS broadcast → FCU, GCS.
7. UAS targeted → FCU/GCS.

A targeted message is only sent to a destination the Router has heard from,
as the MAVLink routing rules require:

- target system and component known → the endpoints (and peers) that
  component was heard on;
- component not known, system known → the endpoints the system was heard on;
- system not known → the message is dropped and counted in
  `Messages dropped`. It is not turned into a broadcast.

A device that stays silent until it is spoken to still gets every broadcast
(heartbeats included) on a link with a fixed remote, and is learned from its
first answer.

An endpoint can have several peers behind it: the clients of a TCP or WebSocket
server, the remotes of a UDP socket. A targeted message goes only to the peer
the target was heard from, a broadcast to all of them. Messages are never sent
back to the endpoint they came from, so peers of one endpoint do not hear each
other. See [Connection URLs](connection_urls.md#peers).

Signed endpoints authenticate and re-sign frames according to
[MAVLink v2 signing](connection_urls.md#mavlink-v2-signing). URL options override
the Router's `signing_key`, `signing_link_id` and `accept_unsigned` defaults field
by field. Frames with a bad signature are dropped and not routed; frames with a
bad CRC are dropped on signed links and never re-signed for a signed destination
link.

### mavros::uas::UAS

This node is a plugin container which manages all the protocol plugins. Each
plugin is a subnode of this node.

Plugin nodes keep their own name (`imu`, `sys`, ...) even when the process is
renamed with `__node`, and are placed in the launch namespace when there is one:
`namespace:=uas1` gives `/uas1/imu/data` next to the UAS node `/uas1/mavros`,
while the default empty namespace gives `/mavros/imu/data`. The `/**/<plugin>:`
sections of the parameter file apply to them as usual.

Plugin nodes run with intra-process communication enabled. rclcpp allows only
keep-last history (and, on humble, volatile durability) on intra-process
publishers and subscriptions, so an out-of-tree plugin that needs `KeepAll` or
`transient_local` must opt that entity out with
`mavros::NonIntraProcessPublisherOptions()` /
`mavros::NonIntraProcessSubscriptionOptions()` from `mavros/qos.hpp`; creating
it with plain options throws `std::invalid_argument` during plugin construction.

#### Parameters

- `uas_url` (string, default `/uas1`) - UAS link URL used to connect to the Router.
- `fcu_protocol` (string, default `v2.0`) - MAVLink protocol version.
- `system_id` (int, default `1`) - MAVLink system id of this UAS.
- `component_id` (int, default `191`) - MAVLink component id of this UAS
  (`MAV_COMP_ID_ONBOARD_COMPUTER`).
- `target_system_id` (int, default `1`) - MAVLink system id of the FCU.
- `target_component_id` (int, default `1`) - MAVLink component id of the FCU.
- `plugin_allowlist` (list of strings) - only load plugins matching these patterns.
- `plugin_denylist` (list of strings) - do not load plugins matching these patterns.
- `base_link_frame_id` (string, default `base_link`) - body-fixed tf frame.
- `odom_frame_id` (string, default `odom`) - odometry tf frame.
- `map_frame_id` (string, default `map`) - world-fixed tf frame.
- `tf.static_only` (bool, default `false`, read-only) - fill the tf2 buffer
  only from `/tf_static`, through a subscription of the UAS node instead of a
  tf2 listener: no `/tf` subscription and no listener node or thread. Enough
  for the odometry plugin with the default frame ids, which needs only static
  transforms the UAS publishes. Plugins listening to tf (`fake_gps`,
  `landing_target`, `vision_pose_estimate`) then get only static transforms.
  The subscription is served by the executor that spins the UAS node: a
  `tf2_buffer` lookup with a timeout in a callback of the UAS node (e.g. a
  MAVLink message handler) blocks it, and with a single-threaded executor
  waits the whole timeout. In-tree plugins do no such lookups. Being a
  subscription of the UAS node, it also follows the UAS node's remap rules
  (e.g. `mavros:/tf_static:=...`), which the listener's own node ignores;
  it allows the same QoS overrides as the listener (depth, history,
  reliability).
- `rt_sched_fifo_priority` (int, default `0`, read-only) - `SCHED_FIFO` priority
  (1..99) for the UAS plugin executor threads (`uas-exec/*`). `0` keeps the
  default scheduler. See [Real-time scheduling](#real-time-scheduling).

#### Topics

- `mavlink_sink` / `mavlink_source` - raw MAVLink frames ([mavros_msgs::msg::Mavlink](https://docs.ros.org/en/rolling/p/mavros_msgs/msg/Mavlink.html))
  connecting this UAS to the Router's UAS bus.

#### Diagnostics

The UAS exposes a `MAVROS UAS` diagnostic task (hardware id `uas://<uas_url>`).

#### Plugin loading

Plugins are loaded via `pluginlib`. If `plugin_allowlist` is non-empty, `*` is
added to `plugin_denylist` unless it is already present, so only allowlisted
plugins are loaded. Loading decisions are made at startup; unmatched patterns are
reported with a warning.

Programs
--------

### mavros_node -- all-in-one container

That is a preconfigured composite node container, which provides similar
parameters as the ROS1 `mavros_node`. That container loads the Router, the UAS
and configures them to work together (sets `uas_link`, etc.).

This is the main node. You can disable the GCS proxy by setting an empty URL.

    ros2 run mavros mavros_node --ros-args --params-file params.yaml

`fcu_url` and `gcs_url` accept [MAVLink v2 signing](connection_urls.md#mavlink-v2-signing)
URL options. `mavros_node` also accepts `signing_key`, `signing_link_id` and
`accept_unsigned` parameters and passes them to the Router as defaults.

Executors
---------

!!! tip "See also"
    [ROS 2 executors](https://docs.ros.org/en/lyrical/Concepts/Intermediate/About-Executors.html)

MAVROS builds its executors via a factory that honors two environment variables:

  - `MAVROS_EXECUTOR_TYPE` - executor used by both the `mavros_node` container and
    the UAS plugin executor:
      - `mt` (default) - `rclcpp::executors::MultiThreadedExecutor`
      - `events` (alias `cbg`) - the Callback Group Events executor
        ([Concept docs](https://docs.ros.org/en/lyrical/Concepts/Intermediate/About-Executors.html#the-callback-group-events-executor),
        [`rclcpp::executors::EventsCBGExecutor`](https://docs.ros.org/en/rolling/p/rclcpp/generated/classrclcpp_1_1executors_1_1EventsCBGExecutor.html)),
        available on Lyrical+, Kilted (rclcpp >= 29.5.9) and Jazzy
        (rclcpp >= 28.1.20). With an older rclcpp the request is ignored with a
        warning and `MultiThreadedExecutor` is used.
  - `MAVROS_UAS_EXECUTOR_THREADS` - number of threads for the UAS plugin
    executor (default: clamped hardware concurrency, min 2 max 4; must be
    >= 2 if set).

Example, running `mavros_node` with the events executor:

    MAVROS_EXECUTOR_TYPE=events ros2 run mavros mavros_node

When MAVROS is used as composable nodes inside a component container, the
container's executor is chosen with the container's own `--executor-type`
argument instead; see the composable launch below.

Real-time scheduling
--------------------

The MAVLink receive and dispatch threads can optionally run under `SCHED_FIFO`:
the router io thread (`router-io`), the `mavros_node` executor and the UAS
plugin executor (`uas-exec/*`). Executor worker threads inherit the policy of
the thread that calls `spin()`, so no extra threads are created.

  - `rt_sched_fifo_priority` (int, default `0`) - `SCHED_FIFO` priority, 1..99 on
    Linux. `0` changes nothing and logs nothing. On the Router and the UAS the
    parameter is read-only, because the threads start before a parameter could
    be changed at run time.

`mavros_node` reads its own `rt_sched_fifo_priority` and, when it is non-zero,
passes it to the Router and the UAS as a parameter override. That value takes
precedence over a value given for `mavros_router` or `mavros` in a params file.
With `0` on `mavros_node` the Router and the UAS use their own parameter values.

Switching to a real-time policy needs `CAP_SYS_NICE` or an `RLIMIT_RTPRIO`
(`ulimit -r`) at least as high as the chosen priority. Otherwise a warning with
the error is logged for each thread and the default policy is kept.

!!! warning
    Leave this at `0` unless you have profiled your system. These threads call
    into rclcpp and the DDS middleware, whose own threads stay `SCHED_OTHER`, so
    a real-time thread can block on a lock held by a starved normal-priority
    thread (priority inversion). Real-time threads also take CPU away from
    everything else on the machine: on a constrained two-CPU test box MAVROS
    CPU usage went from 26% to 53% while FCU-to-topic p99 latency dropped from
    about 10 ms to about 4 ms.

Example, priority 10 for all MAVROS threads:

    ros2 run mavros mavros_node --ros-args -p fcu_url:=udp://:14540@ -p rt_sched_fifo_priority:=10

Launch files
------------

!!! tip "See also"
    [ROS 2 launch](https://docs.ros.org/en/lyrical/Concepts/Basic/About-Launch.html)

Launch files are provided for use with common FCUs, in particular
[Pixhawk](https://pixhawk.org/):

  - [px4.launch](https://github.com/mavlink/mavros/blob/ros2/mavros/launch/px4.launch) - for use with the PX4 Autopilot
    (for VTOL, multicopters and planes)
  - [apm.launch](https://github.com/mavlink/mavros/blob/ros2/mavros/launch/apm.launch) - for use with ArduPilot flight stacks
    (e.g. all versions of ArduPlane, ArduCopter, …)
  - [test_compose.launch.py](https://github.com/mavlink/mavros/blob/ros2/mavros/launch/test_compose.launch.py) - loads
    `mavros::router::Router` and one or two `mavros::uas::UAS` nodes as composable
    nodes into a component container.

`test_compose.launch.py` accepts:

  - `fcu_url` (default `udp://0.0.0.0:14540@`) - FCU connection URL
  - `gcs_url` (default `udp://127.0.0.1:14555@`) - GCS connection URL
  - `executor` (default `mt`) - container executor: `mt`, `events`, or `auto`
    (`events` on Lyrical+, `mt` otherwise). The events (Callback Group
    Events) executor support inside a component container is still immature
    upstream (ros2/rclcpp#3186), so the reliable `component_container_mt` is
    the default.

Example:

    ros2 launch mavros test_compose.launch.py fcu_url:=udp://@192.168.60.192:15000 executor:=events

Components can also be loaded/unloaded at runtime against a running container:

    ros2 component load /mavros_container mavros mavros::router::Router
    ros2 component load /mavros_container mavros mavros::uas::UAS
    ros2 component unload /mavros_container <component_uid>

Examples:

    ros2 launch mavros px4.launch
    ros2 launch mavros apm.launch fcu_url:=tcp://localhost gcs_url:=udp://@


Extra nodes (mavros_extras)
---------------------------

In addition to the plugins, `mavros_extras` ships a few standalone nodes.

### terrain_server

A Python ROS 2 node that serves SRTM elevation data to the FCU over the MAVLink
[terrain protocol](https://mavlink.io/en/services/terrain.html). It is the
companion to the `terrain` plugin (see
[terrain plugin](plugins/extras/terrain.md)): the plugin forwards
`TERRAIN_REQUEST` from the FCU to this node, which looks up `.hgt` SRTM tiles and
publishes `TERRAIN_DATA` blocks back.

```shell
ros2 run mavros_extras terrain_server
```

The node publishes `~/terrain/data`, subscribes to `~/terrain/request`, and
offers a `~/terrain/check` service for point elevation queries.

Parameters:

  - `terrain_data_path` (default `""`) - directory for the `.hgt` tile cache;
    empty defaults to `~/.cache/mavros/terrain/<srtm_source>/`.
  - `auto_download` (default `false`) - automatically download missing SRTM
    tiles in background threads.
  - `srtm_data_url` (default `https://terrain.ardupilot.org`) - SRTM tile
    download base URL (use `http://` for Squid/nginx cacheability).
  - `srtm_source` (default `SRTM3`) - SRTM dataset (`SRTM3` = 3 arc-second,
    `SRTM1` = 1 arc-second).
  - `send_rate_hz` (default `5.0`) - rate at which `TERRAIN_DATA` blocks are
    sent to the FCU.
  - `max_cache_tiles` (default `64`) - maximum tiles kept in the in-memory LRU
    cache.
  - `proxy` (default `""`) - HTTP/HTTPS proxy for tile downloads; empty uses
    environment variables.

The same executable also provides tile-cache management CLI subcommands:

```shell
ros2 run mavros_extras terrain_server preload LAT1 LON1 LAT2 LON2
ros2 run mavros_extras terrain_server update
ros2 run mavros_extras terrain_server validate
```

### servo_state_publisher

A composable C++ node (class `mavros::extras::ServoStatePublisher`) that converts
`mavros_msgs/RCOut` PWM channel values into `sensor_msgs/JointState`, mapping RC
channels to URDF joints. It is useful to bind a URDF model to real servos.

```shell
ros2 run mavros_extras servo_state_publisher
```

It can also be loaded into a component container:

```shell
ros2 component load <container> mavros_extras mavros::extras::ServoStatePublisher
```

It subscribes to:

  - `robot_description` - the URDF model (as published by `robot_state_publisher`).
  - `rc_out` - PWM output (`mavros_msgs/RCOut`).

And publishes `joint_states` (`sensor_msgs/JointState`).

Configuration is given in a single `config` parameter (a YAML mapping of joint
name to RC channel settings). See the example below and the shipped
[servo\_state\_publisher.yaml](https://github.com/mavlink/mavros/blob/ros2/mavros_extras/launch/servo_state_publisher.yaml):

```yaml
aileron:
  rc_channel: 1
  rc_min: 1000    # from RCx_MIN/MAX/TRIM
  rc_max: 2000
  rc_trim: 1500
throttle:
  rc_channel: 3
  rc_rev: true    # reverse direction
```

Each servo entry supports:

  - `rc_channel` (required) - RC channel number (1-based).
  - `rc_min` / `rc_max` (defaults `1000` / `2000`) - PWM range.
  - `rc_trim` (default midpoint of `rc_min`/`rc_max`) - center PWM.
  - `rc_dz` (default `0`) - dead zone around trim.
  - `rc_rev` (default `false`) - reverse channel direction.

The URDF joint must exist and define `<limit>`.