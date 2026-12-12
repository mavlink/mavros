# Changelog for package mavros

## 2.18.0 (2026-12-12)

- Merge pull request
  [\#2423](https://github.com/mavlink/mavros/issues/2423) from
  mavlink/esc-info-temperature extras: esc_status: publish ESC_INFO
  temperature in degC

- mavros: test: do not copy the capture to read its size
  TopicCapture::wait_for() copied every captured message on each poll
  just to count them. With mavros_msgs/ESCInfo that copy also made GCC
  15 report -Wfree-nonheap-object. Co-Authored-By: Claude Fable 5.2
  \<noreply@anthropic.com\>

- Merge pull request
  [\#2422](https://github.com/mavlink/mavros/issues/2422) from
  xia-chao/fix/param-scientific-notation mavros: accept scientific
  notation in parameter files

- mavros: parse scientific notation in parameter files QGroundControl
  writes small floats in scientific notation, e.g. 1e-06. Parse integers
  first, fall back to float for other values.

- Merge pull request
  [\#2420](https://github.com/mavlink/mavros/issues/2420) from
  mavlink/mavconn-txq-drop-oldest libmavconn: drop the oldest message
  when the send queue is full

- router: show messages dropped from a full send queue in diagnostics
  Co-Authored-By: Claude Fable 5.2 \<noreply@anthropic.com\>

- Merge pull request
  [\#2418](https://github.com/mavlink/mavros/issues/2418) from
  mavlink/cog-check msgs, sys_status: sync with pymavlink 2.4.50,
  extended sensor status, cog check in CI

- sys_status: report extended sensor status When the FCU sets
  MAV_SYS_STATUS_EXTENSION_USED, read the extended bit-fields: publish
  them in SysStatus, list the enabled extended sensors (recovery system,
  leak detection) in the System diagnostic, and count an unhealthy one
  as a sensor failure. Without the flag the extended fields are ignored
  in diagnostics. Co-Authored-By: Claude Fable 5.2
  \<noreply@anthropic.com\>

- sys_status: do not report EXTENSION_USED as a sensor
  MAV_SYS_STATUS_EXTENSION_USED only says that the extended sensor
  status bit-field is in use; it is not a sensor with a health state.
  Skip it in the generated list instead of shortening its description.
  Co-Authored-By: Claude Fable 5.2 \<noreply@anthropic.com\>

- sys_status: keep the generated EXTENSION_USED flag line within 100
  columns The new MAV_SYS_STATUS_EXTENSION_USED description is 117
  characters and failed cpplint line_length. Drop a long trailing
  parenthesised remark from generated sensor names. Co-Authored-By:
  Claude Fable 5.2 \<noreply@anthropic.com\>

- mavros: shorten MAV_TYPE descriptions at the first phrase end The old
  rule cut at the first '-' anywhere in the description, then ',', '/'
  and '.', so "Two-rotor VTOL ..." became "Two", "A generic four-legged
  ground vehicle" became "A generic four", and URLs were cut at
  "https:". Cut at the end of the first sentence or before a trailing
  remark instead; a dash or dot inside a word no longer ends the phrase.
  Co-Authored-By: Claude Fable 5.2 \<noreply@anthropic.com\>

- msgs, mavros: regenerate cog output with pymavlink 2.4.50 The
  generated regions were last produced with pymavlink 2.4.49, while
  tools/uv.lock pins 2.4.50. Additive sync with the MAVLink definitions:
  new MAV_CMD constants in CommandCode.msg, new Tunnel payload types,
  new MAV_TYPE and MAV_COMPONENT names, the EXTENSION_USED sensor flag,
  and updated descriptions. Co-Authored-By: Claude Fable 5.2
  \<noreply@anthropic.com\>

- Merge pull request
  [\#2415](https://github.com/mavlink/mavros/issues/2415) from
  xia-chao/setpoint-attitude-body-rate setpoint_attitude: fix body rate
  transform

- Merge pull request
  [\#2416](https://github.com/mavlink/mavros/issues/2416) from
  mavlink/docs-consistency docs: stale links and connection URL examples

- mavros: fix setpoint_attitude body rate frame Convert the ~/cmd_vel
  angular velocity from base_link to the aircraft frame so roll and
  pitch rates are not swapped.

- docs: fix stale links, libmavconn README after the peers change

  \- Links to files on GitHub pointed at the master (ROS 1) branch; one
  of them, test_compose.launch.py, does not exist there.

  \- Dead or moved sites: ardupilot.com, dev.ardupilot.com, pixhawk.org
  SITL page, Eigen, cog.

  - Package website links: ROS wiki to the current documentation.

  \- libmavconn README: the shared io example used asio::io_service,
  which the API no longer takes; wss-l lists verify=; pointer to the
  options.

  \- Installation: the same distro in the example as in the links.
  Co-Authored-By: Claude Fable 5.2 \<noreply@anthropic.com\>

- Merge pull request
  [\#2413](https://github.com/mavlink/mavros/issues/2413) from
  mavlink/mavconn-peers libmavconn, router: peers, TCP reconnect,
  WebSocket and TLS links

- libmavconn: send without the queue when nothing is waiting Sending a
  message used to mean a queue node, a handler posted to the io thread,
  an asynchronous send and its completion handler, with the link mutex
  taken three times. On the router io thread that was about 0.8 us of
  user time per message and target, more than parsing and routing
  together. UDP, TCP and plain WebSocket links now write to the socket
  right in the caller's thread, with one system call, when nothing is
  queued. The queue is left for a full socket buffer, UDP batching and
  TLS. UDP receive waits for the socket to become readable and then
  takes up to 32 datagrams, instead of a trip through the reactor for
  each. New mavros-router-forward-benchmark: UDP in, route, UDP out,
  with the CPU time of the io thread per message. before after io thread
  user time, 1 GCS 2.1 us 1.0 us io thread user time, 4 GCS 4.4 us 1.3
  us forwarded messages/s, 1 GCS 330k 560k UDP link, messages/s 600k
  1.74M TCP link, messages/s 978k 1.47M Co-Authored-By: Claude Fable 5.2
  \<noreply@anthropic.com\>

- router: targeted messages only to known destinations, safe link
  replacement From the review of the branch:

  \- Routing follows the MAVLink rules: a targeted message goes to where
  the component was heard, else to where its system was, and nowhere if
  the system is unknown. It used to be broadcast in the last two cases,
  and also when the only match was on the source endpoint.

  \- The link or publisher an endpoint sends through is taken into the
  route index when it is built. open() and close() replace it under a
  mutex and flag the index, so the routing threads no longer read a
  pointer another thread is changing. When an index is replaced, the
  references of all threads to the old one are dropped, which is what
  frees a closed link.

  \- A link opened anew starts its peer ids over: what the peers of the
  old one taught is forgotten.

  \- New read-only parameter max_remotes_per_peer (1024): how many
  remote addresses are learned from one peer.

  \- The index cache keeps index and version together, the message
  counters are on a cache line of their own. Co-Authored-By: Claude
  Fable 5.2 \<noreply@anthropic.com\>

- router: route and learn without locks on the per-message path Routing
  took a shared lock on the index and copied the targets, with their
  reference counts, for every message. Receiving took an exclusive lock
  on the endpoint's address set for every message. The index is
  immutable now and replaced as a whole when something changes. A
  routing thread keeps its own reference and compares a version number,
  so a message costs two loads of read-mostly atomics. The receive path
  checks a small lock-free table of sources already recorded in the
  current sweep epoch before it goes for the lock.
  mavros-router-select-benchmark, one thread: 2.6M -\> 5.1M messages/s.
  Co-Authored-By: Claude Fable 5.2 \<noreply@anthropic.com\>

- libmavconn: peer limits from the URL, inline vector moved from mavros
  The limits on learned UDP remotes (16) and TCP server clients (64)
  were compile-time constants. They are defaults now, and ?max_peers=N
  in the URL changes them. InlineVector moves from mavros to libmavconn,
  which uses it for the destinations of a message, so that sending to a
  few peers does not allocate. mavros/inline_vector.hpp keeps the old
  name working. Co-Authored-By: Claude Fable 5.2
  \<noreply@anthropic.com\>

- Merge pull request
  [\#2409](https://github.com/mavlink/mavros/issues/2409) from
  xia-chao/battery-unknown-values mavros: handle unknown battery values

- router: track remotes per peer and route targeted messages to the peer
  An endpoint may have several peers behind it: the clients of a TCP or
  WebSocket server, the remotes of a UDP socket. The router now
  remembers which peer each remote address (sysid.compid) was heard
  from, and sends a targeted message to that peer only. Before, the link
  sent it to every client, or to whichever UDP remote spoke last.

  - Remote addresses of a peer are forgotten when the peer closes.

  \- A learned UDP peer with no remote address left is dropped after two
  stale sweeps. The sweep period is the new stale_remote_period
  parameter (default 60 s, as before).

  \- Addresses are not learned from frames that failed the checksum or
  the signature check.

  \- A client link that is not connected reports that in diagnostics;
  the endpoint lists its peers. Co-Authored-By: Claude Fable 5.2
  \<noreply@anthropic.com\>

- Merge pull request
  [\#2410](https://github.com/mavlink/mavros/issues/2410) from
  mavlink/setpoint-global-to-local-state setpoint_position: require
  known position state for global_to_local

- Merge pull request
  [\#2408](https://github.com/mavlink/mavros/issues/2408) from
  mavlink/uas-contain-handler-exceptions mavros: contain exceptions from
  plugin message handlers

- setpoint_position: require known position state for global_to_local
  ~/global_to_local converted the target using current_gps and
  current_local_pos whether or not either had ever been received: both
  were uninitialised Eigen vectors, so a target published before the
  first global_position/global or local_position/pose message produced a
  LOCAL_NED setpoint computed from garbage. Keep the state in
  std::optional with the receive time. On every GPS update capture a
  global/local pair; refuse to send while no pair is known, when it is
  older than 2 s, or when the target is not finite. The guard commented
  "only send if current gps is updated" compared the request stamp with
  the previous request stamp (truncated to uint32 ms), never with a GPS
  time. Drop it: the setpoint is now computed from the pair captured at
  the GPS update, so repeated targets between two fixes give the same
  setpoint. Co-Authored-By: Claude Fable 5.2 \<noreply@anthropic.com\>

- mavros: handle unknown battery values Unmeasured current / percentage
  become NaN, battery 0 falls back to the SYS_STATUS voltage, and
  unknown voltage reports No data.

- mavros: contain exceptions from plugin message handlers
  UAS::plugin_route() called every handler without a try/catch, and the
  executor thread spins bare, so an exception thrown while handling a
  message from the link terminated the whole node. Catch per handler,
  log (throttled) and carry on with the remaining handlers.
  UAS::recv_message() asserted on a Mavlink message that fails
  conversion (for example a partial signature block), which throws from
  the subscription callback. Log and drop it instead, as the router
  does. Co-Authored-By: Claude Fable 5.2 \<noreply@anthropic.com\>

- Merge pull request
  [\#2405](https://github.com/mavlink/mavros/issues/2405) from
  xia-chao/setpoint-global-altitude mavros: convert global setpoint
  altitude to MSL

- mavros: document datum conversion for global setpoint Say the altitude
  is WGS84 ellipsoid height, republish the test sample until captured,
  and drop the duplicate geoid skip and unused includes. Co-authored-by:
  Vladimir Ermakov \<vooon341@gmail.com\>

- mavros: convert global setpoint altitude to MSL GeoPoint.altitude is
  WGS84 above the ellipsoid, while SET_POSITION_TARGET_GLOBAL_INT.alt is
  MSL, so add the geoid offset before sending.

- Merge pull request
  [\#2403](https://github.com/mavlink/mavros/issues/2403) from
  xia-chao/home-altitude-msl mavros: fix home position altitude units

- mavros: round home altitude and pin correction direction Use
  std::lround to avoid a one-millimeter truncation bias. Cover the
  correction direction with a threshold below the ellipsoid height.
  Co-authored-by: Vladimir Ermakov \<vooon341@gmail.com\>

- mavros: fix home position altitude units SET_HOME_POSITION.altitude is
  MSL in millimeters; GeoPoint.altitude is WGS84 in meters. Convert the
  geoid offset before scaling.

- Merge pull request
  [\#2392](https://github.com/mavlink/mavros/issues/2392) from
  vishwagw/mission-state waypoint: publish mission state from
  MISSION_CURRENT

- waypoint: publish mission state Publish the MISSION_CURRENT extension
  fields (total, mission_state, mission_mode, mission_id) on the new
  latched ~mission/state topic as mavros_msgs/MissionState, so clients
  can tell a paused or completed mission from an active one. Closes
  [\#2263](https://github.com/mavlink/mavros/issues/2263). The state is
  published after the current-item handling and outside the plugin lock,
  so ~/state never runs ahead of the latched ~/waypoints. MissionBase
  gets a no-op virtual publish_mission_state(), declared after the
  existing virtual methods; only the mission plugin overrides it. Tests
  cover the published fields, the message constants against MAVLink
  MISSION_STATE, an FCU without the extension fields, and a state change
  without a current-item change. The tests that put the current item
  past an empty list complete the pull the plugin starts.
  Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>
  Claude-Session:
  <https://claude.ai/code/session_01G8PHhQPvgtJzWE1sUvEpiE>

- Merge pull request
  [\#2394](https://github.com/mavlink/mavros/issues/2394) from
  xia-chao/position-header-frames fill header frames on lt_marker and
  home position

- landing_target: use the target frame for pose, marker and TF Also
  document the home position map frame and use the standard test licence
  header. Co-authored-by: Vladimir Ermakov \<vooon341@gmail.com\>

- fill header frames on lt_marker and home position Copy the pose header
  to lt_marker and set the map frame on home position so both carry a
  reference frame.

- Merge pull request
  [\#2393](https://github.com/mavlink/mavros/issues/2393) from
  xia-chao/wind-estimation-header-frame fix published frame ids

- mavros: fix published frame ids Use the configured map frame for
  wind_estimation and a valid slash-free frame name for rangefinder.

- Merge pull request
  [\#2391](https://github.com/mavlink/mavros/issues/2391) from
  xia-chao/unknown-covariance-all-zero mavros: zero unknown covariance

- mavros: zero unknown covariance Publish all-zero unknown covariance on
  <span class="title-ref">global_position/~/local</span> and APM
  <span class="title-ref">wind_estimation</span>.
  <span class="title-ref">Imu</span>/\`NavSatFix\` markers stay
  unchanged.

- Merge pull request
  [\#2389](https://github.com/mavlink/mavros/issues/2389) from
  mavlink/test-skip-without-geoid mavros: test: skip UAS tests without
  geoid dataset

- mavros: test: skip UAS tests without geoid dataset UAS loads the
  egm96-5 geoid model on construction and throws when the dataset is
  missing. The dataset is not a package dependency, so on the ROS build
  farm every test which creates a UAS fails in SetUp(). Skip these tests
  from the fixture constructor when the dataset can't be loaded. GitHub
  CI installs the dataset and still runs them. Co-Authored-By: Claude
  Fable 5.2 \<noreply@anthropic.com\>

- Merge pull request
  [\#2385](https://github.com/mavlink/mavros/issues/2385) from
  vishwagw/local-position-cover-enu local_position: test off-diagonal
  covariance terms

- local_position: test off-diagonal covariance terms Cover the x/z,
  vx/vz and ax/az terms of LOCAL_POSITION_NED_COV, which must change
  sign going from NED to ENU, and the twist block with a non-unit
  attitude quaternion. Document that the odometry orientation covariance
  uses world axes while imu ~/data keeps body axes. Co-Authored-By:
  Claude Fable 5.2 \<noreply@anthropic.com\>

- Merge pull request
  [\#2386](https://github.com/mavlink/mavros/issues/2386) from
  xia-chao/fix/covariance-frames local_position: convert covariance to
  published frames

- local_position: move covariance helpers to frame_tf Move
  covariance_block and covariance_is_finite from the plugin to
  frame_tf.hpp and cover them in the frame conversion tests. Make the
  unknown covariance test require all-zero twist and accel blocks, so it
  fails without the NaN check on covariance\[0\]. Co-Authored-By: Claude
  Fable 5.2 \<noreply@anthropic.com\>

- local_position: reuse covariance helpers and handle unknown input Use
  the frame_tf helper, normalise the quaternion, and keep non-finite
  blocks unknown. Cover them in tests. Co-authored-by: Vladimir Ermakov
  \<vooon341@gmail.com\>

- local_position: convert covariance to published frames Rebuild the NED
  9x9 covariance and rotate it to ENU and base_link.

- Merge pull request
  [\#2378](https://github.com/mavlink/mavros/issues/2378) from
  vishwagw/local-position-att-cov local_position: fill orientation and
  angular velocity covariance

- Merge pull request
  [\#2377](https://github.com/mavlink/mavros/issues/2377) from
  xia-chao/fix/ftp-burst-gap ftp: recover duplicate and trailing burst
  packets

- ftp: end a retried burst at the real end of file ArduPilot virtual
  files report an estimated size in the open ACK. A restarted burst
  ending at EOF with no new data is the real end.

- test: add attitude covariance tests test_attitude_covariance covers
  imu and local_position together: FCU covariance in ~/data and on
  ATTITUDE_QUATERNION data, NaN and zero covariance fallback, ~/odom
  orientation block only with ATTITUDE_QUATERNION_COV, and clearing it
  on an unknown covariance. test_frame_conversions covers
  mavlink_to_attitude_covariance(). Co-Authored-By: Claude Opus 5.5
  \<noreply@anthropic.com\> Claude-Session:
  <https://claude.ai/code/session_01G8PHhQPvgtJzWE1sUvEpiE>

- test: share TopicCapture and discovery waits in test_plugin_helpers
  Move the topic capture and DDS discovery wait helpers into
  test_plugin_helpers.hpp so plugin tests stop duplicating them.
  Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>
  Claude-Session:
  <https://claude.ai/code/session_01G8PHhQPvgtJzWE1sUvEpiE>

- local_position: fill orientation covariance from
  ATTITUDE_QUATERNION_COV Resolve the TODO in
  handle_local_position_ned_cov: keep the last valid attitude covariance
  from ATTITUDE_QUATERNION_COV and put it, rotated to the world frame of
  the pose, in the orientation block of ~/odom and ~/pose_cov. Without
  it (PX4 and ArduPilot do not send the message by default) the block
  stays zero as before. MAVLink attitude messages carry no angular
  velocity covariance, so the twist block is unchanged. Co-Authored-By:
  Claude Opus 5.5 \<noreply@anthropic.com\> Claude-Session:
  <https://claude.ai/code/session_01G8PHhQPvgtJzWE1sUvEpiE>

- imu: handle ATTITUDE_QUATERNION_COV Keep the last valid attitude
  covariance from ATTITUDE_QUATERNION_COV and use it for ~/data instead
  of the ~orientation_stdev estimate (aircraft axes rotated to base_link
  for the ENU message). The data published from ATTITUDE and
  ATTITUDE_QUATERNION gets it too; ATTITUDE_QUATERNION_COV itself is
  only published when neither of them is streamed, so a slow
  <span id="cov">COV</span> stream does not lower the ~/data rate.
  frame_tf: add mavlink_to_attitude_covariance(). NaN in element 0, or a
  non-finite or non-positive diagonal, is treated as unknown.
  Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>
  Claude-Session:
  <https://claude.ai/code/session_01G8PHhQPvgtJzWE1sUvEpiE>

- ftp: recover duplicate and trailing burst packets

- Merge pull request
  [\#2371](https://github.com/mavlink/mavros/issues/2371) from
  Abtektas/Abtektas/px4-custom-modes mavros: add missing PX4 custom
  modes and POSCTL sub modes

- mavros: restore PX4 sub mode fallback, keep report-only modes
  unsettable An unknown sub mode of a named main mode (for example
  POSCTL 3.3) is reported as that main mode again, not as a raw
  CMODE(n). An unknown AUTO sub mode stays CMODE(n), since AUTO has no
  name of its own. The "Unknown sub-mode" warning now applies to every
  main mode and is throttled to 30 s instead of firing on every
  HEARTBEAT. PX4 rejects Termination, VTOL Takeoff and Descend in a set
  mode command, and switches to plain Position mode for Orbit. Move
  these names to a to-string-only map, so set_mode no longer sends them.
  Add Manual Parking (main mode 12, settable) and Descend (AUTO sub mode

  20\) from PX4 main, and give every enumerator an explicit value. Test
  RATTITUDE, AUTO.RTGS, Manual Parking, the report-only modes and
  unknown sub modes. Assisted-by: Claude:claude-opus-5-5

- mavros: add missing PX4 custom modes and POSCTL sub modes The PX4
  custom mode table was last updated in 2021. Since then PX4 added the
  Orbit and Position Slow sub modes of POSCTL, Termination, Altitude
  Cruise, VTOL Takeoff, External 1-8 and Guided Course. str_mode_px4()
  dropped the sub mode for every main mode except AUTO, so Orbit and
  Position Slow were reported as "POSCTL" and logged "PX4: Unknown
  sub-mode 3.x" on every heartbeat. The other new modes were shown as
  CMODE(n) and could not be set by name. Add the modes, keep the sub
  mode for POSCTL, and add a unit test that round-trips every PX4 mode
  string. Assisted-by: Claude:claude-opus-5-5

- sys_status: log 'Protocol' level EVENTs at DEBUG
  ([\#2369](https://github.com/mavlink/mavros/issues/2369)) EVENT log
  level 8 ('Protocol') marks events that should not be displayed to
  users (MAVLink events interface). PX4 sends its health and arming
  check summaries at this level; they fell into the default branch and
  were logged as WARN "FCU: UNK(8): EVENT ...". Log them at DEBUG
  instead. The status_event publication is unchanged. Co-authored-by:
  Claude Opus 5.5 \<noreply@anthropic.com\>

- sys_status: log 'Protocol' level EVENTs at DEBUG EVENT log level 8
  ('Protocol') marks events that should not be displayed to users
  (MAVLink events interface). PX4 sends its health and arming check
  summaries at this level; they fell into the default branch and were
  logged as WARN "FCU: UNK(8): EVENT ...". Log them at DEBUG instead.
  The status_event publication is unchanged. Co-Authored-By: Claude Opus
  5.5 \<noreply@anthropic.com\>

- Merge pull request
  [\#2367](https://github.com/mavlink/mavros/issues/2367) from
  ctu-mrs/feat/uas-tf-static-only mavros: optional /tf_static-only tf
  listener for the UAS

- sys_time: report convergence in the Time Sync diagnostic and
  TimesyncStatus
  ([\#2368](https://github.com/mavlink/mavros/issues/2368))

  \* sys_time: say in TimesyncStatus whether the estimate has converged
  estimated_offset_ns is the filter's running value, non-zero from the
  first accepted sample, while UAS::synchronise_stamp() only converts
  FCU timestamps once convergence_window samples have been used (and
  again from zero after a time jump resets the filter). Nothing
  published said which, so a node could not tell whether FCU-stamped
  messages carry the FCU's time or the receive time. TimesyncStatus
  gains <span class="title-ref">converged</span>, set from the same
  check that decides whether the offset is handed to the UAS.
  Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>

  \* sys_time: report convergence and rejected samples in the Time Sync
  diagnostic "Time Sync" only measured how often TIMESYNC samples
  arrived, so it read "Normal" while the estimate was still converging
  (FCU timestamps not yet converted), while every sample was being
  rejected for a high round-trip time, and while the filter kept
  resetting after time jumps; those were only log lines. With
  timesync_rate set and timesync_mode NONE or PASSTHROUGH it read ERROR
  "No events recorded.", though nothing is requested in those modes. The
  diagnostic now also reports, in order of precedence after the existing
  checks:

  \- WARN "No samples accepted." when every sample in the window was
  rejected (high RTT or high deviation);

  \- WARN "Not converged (n/window samples)." until convergence_window
  samples have been used, as GPS warns before a fix: FCU timestamps are
  the receive time until then;

  \- OK "Disabled (timesync_mode NONE)" (or PASSTHROUGH). New fields:
  converged, samples against the convergence window, the offset in use
  (0 until converged), rejected samples by reason, and filter resets
  after time jumps. Co-Authored-By: Claude Opus 5.5
  \<noreply@anthropic.com\>

  - sys_time: address review: offset in use, reset, rate bound, wiring
    tests

  \- <span class="title-ref">converged</span> (TimesyncStatus and the
  diagnostic) now says whether the estimate is handed to the UAS. The
  UAS gets it from the sample after convergence_window samples have been
  used (set_time_offset() runs before
  <span class="title-ref">sequence++</span>), so
  <span class="title-ref">sync_converged()</span> was one sample early.

  \- reset_filter() also zeroes the UAS offset: after a time jump FCU
  timestamps were still converted with the old estimate until the next
  accepted sample, while <span class="title-ref">converged</span> was
  already false.

  - "Time offset in use" is UAS::get_time_offset(), not a recomputation.

  \- The diagnostic's progress is set when convergence_window is: before
  the first sample it read "Converged: True", "0 / 0".

  \- The upper rate bound follows timesync_rate instead of a fixed 10
  Hz, so a rate above 11 Hz no longer reads "Frequency too high." and
  hides the convergence state.

  \- PRIu32 for the uint32_t fields. Plugin-level tests cover the
  wiring: the state before the first sample, mode NONE, a reply beyond
  max_rtt_sample, a converged estimate at 20 Hz, and a time jump (filter
  reset counted, UAS offset zeroed). Each fails with its part of the
  wiring removed. Co-Authored-By: Claude Opus 5.5
  \<noreply@anthropic.com\>

  \* sys_time: hand the estimate to the UAS once convergence_window
  samples are used set_time_offset() ran before
  <span class="title-ref">sequence++</span>, so the UAS got the estimate
  one sample after convergence_window samples had been used, and one
  sample after sync_converged() turned true. Increment first: the offset
  is used from the convergence_window-th sample, as the parameter's
  comment describes, and sync_converged() again says whether FCU
  timestamps are converted with it, so
  <span class="title-ref">converged</span> and the diagnostic use it
  instead of a separate flag. The handover sample's gains are scheduled
  at (window - 1) / window rather than the final ones; the difference is
  negligible. Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>

  - sys_time: keep the timesync state consistent across parameter
    changes

  \- A timesync_mode change resets the filter (zeroing the UAS offset)
  and forgets pending requests: an estimate kept from MAVLINK mode would
  keep converting FCU timestamps in NONE, and be added to them in
  PASSTHROUGH. Setting the same mode again keeps the estimate.

  \- A timesync_rate change between two non-zero rates registered the
  "Time Sync" diagnostic again: two identical statuses, and run() twice
  per update, which advanced its windows twice.

  \- A convergence_window change hands the estimate to the UAS (or takes
  it back) at once, rather than at the next accepted sample, which never
  comes with mode NONE.

  \- The filter's state and settings are locked. The TIMESYNC handler
  runs on the UAS node and the parameter callbacks on this plugin's
  node, on different threads of the multi-threaded executor, so a
  parameter change could interleave with a sample: a reset between a
  sample's sync_converged() check and its set_time_offset() handed the
  old estimate back to the UAS. A sample taken just before a switch to
  NONE or PASSTHROUGH is ignored.

  \- The filter gain settings are zero-initialised (a mode change in the
  constructor resets the filter before they are declared), and
  TimesyncStatus.converged says it is published with each sample.
  Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>

  \* sys_time: optional warning for too few TIMESYNC replies "Frequency
  too low." fires below 0.009 Hz over a window of about ten updates,
  where one reply already measures 0.1 Hz: in practice it only
  distinguishes some replies from none. Losing most replies goes
  unreported, though the estimate converges and tracks drift more
  slowly. The diagnostic now counts requests too and reports "Replies
  per request" while requesting. timesync_min_reply_ratio (default 0,
  off) makes fewer replies per request than that a warning, "Too few
  replies (n/m)."; it is a parameter because a sensible value depends on
  the link. Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>

  - sys_time: address review: rate bound, stale diagnostic, mode race,
    params

  \- Rate bound: the window holds whole replies, so at low rates one
  reply more than timesync_rate allows was "Frequency too high." (0.6 vs
  0.55 Hz at 0.5 Hz). One extra reply is allowed. A rate change restarts
  the window, which held counts from the old rate, or from before the
  diagnostic was removed with rate 0.

  \- Reply ratio: likewise one reply may still be in flight, so a ratio
  of 1 no longer warns on a lossless link.

  \- Stale diagnostic: reset_filter() pushes the filter's progress, so a
  mode or gain change no longer leaves "Converged: True" and the old
  offset showing. The progress is one snapshot (samples, window, in use,
  offset in use, estimate) passed to tick() and set_progress().

  \- Mode race: a sample carries the mode it was taken in and is dropped
  if the mode changed since. A MAVLINK reply taken just before a switch
  to ONBOARD could start the ONBOARD estimate with the FCU's offset. On
  a mode change the estimate is dropped before other plugins see the new
  mode.

  \- Parameters: convergence_window below 1 and timesync_min_reply_ratio
  outside \[0, 1\] (or NaN) are rejected. With 0 the empty filter
  counted as converged, and a negative window printed as 4294967295.

  \- The status is published and the time jump and RTT messages logged
  after filter_mutex is released. The diagnostic is still updated under
  it, so a concurrent reset's progress is not overwritten by a sample's.

  \- Tests: force the diagnostic updater instead of waiting for it at 1
  Hz; guard an empty vector after a timeout; raise max_rtt_sample and
  max_deviation_sample where scheduling delays could reject a sample.
  Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>

  \* docs: regenerate sys_time plugin docs Regenerated with
  ./tools/gendoc.sh. Only the sys_time entries are kept: the local
  clang-18 toolchain differs from the one the docs were last generated
  with, and changes unrelated plugins (e.g. drops msg_id).
  Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>
  ---------Co-authored-by: Claude Opus 5.5 \<noreply@anthropic.com\>

- mavros: optional /tf_static-only tf listener for the UAS The UAS
  always creates a tf2 TransformListener with its own node and thread
  that subscribes to /tf and /tf_static. In-tree, only odometry and
  TF2ListenerMixin (fake_gps, landing_target, vision_pose_estimate) read
  the buffer, and odometry with the default frame ids needs only static
  transforms the UAS publishes itself. With tf.static_only (read-only,
  default false) the UAS subscribes to /tf_static itself instead of
  creating the listener: no /tf subscription, no listener node or
  thread. TransformListener's static_only option is not used: it is
  missing on Humble and older Jazzy, and the constructor that takes node
  interfaces differs on Lyrical/Rolling. The subscription has its own
  callback group, no intra-process (transient_local) and the listener's
  QoS overrides. The buffer is marked as filled by another thread, so
  lookups with a timeout keep working. TF2ListenerMixin gets only static
  transforms in this mode: tf2_start() warns and its lookups do not
  wait. Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>

- Contributors: A.Burak Tektas, Alex Youngs, Vishwa GW, Vladimir
  Ermakov, Vojtech Spurny, Xia Chao, vishwagw

## 2.17.0 (2026-11-11)

- Merge pull request
  [\#2358](https://github.com/mavlink/mavros/issues/2358) from
  agyoungs/sys-time-match-timesync-replies sys_time: use only the FCU's
  replies to our own TIMESYNC requests

- plugin: move AddressedToUsAndOk back to the mission base This reverts
  commit 1474e415. sys_time was the only other user and now checks the
  target ids in its handler. The filter knows only the common dialect,
  so it should not be offered as a generic one. Co-Authored-By: Claude
  Fable 5.2 \<noreply@anthropic.com\>

- sys_time: check TIMESYNC target ids in the handler PX4 v1.14 - v1.17
  has the target fields in TIMESYNC, but leaves them uninitialised in
  its replies, so a filter on them may drop the replies to our own
  requests. Go back to SystemAndOk and check in the handler:

  - a request is answered only if it is addressed to us or broadcast;

  \- a reply is matched by ts1 only, its target fields are not checked.
  Co-Authored-By: Claude Fable 5.2 \<noreply@anthropic.com\>

- Merge pull request
  [\#2366](https://github.com/mavlink/mavros/issues/2366) from
  mavlink/ftp-burst-followup ftp: follow-up fixes for burst sequence
  window ([\#2361](https://github.com/mavlink/mavros/issues/2361))

- ftp: do not skip a sequence window after an unsupported burst A
  kErrUnknownCommand NAK is the only reply to a burst request, so there
  is no stream to separate from. Clear the reservation before falling
  back to kCmdReadFile, FCUs without burst support keep plain +1
  sequencing. Tests, follow-up to
  [\#2361](https://github.com/mavlink/mavros/issues/2361):

  \- the fallback test asserts the sent sequence numbers and no replays,
  it passed without the plugin change before;

  \- the late EOF test no longer uses the reply cache, so it does not
  duplicate close_after_final_burst_is_not_replayed_as_eof;

  \- the wraparound test puts the burst stream on the 16-bit boundary:
  last data packet at 65535, cached EOF NAK at 0, close past the window.
  Co-Authored-By: Claude Fable 5.2 \<noreply@anthropic.com\>

- Merge pull request
  [\#2361](https://github.com/mavlink/mavros/issues/2361) from
  AscendEngineering/fix/ftp-burst-failed-close ftp: Standard FTP read
  after burst FTP read sequence error

- Fixed Standard FTP read after burst FTP read

- test: sys_time: check ignored TIMESYNC messages with a valid one after
  The tests that a request or reply is ignored waited a fixed time and
  then checked nothing came out, so on a slow machine they could pass
  without the plugin having acted. The plugin handles an injected
  message before inject() returns and its replies and statuses arrive in
  order, so each such check now sends a valid message after the ignored
  one and checks that the valid one's result is the only one. The fixed
  sleep in inject() goes, and the positive checks compare the remote
  timestamp rather than a count. Each check fails when the behaviour it
  guards is removed: any reply component accepted, ts1 not checked,
  SystemAndOk instead of AddressedToUsAndOk, or a pending request not
  removed once used. Co-Authored-By: Claude Opus 5.5
  \<noreply@anthropic.com\>

- sys_time: address review: clock steps, component 0, test helpers

  \- Record each request's ts1 as sent. Forcing ts1 to increase kept it
  above an old maximum after our clock stepped back (sim time with a
  SITL restart, an NTP step), so every RTT underflowed and was rejected
  until the clock caught up. Duplicate ts1 values are harmless, as each
  reply takes one pending entry.

  \- Treat target component 0 as any component. Warn (throttled) when a
  reply to one of our requests comes from another component, the case a
  misconfigured target component produces.

  \- Test helpers: convert_message() zero-initialises the message and
  sets msgid and len, so the target-field checks no longer read garbage,
  and capture_sink() returns a CaptureBuffer read through a locked
  snapshot().

  \- Note in AddressedToUsAndOk that it only knows common-dialect
  messages. New tests: target component 0, and sync after the clock
  steps back; both fail on the previous commit. Co-Authored-By: Claude
  Opus 5.5 \<noreply@anthropic.com\>

- sys_time: use only the FCU's replies to our own TIMESYNC requests Any
  TIMESYNC with tc1 \> 0 from the target system counted as a reply to
  our request, whatever its component and ts1. When other components
  also timesync with the FCU (a GCS, companion apps), the FCU's replies
  to them reach us too, each a sample against another clock:
  high-deviation rejections and "Time jump detected" resets. A reply now
  counts only if it comes from the target component and echoes the ts1
  of one of our pending requests, each used once. Requests are addressed
  to the FCU, and replies to the requester, as the TIMESYNC definition
  asks of responses, so routers do not deliver them to every component.
  With AddressedToUsAndOk as the handler filter, requests and replies
  addressed to another component are dropped; untargeted ones
  (autopilots without the target fields) still pass. Co-Authored-By:
  Claude Opus 5.5 \<noreply@anthropic.com\>

- plugin: move AddressedToUsAndOk to plugin_filter.hpp sys_time needs it
  too: TIMESYNC requests and replies addressed to another component
  reach us as well. It moves next to SystemAndOk and ComponentAndOk
  unchanged; the mission plugin keeps it as MTargetedFilter.
  Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>

- Merge pull request
  [\#2357](https://github.com/mavlink/mavros/issues/2357) from
  zekesarosi/feat/rt-sched-fifo-upstream mavros: optional SCHED_FIFO for
  router io and executor threads

- Merge pull request
  [\#2343](https://github.com/mavlink/mavros/issues/2343) from
  LostPatrol/codex/trajectory-point-timing setpoint_trajectory: schedule
  point intervals as one-shot timers

- mavros: name the router io thread router-io It serves TCP and serial
  endpoints as well as UDP, so "mudp-io" was misleading next to
  libmavconn's per-connection "mudpN" threads. Co-Authored-By: Claude
  Fable 5.1 \<noreply@anthropic.com\>

- Merge branch 'ros2' into feat/rt-sched-fifo-upstream

- Merge pull request
  [\#2356](https://github.com/mavlink/mavros/issues/2356) from
  zekesarosi/feat/ftp-burst-read mavros: ftp: use kCmdBurstReadFile for
  reads that run to EOF

- Merge pull request
  [\#2355](https://github.com/mavlink/mavros/issues/2355) from
  zekesarosi/fix/ftp-hardening mavros: ftp: fix lost wakeup, stale
  replies and unchecked payloads

- Merge pull request
  [\#2346](https://github.com/mavlink/mavros/issues/2346) from
  zekesarosi/fix/mavlink-convert-zero-tail msgs, mavros: do not read
  stale bytes past a truncated MAVLink 2 payload

- Merge pull request
  [\#2354](https://github.com/mavlink/mavros/issues/2354) from
  zekesarosi/fix/global-position-origin-race global_position: guard map
  origin with a mutex

- Merge pull request
  [\#2353](https://github.com/mavlink/mavros/issues/2353) from
  zekesarosi/fix/home-position-timeout home_position: bound the
  GET_HOME_POSITION command wait

- Merge pull request
  [\#2352](https://github.com/mavlink/mavros/issues/2352) from
  zekesarosi/fix/sys-status-recursion sys_status: fix BatteryStatusDiag
  move assignment recursion and version string over-read

- Merge pull request
  [\#2351](https://github.com/mavlink/mavros/issues/2351) from
  zekesarosi/fix/command-busy-reject command: reject a duplicate
  in-flight command instead of throwing

- Merge pull request
  [\#2350](https://github.com/mavlink/mavros/issues/2350) from
  zekesarosi/fix/mission-lost-wakeup mission: fix condition variable
  lost wakeup and zero-trimmed target offset read

- Merge pull request
  [\#2349](https://github.com/mavlink/mavros/issues/2349) from
  zekesarosi/fix/param-rxlist-lockup param: recover to IDLE and wake
  waiters on RXLIST/RXPARAM timeout or disconnect

- setpoint_trajectory: merge ros2 and preserve input checks

- setpoint_trajectory: validate cumulative point times

- mavros: optional SCHED_FIFO for router io and executor threads Add
  mavconn::utils::set_this_thread_sched_fifo(), which returns the error
  code from pthread_setschedparam(). The new rt_sched_fifo_priority
  parameter (mavros_node, mavros_router, UAS) defaults to 0, which
  leaves scheduling untouched and logs nothing. When set, it applies to
  the router io thread (now named mudp-io), the mavros_node executor and
  the UAS executor; executor worker threads are spawned by the spinning
  thread and inherit its policy. The router reads the parameter in its
  constructor, before it starts the io thread, so it is read-only;
  mavros_node forwards its value through NodeOptions parameter overrides
  instead of set_parameters().

- mavros: ftp: use kCmdBurstReadFile for reads that run to EOF A burst
  streams from the requested offset until EOF or the FCU's own limit
  (ArduPilot 4.6: 500 packets, master: 2000, PX4: ~35 KB) and can't be
  stopped, so it is only used when offset + size reaches the file size
  reported at open. Page-wise reads keep kCmdReadFile and their link
  traffic stays linear.

  \- Reassemble by offset; a gap restarts the burst at the first missing
  byte (at most 10 times without progress).

  \- Each burst request gets its own seqnr window, so packets still
  streaming from an earlier burst are dropped instead of triggering a
  resync. Burst packets are ignored outside a burst read.

  - Fall back to kCmdReadFile if the FCU NAKs the burst as unknown.

- mavros: ftp: fix lost wakeup, stale replies and unchecked payloads

  \- Hold cond_mutex from sending a request until wait_completion(), so
  a fast reply can no longer be missed. Timeouts now count from the last
  reply instead of the whole operation; OPEN/CHUNK timeout 200 -\> 1000
  ms.

  \- Increment the seqnr on every send and expect last + 1. A late reply
  to a timed out request no longer matches the next operation and is
  ignored.

  \- Validate hdr.size and the NAK/Open/Write/Checksum payload sizes
  instead of throwing (or reading past the payload).

  \- Widen the list offset to size_t, skip the empty strings ArduPilot
  puts between entries, keep failing malformed entries with ERANGE.

  \- Accept the empty Open/Write ACKs ArduPilot sends for OpenFileWO,
  CreateFile and WriteFile.

  - Map the remaining NAK codes (incl. ArduPilot FileNotFound) to errno.
  - Return EBUSY / EALREADY from services instead of throwing.

- msgs, mavros: do not read stale bytes past a truncated MAVLink 2
  payload convert() now zero-fills the payload64 and signature tails of
  the destination mavlink_message_t, and the router ignores target
  offsets beyond msg-\>len, so a trimmed target_system/target_component
  resolves to 0 instead of whatever was left in the buffer.

- sys_status: fix BatteryStatusDiag move assignment recursion and
  version string over-read BatteryStatusDiag move assignment called
  itself (*this = std::move(other)), recursing until the stack
  overflowed. Move the fields under both mutexes instead, and keep the
  task name in the move constructor. AUTOPILOT_VERSION custom version
  arrays are 8 bytes and not NUL terminated; %*s treated 8 as a field
  width and read past the array. Use %.\*s.

- global_position: guard map origin with a mutex is_map_init,
  map_origin, ecef_origin and local_ecef are written by both
  GLOBAL_POSITION_INT and GPS_GLOBAL_ORIGIN handlers, which can run
  concurrently under a multi-threaded executor.

- home_position: bound the GET_HOME_POSITION command wait future.get()
  on the cmd/command client blocked forever if the command plugin never
  answered. Wait up to 5 s and drop the pending request on timeout.

- command: reject a duplicate in-flight command instead of throwing A
  second request for a command that is still waiting for its ACK threw
  std::logic_error out of the service callback. Answer success=false,
  result=TEMPORARILY_REJECTED instead.

- mission: fix condition variable lost wakeup and zero-trimmed target
  offset read Send the request (MISSION_REQUEST_LIST, MISSION_COUNT,
  WRITE_PARTIAL_LIST, CLEAR_ALL, SET_CURRENT) before releasing the state
  mutex and guard list_receiving / list_sending with recv_active /
  send_active predicates, so an FCU reply that lands before the service
  thread starts waiting is not lost. Set is_timedout before go_idle() so
  the predicate cannot flip first. Bounds-check target_system_ofs /
  target_component_ofs against cmsg-\>len in targets_us(): MAVLink v2
  trims trailing zero bytes, so the target fields may be past the
  received payload.

- param: recover to IDLE and wake waiters on RXLIST/RXPARAM timeout or
  disconnect When PARAM_REQUEST_LIST ran out of retries the timeout
  handler had no branch for RXLIST, so the state stayed RXLIST forever
  and every later pull or set reported busy. Same for the last missing
  param timing out in RXPARAM_TIMEDOUT and for a disconnect mid-pull. Go
  idle, flag the timeout and wake fetch waiters in all three cases. Also
  return after rescheduling a busy pull (it fell through and started
  anyway) and guard list_receiving with a predicate so a notify before
  the wait is not lost.

- Merge pull request
  [\#2342](https://github.com/mavlink/mavros/issues/2342) from
  LostPatrol/codex/local-velocity-frame local_position: label local
  velocity with the world frame

- Merge pull request
  [\#2334](https://github.com/mavlink/mavros/issues/2334) from
  LostPatrol/codex/param-pull-retries param: prevent retry amplification
  and defer busy pulls

- Merge pull request
  [\#2341](https://github.com/mavlink/mavros/issues/2341) from
  LostPatrol/codex/ros2-empty-trajectory setpoint_trajectory: ignore
  empty trajectories

- setpoint_trajectory: schedule point intervals as one-shot timers

- local_position: label local velocity with the world frame

- setpoint_trajectory: ignore empty trajectories Backport
  [\#2079](https://github.com/mavlink/mavros/issues/2079) to ROS 2.

- Merge pull request
  [\#2338](https://github.com/mavlink/mavros/issues/2338) from
  zekesarosi/feat/imu-fcu-euler-attitude imu: publish FCU Euler attitude
  on ~/euler and add quaternion_to_rpy_zyx

- imu: publish FCU Euler attitude on ~/euler and add
  quaternion_to_rpy_zyx

- param: defer scheduled pulls while busy

- param: avoid retry amplification from unsolicited replies Only restart
  the timed-out read timer and request the next missing parameter when
  the current requested index arrives. Keep duplicate and out-of-order
  values in the cache without adding reads or extending retry
  exhaustion. Assisted-by: gpt-6.1-sol

- Merge pull request
  [\#2333](https://github.com/mavlink/mavros/issues/2333) from
  mavlink/fix/test-uas-humble-timer-api mavros: fix test_uas timer
  helper build on humble

- mavros: pin the stamp in the ParamFile save test The expected output
  is rendered once at import time from SAVE_STAMP while save() stamps
  with now() when it runs, so the test fails whenever a second boundary
  falls between the two. Seen on the rolling job of
  [\#2333](https://github.com/mavlink/mavros/issues/2333). Set the stamp
  the test already expects before saving. Co-Authored-By: Claude Fable
  5.1 \<noreply@anthropic.com\>

- mavros: fix test_uas timer helper build on humble take_callback()
  picked the rclcpp timer API by probing for call(), but call() exists
  on humble too, returning bool, while execute_callback() there takes no
  arguments. The probe therefore chose the new-API branch on humble and
  the test failed to compile: error: no matching function for call to
  'rclcpp::TimerBase::execute_callback(const bool&)' Probe the
  execute_callback(std::shared_ptr\<void\>) signature instead, which is
  what actually differs between the two APIs. Humble CI has been red
  since [\#2314](https://github.com/mavlink/mavros/issues/2314) merged
  because of this. Co-Authored-By: Claude Fable 5.1
  \<noreply@anthropic.com\>

- Merge pull request
  [\#2332](https://github.com/mavlink/mavros/issues/2332) from
  mavlink/fix/plugin-subnode-namespace-2310 mavros: re-apply the process
  \_\_ns remap to plugin sub-nodes
  ([\#2310](https://github.com/mavlink/mavros/issues/2310))

- mavros: re-apply the process \_\_ns remap to plugin sub-nodes
  ([\#2310](https://github.com/mavlink/mavros/issues/2310)) Since
  63f7392 plugin sub-nodes are created with use_global_arguments(false)
  so a component container's <span class="title-ref">-r
  \_\_node:=\<container\></span> does not rename them
  ([\#2262](https://github.com/mavlink/mavros/issues/2262)). That also
  dropped the process-wide <span class="title-ref">\_\_ns</span> remap
  that launch passes for namespace:=\<ns\>. Up to 2.14 the remap applied
  to plugin nodes too and overrode the constructor's namespace argument,
  which is what placed /uas1/imu/data next to the UAS node /uas1/mavros.
  Without it the fallback, the UAS fully qualified name, took effect and
  every plugin topic, service and node moved to /uas1/mavros/...;
  [\#2309](https://github.com/mavlink/mavros/issues/2309) restored only
  the parameter sources lost the same way. Resolve the global
  <span class="title-ref">\_\_ns</span> rule for the sub-node with
  rcl_remap_node_namespace() and use it when a rule matches, otherwise
  keep the UAS fully qualified name.
  <span class="title-ref">\_\_node</span> stays ignored. The parameter
  lookup uses the resulting fully qualified name so a specific
  /uas1/sys: section matches the node that is created.
  test_plugin_params now also passes <span class="title-ref">-r
  \_\_ns:=/uas1</span> and asserts the plugin lands at /uas1/sys, so one
  binary covers [\#2262](https://github.com/mavlink/mavros/issues/2262),
  [\#2294](https://github.com/mavlink/mavros/issues/2294) and
  [\#2310](https://github.com/mavlink/mavros/issues/2310). Document the
  sub-node naming rule and the intra-process requirement from
  [\#2311](https://github.com/mavlink/mavros/issues/2311) in plugin.hpp
  and docs/nodes.md: intra-process is always on for plugin nodes, so
  KeepAll or transient_local entities must opt out with
  mavros::NonIntraProcess\*Options() from qos.hpp. Co-Authored-By:
  Claude Fable 5.1 \<noreply@anthropic.com\>

- Merge pull request
  [\#2328](https://github.com/mavlink/mavros/issues/2328) from
  ctu-mrs/fix/sys-status-cmd-client-upstream mavros: reuse one
  cmd/command client instead of one per call

- Merge pull request
  [\#2319](https://github.com/mavlink/mavros/issues/2319) from
  agyoungs/mission-ignore-foreign-transfers Update waypoints plugin to
  be more responsive, provide periodic updates, and ignore responses for
  other components

- mission: filter other clients' replies with a handler filter Express
  "only the FCU's side of our own transfer" the way the plugin system
  already selects messages: a Filter class. AddressedToUsAndOk lives in
  mission_protocol_base.hpp, next to MFilter, until another plugin needs
  it. It reads the target ids from the raw payload through
  mavlink::common::MESSAGE_ENTRIES, so it needs no decoded type. It does
  not use mavconn's mavlink_get_msg_entry(): that looks up a table a
  MAVConn link fills on construction, so it is empty in a UAS running
  without a router in the same process (and in the plugin tests). The
  item, item_int, request, request_int and ack handlers use it as their
  filter and lose the per-handler checks. MISSION_COUNT keeps both
  populations on purpose (another client's download schedules
  pull_after_gcs), so handle_mission_count calls the same check as a
  condition instead. Drop the generic Plugin::is_addressed_to_us helper;
  the UAS-level check stays and its test now targets it directly.
  Co-Authored-By: Claude Fable 5.1 \<noreply@anthropic.com\>

- Merge pull request
  [\#2314](https://github.com/mavlink/mavros/issues/2314) from
  yeseorizi/fix/uas-startup-shutdown-context-20261009 mavros: handle
  context shutdown during delayed UAS startup

- mavros: move delayed UAS startup into UAS::startup() Wrapping the
  whole startup body in try/catch inside the timer lambda re-indented
  ~100 lines, which hides the actual change in the diff and in blame.
  Move the body into a private UAS::startup() method and keep the timer
  callback down to the context guard, the timer cancel and the try/catch
  around the call. Behaviour is unchanged. Co-Authored-By: Claude Fable
  5.1 \<noreply@anthropic.com\>

- mavros: handle context shutdown during delayed UAS startup

- Merge pull request
  [\#2316](https://github.com/mavlink/mavros/issues/2316) from
  ctu-mrs/fix/timesync-signed-offset-upstream sys_time: keep the
  timesync offset signed

- Merge pull request
  [\#2315](https://github.com/mavlink/mavros/issues/2315) from
  yeseorizi/fix/router-endpoint-ownership-20261009 mavros: break the
  Router–Endpoint ownership cycle

- Merge pull request
  [\#2327](https://github.com/mavlink/mavros/issues/2327) from
  ctu-mrs/fix/events-executor-jazzy mavros: enable EventsCBGExecutor
  where rclcpp ships it

- Merge pull request
  [\#2326](https://github.com/mavlink/mavros/issues/2326) from
  paneendrakumar0/fix-ftp-unaligned-access-2323 ftp: add PayloadHeader
  layout asserts and FTPRequest unit test

- mavros: keep the Router back-reference a plain pointer Breaking the
  Router \<-\> Endpoint cycle is right, but a weak_ptr puts a
  weak_ptr::lock() (CAS loop on the Router control block) plus a
  shared_ptr release (atomic decrement) into Endpoint::recv_message()
  and ROSEndpoint::send_message(), i.e. on every packet of every link.
  That control block is one cache line shared by all endpoint threads,
  so the FCU, GCS and UAS links would all contend on it per message. The
  router hot path is deliberately kept free of locks and atomics on
  shared state. Use a non-owning Router \* instead. Lifetime is already
  bounded on the endpoint side:

  \- MAVConn callbacks run on the Router's shared io_context, which
  ~Router stops and joins (shutdown_owned()) before any member is
  destroyed.

  \- ROSEndpoint already binds a raw <span class="title-ref">this</span>
  into its subscription. ~Router now closes every endpoint and clears
  its parent after the io thread is joined, so an endpoint that is still
  held elsewhere sees parent == nullptr and open() keeps returning
  "parent not set". The regression tests from the previous commit pass
  unchanged, and the test fixtures no longer need to break the cycle by
  hand. Co-Authored-By: Claude Fable 5.1 \<noreply@anthropic.com\>

- ftp: add PayloadHeader layout asserts and FTPRequest unit test
  ([\#2323](https://github.com/mavlink/mavros/issues/2323)) Rebased on
  top of [\#2325](https://github.com/mavlink/mavros/issues/2325),
  keeping the parts that complement it:

  \- static_assert each PayloadHeader field offset, so the wire layout
  cannot drift silently (sizeof alone would not catch reordering).

  \- Build the initial header from a zeroed PayloadHeader in the
  constructor instead of reading back the zeroed payload.

  \- Add mavros-ftp-test covering header layout, header get/set
  roundtrip and byte placement, data_u32() and set_data_string().
  Co-Authored-By: Claude Fable 5.1 \<noreply@anthropic.com\>

- Merge pull request
  [\#2325](https://github.com/mavlink/mavros/issues/2325) from
  Debasishhh/ftp-alignment ftp: fix misaligned header and data accesses

- home_position: reuse one cmd/command client instead of one per call
  call_get_home_position() created a new cmd/command client for every
  request. A request sent before the fresh client discovered the service
  could be lost, and future.get() (no timeout) then blocked srv_cg, the
  poll timer and ~/req_update forever. Create the client once at plugin
  init, in its own callback group, and skip the request while the
  command service is not discovered yet, the same as in sys_status. Also
  fix the error log, which printed a literal "%s" before the message.
  Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>

- sys_status: reuse one cmd/command client instead of one per call
  autopilot_version_cb() and set_message_interval_cb() created a new
  cmd/command client for every request, waited up to 1 s and destroyed
  it. Each new client has to discover the service again, so requests can
  time out, and the version timer blocked for 1 s per retry even without
  the command plugin. With rmw_zenoh, destroying a client while its
  reply is in flight also deadlocks
  ([ros2/rmw_zenoh#993](https://github.com/ros2/rmw_zenoh/issues/993)),
  after which cmd/command never answers again. Create the client once at
  plugin init, in its own callback group so its reply is processed while
  the srv_cg callback waits for it. Skip the request while the command
  service is not discovered yet and remove the pending request on
  timeout. Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>

- mavros: enable EventsCBGExecutor where rclcpp ships it The Callback
  Group Events executor was backported to Kilted (rclcpp 29.5.9) and
  Jazzy (rclcpp 28.1.20), but MAVROS_EXECUTOR_TYPE=events only took
  effect with rclcpp \>= 30 (Lyrical). Check for the executor header
  with \_\_has_include instead of the rclcpp version, as done for other
  optional headers, and update the docs. Co-Authored-By: Claude Opus 5.5
  \<noreply@anthropic.com\>

- ftp: copy the payload header instead of casting the byte buffer

- ftp: read 32-bit data values without misaligned loads

- mission: only publish a current item that indexes the published list
  ~/waypoints could carry a current_seq that is not an index into its
  waypoints, or that belongs to a different plan: after the FCU's
  mission changed, until the next pull. Subscribers indexing the list
  with it could then read the wrong item, or past the end. Publish the
  list only when its current item matches it, and keep the last matching
  one latched otherwise:

  \- A current item past the end of the list means the FCU's mission is
  longer than ours: hold it back and pull at once.

  \- Newer FCUs identify their plans (MISSION_CURRENT mission_id,
  fence_id, rally_points_id; MISSION_COUNT and MISSION_ACK opaque_id).
  Remember the id of our list, and when the FCU reports another one,
  hold the current item back and pull at once. The geofence and rally
  point plugins pull on their plan ids too. Ids are only compared when
  both are known (non-zero), as 0 means the FCU does not support them.
  The pull starts on any MISSION_CURRENT that shows a mismatch while the
  plugin is idle, so a plan that changed again during a pull is pulled
  again. The current item is only tracked by the mission plugin now.
  Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>

- plugin: share is_addressed_to_us with all plugins The mission plugin's
  check that a reply is addressed to us (target ids ours or broadcast)
  applies to any request/response exchange that another client's replies
  can reach, e.g. FTP or COMMAND_ACK. Move it to the plugin base, backed
  by UAS::is_addressed_to_us(), so other plugins can use it. No change
  in behavior. Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>

- mission: add pull_period to keep the mission list fresh Without a GCS
  transfer to react to (pull_after_gcs) or a node calling ~/pull, the
  list is only pulled once after connecting, so a mission changed by
  another client is never picked up. Add a pull_period parameter
  (seconds, 0 disables, the default): once the last complete list is
  that old, pull it again. The countdown restarts whenever the list is
  known to be current, i.e. after any successful pull (periodic, ~/pull
  or pull_after_gcs), push or clear, so the plugin does not pull more
  often than needed. It also restarts after a failed transfer, so the
  next attempt waits a full period. The periodic pull is skipped while
  another transfer is in progress or the FCU is not connected, and like
  the other scheduled pulls it never blocks. Co-Authored-By: Claude Opus
  5.5 \<noreply@anthropic.com\>

- mission: keep the last complete list when a pull fails

- mission: publish MISSION_CURRENT changes during a transfer A
  MISSION_CURRENT change was only applied while idle, so one arriving
  during a pull or push was dropped, and the list published at the end
  of the transfer still carried the old current seq until the next
  MISSION_CURRENT. Apply the change in any state and publish it right
  away. While a pull is filling the list, ~/waypoints carries the last
  complete list with the new current_seq. is_current flags follow
  current_seq, and a current seq that is not in a known list is logged
  as a warning (likely a temporarily out-of-sync list). Co-Authored-By:
  Claude Opus 5.5 \<noreply@anthropic.com\>

- mission: ignore other clients' replies during a transfer The FCU
  addresses its side of a mission transfer to whoever started it, but
  the router delivers replies for unknown targets (e.g. a GCS sharing
  the FCU link) to the plugins as broadcasts. While pulling or pushing,
  MissionBase took those as its own: another client's MISSION_COUNT or
  MISSION_ITEM(<span id="int">INT</span>) could end up in our download,
  and an ACK for another client's upload ended ours. During a transfer,
  only accept mission messages addressed to our own system/component (or
  broadcast). Watching other clients' traffic while idle is unchanged,
  so pull_after_gcs still re-pulls after a GCS transfer. Add
  UAS::get_system_id()/get_component_id() for our own ids.
  Co-Authored-By: Claude Opus 5.5 \<noreply@anthropic.com\>

- sys_time: keep the timesync offset signed When the ROS clock is at or
  behind the FCU clock (PX4 SITL in lockstep with use_sim_time), the
  observed offset (ts1 + now - 2\*tc1)/2 was computed in uint64 and
  wrapped to ~2^63 ns. The filter converged on such samples and
  published the garbage offset, so synchronised stamps jumped to huge or
  negative values
  ([\#1141](https://github.com/mavlink/mavros/issues/1141)). Compute and
  store the offset as int64, and fall back to now() when a synchronised
  stamp does not fit builtin_interfaces Time (int32 seconds).

- mavros: break Router endpoint ownership cycle

- Contributors: Alex Youngs, Debasish Padhy, LostPatrol, Sean Hickey,
  Vladimir Ermakov, Vojtech Spurny, Zeke Sarosi, paneendrakumar0,
  yeseorizi

## 2.16.0 (2026-09-27)

- Merge pull request
  [\#2307](https://github.com/mavlink/mavros/issues/2307) from
  webzuweb/fix/respawn-mavros-param fix(launch): wire up respawn_mavros
  arg in node.launch
- Merge pull request
  [\#2309](https://github.com/mavlink/mavros/issues/2309) from
  mavlink/fix/plugin-param-sources-2294 mavros: re-apply process
  parameter sources to plugin sub-nodes
  ([\#2294](https://github.com/mavlink/mavros/issues/2294))
- mavros: re-apply process parameter sources to plugin sub-nodes Since
  63f7392 plugin nodes are created with use_global_arguments(false) so
  that a component container's <span class="title-ref">-r
  \_\_node:=\<container\></span> remap rule does not rename every
  plugin. But NodeOptions has no remap-only switch: global arguments
  also carry the process parameter sources (--params-file / -p), so
  every <span class="title-ref">/\*\*/\<plugin\>:</span> section of
  apm_config.yaml / px4_config.yaml was silently dropped and plugins
  fell back to their compiled-in defaults. Resolve the process parameter
  overrides for the plugin's fully-qualified name and hand them to the
  node as local parameter_overrides, which are unaffected by
  use_global_arguments(false) and carry no remap rules. This mirrors
  rclcpp's resolve_parameter_overrides() precedence: global sources
  first, then the caller-provided overrides. Fixes
  [\#2294](https://github.com/mavlink/mavros/issues/2294).
- fix(launch): wire up respawn_mavros arg in node.launch The node.launch
  declares a <span class="title-ref">respawn_mavros</span> argument
  (default false) but never passes it to the node, so it has no effect.
  Add respawn="\$(var respawn_mavros)" to the mavros_node node so the
  argument actually controls respawning. Closes
  [\#2297](https://github.com/mavlink/mavros/issues/2297)
- Merge pull request
  [\#2291](https://github.com/mavlink/mavros/issues/2291) from
  okalachev/flix-modes Add mode parser for Flix autopilot
- Change mode parser so CUSTOM_MODE_ENABLED flag is not required for
  custom mode parsing
- Add mode parser for Flix autopilot
- Merge pull request
  [\#2261](https://github.com/mavlink/mavros/issues/2261) from
  Daniiiil1/codex/fix-fake-gps-ned-velocity Fix fake GPS velocity frame
  and COG units
- extras: move fake GPS velocity/course helpers to frame_tf Move
  calculate_velocity_ned() and course_over_ground_cdeg() into the
  generic mavros::ftf helpers and drop the fake_gps_utils.hpp shim and
  its dedicated test target. The fake GPS velocity and course tests now
  live in the existing libmavros-frame-conversions test.
- Merge pull request
  [\#2289](https://github.com/mavlink/mavros/issues/2289) from
  mavlink/check-cbg plugins: fix cmd/command service deadlocks and const
  shared_ptr deprecation warnings
- mavros: run home position callbacks in a dedicated group (fix
  [\#2285](https://github.com/mavlink/mavros/issues/2285)) Both
  req_update_cb (service) and timeout_cb (poll timer) call
  call_get_home_position(), which blocks on future.get() from a
  throwaway cmd/command client in the default MutuallyExclusive group.
  Since the callers also ran in that group, the client response callback
  could never be scheduled, deadlocking the service and stalling the
  poll timer. Bind update_srv and poll_timer to their own callback group
  so the callers and the client response run in disjoint groups.
- Contributors: Oleg Kalachev, Vladimir Ermakov, webzuweb

## 2.15.1 (2026-08-22)

- mavros: fix duplicated namespace in launch files Fix
  [\#2262](https://github.com/mavlink/mavros/issues/2262) by defaulting
  the launch namespace to empty, since plugin subnodes now properly
  inherit the UAS namespace.
- Merge pull request
  [\#2260](https://github.com/mavlink/mavros/issues/2260) from
  mavlink/fix-deprecations Fix deprecations
- mavros: fix deprecated subscription callback signatures rclcpp
  deprecates callbacks taking non-const std::shared_ptr\<MessageT\>.
  Convert topic subscription callbacks to MessageT::ConstSharedPtr, and
  the Mavlink router/UAS bus to MessageT::UniquePtr (matching the
  zero-copy make_unique publisher).
- mavros: add StateQoS and use it for state publications Add a named
  StateQoS profile (QoS(10).transient_local()) and use it in sys_status
  and home_position instead of an inline state_qos. Regenerate the
  plugin docs.
- docs: restructure node docs and refresh links Move mavros README
  content into docs/ (connection URLs, frames, nodes, troubleshooting),
  reduce package READMEs to GitHub overviews, add mermaid diagrams, and
  refresh docs.ros.org references to Lyrical.
- Contributors: Vladimir Ermakov

## 2.15.0 (2026-08-08)

- Merge pull request
  [\#2259](https://github.com/mavlink/mavros/issues/2259) from
  mavlink/docs-refresh docs: refresh, refactor extractor

- cog: re-generate all

- mavros: clean up README links Fix the broken inline Pixhawk link,
  point the mavlink dependency at mavlink.io instead of the dead
  wiki.ros.org page, drop unused link references (catkin, shadow, boost,
  iss35, iss856) and upgrade <http://> to <https://>.

- mavros: replace README install section with a link to the docs The
  install instructions are maintained in the readthedocs installation
  guide; point there instead of duplicating (and drifting) binary/source
  install steps in the package README.

- docs: refresh subpackage READMEs

  \- mavros: point the API docs link at readthedocs/plugin reference
  instead of the dead wiki.ros.org page; fix ROS1 roslaunch examples to
  ros2 launch; note that up-to-date install instructions live in the
  readthedocs guide.

  - mavros_extras: link to the full plugin reference.
  - libmavconn: link to the docs and API reference.
  - mavros_msgs: add the missing README (message/service overview + API
    links).
  - test_mavros: mark the ROS1-era SITL hand-tests as historical.

- docs: remove redundant topic repetitions in plugin docs

  \- sim_state: drop the topic list from the class brief; the generated
  Publishers section already lists each topic with a description.

  \- Separate section-marker // comments (e.g. "// publishers") from the
  //! entity description with a blank line, so the extractor no longer
  concatenates them into verbose descriptions like "publishers Publish
  DEBUG messages...".

  - Regenerate docs.

- Merge pull request
  [\#2258](https://github.com/mavlink/mavros/issues/2258) from
  mavlink/plugin-tests Plugin tests

- mavros: disable intra-process for latched publishers Plugin nodes
  enable intra-process comms, but rclcpp (e.g. humble) rejects creating
  a latched (transient_local) publisher or subscription on an
  intra-process node: "intraprocess communication allowed only with
  volatile durability". This made the
  waypoint/geofence/rallypoint/global_position/ home_position/sys_status
  plugins (which publish latched state) fail to start on humble, and the
  mission plugin test crash in CI. Add
  NonIntraProcessPublisherOptions()/NonIntraProcessSubscriptionOptions()
  helpers and pass them to the transient_local publishers and
  subscriptions, so those entities opt out of intra-process delivery
  while volatile topics keep the zero-copy path.

- mavros: harden plugin tests against CI-only hangs/crashes Fix two
  classes of failures seen only on the CI runners (not locally):

  \- Initialize rclcpp once per test binary instead of per test.
  Repeated rclcpp::init()/shutdown() across the integration tests hung
  on lyrical and rolling CI (FastDDS SHM / context teardown). Add
  TestUAS::Init() called from main() and stop calling shutdown() in the
  fixture.

  \- Match the capture subscription QoS to the sink publisher
  (best_effort + durability_volatile). On humble this avoided the
  intraprocess-communication exception thrown while subscribing in
  SetUp, which crashed the mission suite. Also move the pure Parameter
  conversion tests into a lightweight fixture that does not construct
  the ROS node stack, reducing node churn.

- docs: add ROS API descriptions to all plugins and regenerate docs Add
  one-line //! descriptions for every exposed publisher, subscriber,
  service, client and parameter across all mavros and mavros_extras
  plugins, so the generated per-plugin docs describe what each ROS
  entity does. Regenerate the plugin docs and index, and add a
  readthedocs Documentation badge to the README.

- docs: add mavlink subprotocol references to plugin docs Add a
  reference to the relevant MAVLink microservice (subprotocol) page in
  the doxygen description of each plugin that maps to one. The
  references flow through the existing doc extractor/template pipeline.

- mavros: add service-based plugin tests for command, param, mission Add
  gmock/gtest suites that exercise the exposed ROS API of the command,
  param and waypoint (mission) plugins over real ROS interfaces, using a
  shared TestUAS fixture that captures outbound MAVLink from
  mavlink_sink and injects inbound messages via plugin_route.

  \- command (mavros-plugin-command): each ~/cmd service,
  COMMAND_LONG/INT payload, ACK result, ACK timeout, broadcast/non-ACK
  paths.

  \- param (mavros-plugin-param): set/pull/get flows, Parameter
  conversion, set/pull timeouts, excluded/unknown-parameter rejections.

  \- mission (mavros-plugin-mission): pull/push/clear/set_current
  handshakes, item retry, push/pull timeouts, partial-push rejection.
  The plugin .cpp files are compiled into the test TUs to keep the
  approach refactor-free where the classes are otherwise internal.

- mission: make timeouts configurable via parameters Replace the
  hardcoded WP_TIMEOUT/LIST_TIMEOUT/RETRIES_COUNT/RESCHEDULE_TIME
  constants in MissionBase with node-declared parameters
  (mission_wp_timeout, mission_list_timeout, mission_retries,
  mission_reschedule_time) so the timeout/retry behavior can be tuned
  and tested. Recreate the retry wall-timer when mission_wp_timeout
  changes.

- param: make timeouts configurable via parameters Replace the hardcoded
  PARAM_TIMEOUT/LIST_TIMEOUT/RETRIES_COUNT constants with node-declared
  parameters (param_set_timeout, param_list_timeout, param_retries) so
  the timeout/retry behavior can be tuned and tested. Recreate the retry
  wall-timer when param_set_timeout changes. Also zero-initialize the
  mavlink_param_union_t in to_param_set() to avoid undefined-behaviour
  padding bytes leaking into the PARAM_SET payload.

- Merge pull request
  [\#2256](https://github.com/mavlink/mavros/issues/2256) from
  mavlink/try-optimize-router Optimize MAVROS router and MAVConn send
  path

- mavros: break Router\<-\>Endpoint cycle fully in test teardown The
  reverse-reachability index (remote_index) also holds
  Endpoint::SharedPtr, so clearing only endpoints left the index keeping
  the endpoints (and the Router, via each endpoint's parent) alive. That
  leaked the Router node -- a DDS participant -- which intermittently
  crashes FastDDS discovery and shows up as flaky router termination.
  Clear remote_index alongside endpoints in all router test teardowns.

- mavros: fix lazy index rebuild race, uncrustify select bench Clear
  remote_index_dirty only while holding index_mutex, closing a window
  where a thread that lost the CAS could read the still-empty index and
  drop a message (caught by route_stress_multithreaded_broadcast).
  Reformat test_router_select_benchmark.cpp with uncrustify.

- mavros: add router selection micro-benchmark Mock-endpoint benchmark
  of route_message() in isolation (no DDS publish, no real I/O), used to
  separate the cost of the routing decision from the libmavconn send
  path and the ROS publish path.

- mavros: add reverse reachability index to router Replace the
  per-message endpoint sweep in route_message with a reverse index
  (remote address -\> reachable endpoints) guarded by index_mutex. The
  index is rebuilt lazily on use: recv_message and the stale-addr
  cleanup only raise an atomic dirty flag; route_message rebuilds under
  a CAS-gated unique_lock, so the hot read path stays a plain load +
  shared lock with no RMW. add/del keep the index in sync synchronously
  for pointer-lifetime safety. Broadcast lookup is done only when
  needed.

- mavros: optimize router hot path Single-pass target collection removes
  the second full endpoint scan (and second allocation) on the
  targeted-miss fallback. InlineVector (mavros::utils::InlineVector\<T,
  N\>) replaces the per-message std::vector in route_message with a
  stack buffer, spilling to heap only for large swarms. It is a portable
  C++20 stand-in for C++23 std::inplace_vector, which is unavailable
  across the supported distro/toolchain matrix.

- Merge pull request
  [\#2250](https://github.com/mavlink/mavros/issues/2250) from
  mavlink/try-optimize Try optimize

- tests: fix uncrustify

- tests: add router e2e and benchmark suites Replace the gtest benchmark
  (duplicated mock coverage) with a real UDP e2e test
  (test_router_e2e.cpp) that exercises GCS broadcast to all FCUs, FCU
  broadcast to GCS, targeted UAS routing, and UAS broadcast to GCS +
  FCUs. The Google Benchmark (test_router_benchmark.cpp) measures
  sustained throughput (~67k msg/s, 100% delivery) and is gated by the
  CMake option AMENT_RUN_PERFORMANCE_TESTS. Both use plain asio
  (matching libmavconn) instead of Boost.Asio, so they build on humble
  where standalone and Boost asio headers collide.
  ament_cmake_google_benchmark is now a REQUIRED test dependency.

- uas: default UAS executor threads to clamp(2, 4) The plugin executor
  only runs a handful of subscription callbacks per UAS; spinning up one
  thread per core (up to 16) wastes resources, especially with several
  UAS nodes. Clamp the default to 2-4 threads (hardware_concurrency
  still overrides). MAVROS_UAS_EXECUTOR_THREADS keeps working as an
  explicit override.

- mavros: zero-copy publish, memoize endpoint frame_id Publish
  mavros_msgs::msg::Mavlink via unique_ptr so intra-process subscribers
  (UAS/router) receive the buffer without a copy, and hand the source
  endpoint's frame_id through the send path. ROSEndpoint::send_message()
  and UAS::send_message() now publish a message built in-place; the
  router memoizes each endpoint's "ep:\<id\>" frame_id once in set_id()
  instead of formatting it on every message, and passes it down instead
  of the raw endpoint id. The Endpoint send_message signature changes
  accordingly (test_router mock updated).

- mavros: prohibit UAS copy/move semantics UAS owns an executor thread,
  TF listeners, subscriptions and plugin nodes, so copying it (still
  implicitly generated because of the user-declared destructor) would be
  a bug. Delete copy and move (as in PR
  [\#1961](https://github.com/mavlink/mavros/issues/1961)). Nothing in
  the codebase copies or moves a UAS.

- mavros: fix ownership comment, document executor flags and composable
  launch Clarify the plugin\<-\>UAS ownership comment (UAS owns the
  plugins, so the plugins must not own the UAS). Document
  MAVROS_EXECUTOR_TYPE and MAVROS_UAS_EXECUTOR_THREADS env vars and the
  test_compose.launch.py arguments in mavros/README.md.

- mavros: enable intra-process comms, harden composable launch Enable
  use_intra_process_comms(true) for the mavros_node container and the
  dynamically created plugin nodes, so the internal MAVLink bus and
  co-located subscribers go zero-copy (cross-process consumers fall back
  to DDS, so this is safe either way). test_compose.launch.py:

  - fcu_url/gcs_url as launch arguments instead of hardcoded URLs

  \- add an 'executor' argument (mt by default, events/auto opt-in). The
  Callback Group Events executor's component-container support is still
  immature upstream
  ([ros2/rclcpp#3186](https://github.com/ros2/rclcpp/issues/3186):
  shutdown double-remove;
  [ros2/rclcpp#3123](https://github.com/ros2/rclcpp/issues/3123):
  container support), so default to the reliable component_container_mt
  and only use component_container --executor-type events-cbg when asked

  - resolve URLs in an OpaqueFunction so list parameters keep their type
  - tone down container log level from DEBUG to INFO

- mavros: fix composable node ownership cycle and plugin naming Two
  fixes so mavros::router::Router and mavros::uas::UAS work cleanly as
  composable nodes in a component container:

  1\. Break the plugin \<-\> UAS ownership cycle. Plugin held a
  shared_ptr to the UAS node while the UAS node owned the plugins, so on
  component unload the nodes were never destroyed (they lingered and got
  duplicated on reload). Plugin now stores a non-owning UAS\*; the UAS
  still owns the plugins. Verified: unload now removes UAS + all plugin
  nodes, reload does not duplicate them.

  2\. Dynamically created plugin nodes no longer inherit process-global
  \_\_node/\_\_ns remap rules. A component container remaps itself with
  e.g. '-r \_\_node:=\<container\>', which renamed every plugin node to
  the container name and caused topic type conflicts. Plugin nodes are
  now created with use_global_arguments(false), keeping their subnode
  name and the UAS namespace. Also move the Plugin constructors to
  plugin.cpp (UAS is an incomplete type at the point plugin.hpp is
  included) and update the composable test launch: fcu_url/gcs_url as
  launch arguments (no env-specific URL hardcoded) and the container
  selected by distro (component_container --executor-type events-cbg on
  Lyrical+, component_container_mt otherwise).

- mavros: runtime-selectable executor (MultiThreaded / EventsCBG)
  Introduce make_executor() factory honoring the MAVROS_EXECUTOR_TYPE
  env var (default 'mt', 'events'/'cbg' selects rclcpp's new Callback
  Group Events executor on Lyrical+). The UASExecutor wrapper and
  mavros_node container now build their executor via the factory, so the
  new EventsCBGExecutor can be tried without a rebuild.
  EventsCBGExecutor only exists since Lyrical (rclcpp \>= 30.0.0); on
  older distros the events request warns and falls back to
  MultiThreadedExecutor. Also drop the now-dead
  UASExecutor::set_ids()/run() overrides (set_ids had no callers; run()
  is non-virtual in Lyrical's MultiThreadedExecutor).

- build: bump cmake_minimum_required to 3.10 CMake (4.0+, as shipped on
  Lyrical/Rolling) emits a deprecation warning for
  cmake_minimum_required \< 3.10: CMake Deprecation Warning at
  CMakeLists.txt:1 (cmake_minimum_required): Compatibility with CMake \<
  3.10 will be removed from a future version of CMake. Raise the floor
  to 3.10 for all packages that were below it:

  - libmavconn, mavros, mavros_msgs, mavros_extras: 3.5 -\> 3.10
  - test_mavros: 2.8.3 -\> 3.10

  \- mavros_examples: 3.8 -\> 3.10 3.10 is the lowest version that
  silences the warning while remaining compatible with all supported ROS
  2 distros (Humble ships CMake 3.22).

- mavros: fix tf2 broadcaster ctor for Rolling, silence
  -Wmaybe-uninitialized tf2_ros (Iron+) deprecated/removed the NodeT
  pointer constructor for TransformBroadcaster and
  StaticTransformBroadcaster in favour of the
  rclcpp::node_interfaces::NodeInterfaces aggregate. On Rolling the
  NodeT overload is gone entirely, so mavros_uas.cpp:46-47 failed to
  compile: error: no matching function for call to
  'tf2_ros::TransformBroadcaster::TransformBroadcaster(mavros::uas::UAS\*)'
  Use \*this, which implicitly converts to the required NodeInterfaces,
  behind the existing USE_OLD_TF2_ROS guard so Humble (rclcpp \< 17.0.0)
  keeps the NodeT pointer form. Also initialise locals read from
  parameters before get_parameter() to silence -Wmaybe-uninitialized on
  Lyrical/GCC 15:

  - tgt_system/tgt_component in mavros_uas.cpp
  - send_force in setpoint_accel.cpp

- Merge pull request
  [\#2242](https://github.com/mavlink/mavros/issues/2242) from
  mavlink/followup-terrain-protocol extras: polish terrain protocol
  integration (PR
  [\#2137](https://github.com/mavlink/mavros/issues/2137) followup)

- common: modernize Python packaging to pyproject.toml for all packages

  - mavros: add pyproject.toml, simplify setup.py to shim, trim
    setup.cfg

  \- mavros_examples: add pyproject.toml, simplify setup.py, trim
  setup.cfg, delete ruff.toml (merged into pyproject.toml)

  - mavros: ignore CNL100 flake8 rule (class def without blank line)

- common: reformat py by ruff

- extras: polish terrain protocol integration (PR
  [\#2137](https://github.com/mavlink/mavros/issues/2137) followup)
  Address review comments on merged PR
  [\#2137](https://github.com/mavlink/mavros/issues/2137):

  \- Consolidate terrain Python files into terrain_server/ subpackage
  with single CLI entrypoint
  (node[\|preload\|](##SUBST##|preload|)update\|validate)

  - Use mavros.base.BaseNode for topic namespacing (mavros-py
    integration)

  \- Replace zlib/hex blob with raw srtm_continent_map.bin resource file
  loaded via importlib.resources (no compression, auditable)

  \- Switch TerrainData/TerrainRequest to float64 latitude/longitude
  matching TerrainReport/TerrainCheck (ROS convention)

  - Dedupe doxy blocks in terrain.cpp, add cmath for std::lround

  \- Add proxy support (HTTP/HTTPS) and scheme-configurable
  srtm_data_url for Squid/nginx cache deployments

  \- Fix concurrency bug: move tile downloads to background
  ThreadPoolExecutor so the 5Hz timer callback is never blocked

  - Add strict .hgt size validation after extraction
  - Add click-based CLI with preload/update/validate cache subcommands
  - Revert apm.launch to clean state, create apm_with_terrain.launch

  \- Update AGENTS.md: always cd /ws before colcon, don't use
  --base-paths Co-authored-by: Zeke Sarosi \<zeke.sarosi@gmail.com\>

- Merge pull request
  [\#2137](https://github.com/mavlink/mavros/issues/2137) from
  zekesarosi/ros2 TERRAIN Protocol Integration

- Merge pull request
  [\#2105](https://github.com/mavlink/mavros/issues/2105) from
  mavlink/refactor-router Refactor router

- router: break Endpoint\<-\>Router ref cycle in test teardown
  router-\>endpoints holds each endpoint, and each endpoint-\>parent
  holds the Router back, forming a reference cycle. Combined with
  Mock::AllowLeak, the Router node (a DDS participant) was never
  destroyed between tests, so leaked participants accumulated and
  crashed FastDDS when colcon test ran packages in parallel (the default
  executor). Track created routers in the fixture and clear their
  endpoints before rclcpp::shutdown(), so each participant is destroyed
  while rclcpp is still running. Verified: staggered parallel runs 0/48
  (was 15/48), full colcon test across all packages 0 failures over
  repeated rounds.

- router: cancel startup_delay_timer on destruction ~Router() cancelled
  reconnect_timer and stale_addrs_timer but not startup_delay_timer. The
  one-shot 10ms startup timer fires param_init_once() (via
  shared_from_this()); if the router was destroyed within 10ms of
  construction, the pending timer could fire on a dying node and crash
  during teardown. This made mavros-router-test flaky (SIGSEGV after
  tests passed). Cancel startup_delay_timer alongside the other timers.
  Verified: router test looped 200x with no failures (previously failed
  ~1/16).

- ci: enable coverage job for mavros

- mavros: add stale-address lifecycle test

- mavros: add router fallback and drop-path tests

- mavros: add skippable router stress test

- mavros: use shared io_context in router endpoints

- mavros: modernize router for C++20

- router: reduce critical section mavros: reduce router lock hold time

- move to standard

- Replace AUTOPILOT_CAPACITIES (deprecated) by REQUEST_MESSAGE

- mavros: fix cpplint code style alert

- fix(frame_tf): handle gimbal lock in quaternion_to_rpy, fix \_\_123
  test angles At pitch = ±π/2 the third-row elements m(2,1) and m(2,2)
  are both zero, making atan2(0, 0) undefined for roll and yaw. Add an
  explicit gimbal-lock branch: detect cos_pitch \< 1e-9 and recover the
  one observable degree of freedom (yaw−roll at +π/2, yaw+roll at −π/2)
  while setting roll = 0. Also change the \_\_123 test to use pitch=0.5
  rad (≈28°) instead of 2.0 rad (≈114°). ZYX Euler angles are only
  unique for [\|pitch\|](##SUBST##|pitch|) \< π/2; the old value was
  outside that domain and only passed by coincidence with eulerAngles.
  All 8 quaternion-utils tests pass with the local build.
  Co-Authored-By: Claude Sonnet 4.6 \<noreply@anthropic.com\>

- fix(frame_tf): replace eulerAngles(2,1,0) with atan2-based ZYX
  decomposition in quaternion_to_rpy Eigen::eulerAngles(2,1,0) clamps
  the primary (yaw) angle to \[0, π\]. Any NED heading in (π, 2π) is
  silently remapped to a wrong value, causing vision_pose_estimate to
  report a frozen yaw of ~3.14 rad when the vehicle crosses the π
  boundary (MAVROS
  [\#444](https://github.com/mavlink/mavros/issues/444),
  [\#1472](https://github.com/mavlink/mavros/issues/1472)). Replace with
  the standard ZYX rotation-matrix decomposition using atan2 and asin,
  which recovers yaw in the full (-π, π\] range. Roll and pitch coverage
  is unchanged: \[-π, π\] and \[-π/2, π/2\] respectively. The
  gimbal-lock singularity at pitch ≈ ±90° is an intrinsic ZYX limitation
  unrelated to this bug. Also add a regression test
  (quaternion_to_rpy\_\_yaw_full_circle) that sweeps yaw through all
  integer degrees in \[-179°, 180°\] with fixed small roll/pitch and
  asserts exact round-trip recovery, and update the stale comment in
  quaternion_to_rpy\_\_pm_pi to reflect the remaining limitation.
  Co-Authored-By: Claude Sonnet 4.6 \<noreply@anthropic.com\>

- global_position: fix velocity conversion to ENU

- mavros: ignore intentional cmd shadow lint

- fix uncrustify

- mavros: make UAS executor threads configurable

  - Add MAVROS_UAS_EXECUTOR_THREADS env var to control thread count
  - Log parse results (warnings for invalid values, info for overrides)
  - Enforce minimum of 2 threads when env var is set

- mavros: uncrustify plugin list validation

- mavros: validate plugin list patterns

- fix: use dedicated callback group for blocking services

- fixed the bug

- fix: std::future_error in command.cpp when the set_value() promise
  called twice

- style - apply ament_uncrustify from kilted

- Ensure map_point is init, early return if ECEF conversion fails and
  only update map_origin, ecef_origin is conversion ok

- Sys status: add mutex to M_VehicleInfo vehicles unordered map

- Stop the executor before plugin nodes and subscriptions begin tearing
  down

- check if thread joinable before joining

- mavros_uas change declaration order to ensure the destructor does not
  throw

- do not call parameters_missing_idx.front() if list is empty

- use shared_lock in read-only paths

- use shared_mutex instead of mutex

- add missing mutex lock

- Fix mavros_router segfault with mutex on remote_addrs

- rework

- imu: fix missing hPa to Pa conversion in HIGHRES_IMU handler
  abs_pressure and diff_pressure in HIGHRES_IMU messages are in hPa, but
  sensor_msgs/FluidPressure.fluid_pressure is in Pascals.
  MILLIBAR_TO_PASCAL was already defined but not applied, resulting in
  pressure values 100 times too small. Also adjusted the
  handle_scaled_pressure to use MILLIBAR_TO_PASCAL for consistency
  instead of 100 magic number.

- plugins: re-generate xml

- docs: correct some more typos and spelling erorors

- docs: fix some spelling errors

- docs: trying to parse using libclang

- add atomic completion flag to
  <span class="title-ref">ParamSetOpt</span>

- Contributors: 8to, Alex Bennett, Beniamino Pozzan, Falah Naufal Zaki,
  Luka Filipović, Vladimir Ermakov, Your Name, Zeke Sarosi, apple,
  jonas, mitchellecm7, odraudE31, victor

## 2.14.0 (2025-12-23)

- fix: update GLOBAL_POSITION_INT message type to standard namespace
- Contributors: Davide Iafrate

## 2.13.0 (2025-12-12)

- Uncrustify
- Fix overflow in uas_timesync.cpp synchronise_stamp
- Add test for synchronise_stamp overflow
- examples: fix doc strings, add types
- update packages to format 3
- docs: update installation guide
- regenerate all with cogall.sh, apply ament_uncrustify
- Contributors: Paul Erik Frivold, Vladimir Ermakov

## 2.12.0 (2025-09-14)

- launch: fix python format lint
- cmake: explicit link diagnostic_msgs Fix
  [\#2062](https://github.com/mavlink/mavros/issues/2062)
- mission: switch to latched state qos from custom ones
- include: add common qos profile for latched state topics
- uncrustify to kilted
- DDS equivalent of latched topic for gp_origin topic
- code style fix
- Contributors: ArielSulton, Bruno Celaries, Vladimir Ermakov

## 2.11.0 (2025-09-10)

- launch: load all plugins in uas1

- test: add second UAS into the same container

- router: fix copy-paste error in endpoint loading

- router: fix mavros_node fault introduced by
  [\#2053](https://github.com/mavlink/mavros/issues/2053) Fix
  [\#2055](https://github.com/mavlink/mavros/issues/2055)

- breaking: support mavlink 2025.9.9 move of AUTOPILOT_VERSION to
  standard

- uas: fix old tf2 headers include

- cmake: disable uncrustify for humble

- cmake: update for kilted+, possibly break humble

- regenerate all and uncrustify

- tools: move scripts to use with uv

- Update RouterTest for Router parameters post-constructor.

  - Added startup_delay_timer-\>cancel() to RouterTest::create_node()

  \- Created RouterTest::create_node_no_endpoints() for the two unit
  tests which call Router::set_parameters() to set endpoints.

  \- Converterd Router parameter declaration from an inline functional
  to a standalone function which can be called from
  RouterTest::Create_node_no_endpoints(), and from the timer in the
  constructor

- uncrustify as noted by CI jobs

- Remove extraneous blank line

- unrustify code style fixes

- Put add_on_set_parameters_callback in time-delayed function. Resolves
  bad_weak_ptr issue when starting router as composable node

- Update ArduPlane mode 14 from LAND to AVOID_ADSB.

- Contributors: Aaron Marburg, FAC94, Vladimir Ermakov

## 2.10.1 (2025-06-06)

- fix: display topic on service timeout error
- Fix incorrect macro usage RCLCPP_SMART_PTR_DEFINITIONS eventually is
  expanding to: \#define \_\_RCLCPP_MAKE_UNIQUE_DEFINITION(...)
  template\<typename ... Args\> static
  std::unique_ptr\<\_\_VA_ARGS\_\_\> make_unique(Args && ... args) {
  return std::unique_ptr\<\_\_VA_ARGS\_\_\>(new
  \_\_VA_ARGS\_\_(std::forward\<Args\>(args) ...)); } which is incorrect
  for abstract classes like Endpoint or Plugin
  RCLCPP_SMART_PTR_DEFINITIONS_NOT_COPYABLE is used instead excluding
  make_unique functionality
- Contributors: Emmanuel Ferdman, Mykhailo Kuznietsov

## 2.10.0 (2025-05-05)

- extras: fix odid build

- extras: re-generate all cog scripts

- mavros: fix indentation

- Merge branch 'master' into ros2

  \* master: 1.20.1 update changelog 1.20.0 update changelog update
  mavlink dep branch Add missing std_srvs dependency add param to odom
  plugin add frame_id parameter Fix compile error when compiling with
  gcc 13

- 1.20.1

- update changelog

- fix spelling error

- add new flag

- if

- Address Warnings

- cpplint

- built successfully

- 1.20.0

- update changelog

- add param to odom plugin

- add frame_id parameter

- Contributors: EnderMandS, Michael Carlstrom, Vladimir Ermakov

## 2.9.0 (2024-10-10)

- py-mavros: fix flake8 errors
- py-mavros: reconfigure flake8
- py: isort
- py: black
- py-mavros: reformat with black
- py-mavros: csv escapechar of empty string unsupported since py 3.11
- apply ament_uncrustify --reformat (jazzy)
- Merge pull request
  [\#2000](https://github.com/mavlink/mavros/issues/2000) from
  leocencetti/fix-test-errors Fix test errors in 3x3 covariance test
  cases
- fix: Patch test errors
- Merge pull request
  [\#1998](https://github.com/mavlink/mavros/issues/1998) from
  leocencetti/fix-wrong-covariance-rotation Fix 3x3 covariance matrix
  rotation/transformation
- chore: Fix and reenable covariance rotation tests
- fix: Correct 3x3 covariance matrix rotation
- use GeographicLib::Geoid::ConvertHeight
- fix -Wdeprecated-enum-float-conversion in GeographicLib
- depcrecation errors
- [\#1965](https://github.com/mavlink/mavros/issues/1965): sync format
  of configs
- Contributors: Jacob Dahl, Leonardo Cencetti, Vladimir Ermakov

## 2.8.0 (2024-06-07)

- param: replace old rmw_qos usage

- sys_status: replace rmw_qos too

- command: fix humble condition

- regenerate all using cogall.sh

- command: keep support for humble

- command: fix misprint

- command: replace deprecated rmw_qos

- reformat with jazzy's ament_uncrustify

- Merge branch 'master' into ros2

  \* master: 1.19.0 update changelog gps_global_origin: remove LLA to
  ECEF conversion

- 1.19.0

- update changelog

- gps_global_origin: remove LLA to ECEF conversion gps_global_origin is
  being published as geographic_msgs::GeoPointStamped message, which
  wants LLA format
  <https://docs.ros.org/en/api/geographic_msgs/html/msg/GeoPointStamped.html>
  FIX <https://github.com/mavlink/mavros/issues/1381>

- Update mavlink.py Kept
  [\#569](https://github.com/mavlink/mavros/issues/569) FIXME tag

- Update mavlink.py Fixed bug
  [\#569](https://github.com/mavlink/mavros/issues/569) from mavros.
  Fixed another bug in the building of the ros mavlink message- the seq
  field was not added to the ros mavlink message.

- Contributors: Beniamino Pozzan, Vladimir Ermakov, danielkalmanson

## 1.20.1 (2025-05-05)

## 1.20.0 (2024-10-10)

- add param to odom plugin
- add frame_id parameter
- Contributors: EnderMandS

## 1.19.0 (2024-06-06)

- gps_global_origin: remove LLA to ECEF conversion gps_global_origin is
  being published as geographic_msgs::GeoPointStamped message, which
  wants LLA format
  <https://docs.ros.org/en/api/geographic_msgs/html/msg/GeoPointStamped.html>
  FIX <https://github.com/mavlink/mavros/issues/1381>
- Contributors: Beniamino Pozzan

## 2.7.0 (2024-03-03)

- Merge branch 'master' into ros2

  \* master: 1.18.0 update changelog sys_status.cpp: improve timeout
  code sys_status.cpp: Add a SYS_STATUS message publisher \[camera
  plugin\] Fix image_index and capture_result not properly filled Fix
  missing semi-colon GPS_STATUS Plugin: Fill in available messages for
  ROS1 legacy

- 1.18.0

- update changelog

- move /conn parameters to /sys and /time

- sys_status.cpp: improve timeout code \# Conflicts: \#
  mavros/src/plugins/sys_status.cpp

- sys_status.cpp: Add a SYS_STATUS message publisher

- Removed warning from geometry2 header

- Fix PR 1922 regarding EVENT message

- use synchronise_stamp to create stamp

- new checksum for event enum

- remove event_time_boot_ms, fill stamp instead

- handle events

- fix mav service call and wp load

- Remove hardcoded namespace from px4_pluginlists

- Remove hardcoded namespace from px4_config

- Define <span id="frd">frd</span> frames in odom plugin based on
  parent/child frame parametrs

- Define parameters for base_link, odom, map frames

- Contributors: Alejandro Hernández Cordero, Dr.-Ing. Amilcar do Carmo
  Lucas, Mattia Giurato, Mohamed Abdelkader, Vladimir Ermakov, elgarbe,
  sathak93, victor

## 1.18.0 (2024-03-03)

- sys_status.cpp: improve timeout code
- sys_status.cpp: Add a SYS_STATUS message publisher
- Contributors: Dr.-Ing. Amilcar do Carmo Lucas

## 2.6.0 (2023-09-09)

- fix build warnings tf2_eigen.h

- switch to use tf2_eigen.hpp, but that drops support for EOL distros

- fix ament_cpplint

- reformat python code with black

- msgs: move generator code

- ament uncrustify

- Merge branch 'master' into ros2

  \* master: 1.17.0 update changelog cog: regenerate all Bugfix/update
  map origin with home position
  ([\#1892](https://github.com/mavlink/mavros/issues/1892)) mavros:
  Remove extra ';' mavros_extras: Fix some init order warnings Suppress
  warnings from included headers 1.16.0 update changelog made it such
  that the gp_origin topic published latched. use hpp instead of
  deprecated .h pluginlib headers

- 1.17.0

- update changelog

- cog: regenerate all

- local takeoff and land topics
  ([\#1890](https://github.com/mavlink/mavros/issues/1890))

  - local takeoff and land topics
  - vector3 position type, rename to TOLLocal
  - remove auto include line

- Bugfix/update map origin with home position
  ([\#1892](https://github.com/mavlink/mavros/issues/1892))

  - Update map origin with home position
  - Uncrustify

  \* Revert "Uncrustify" This reverts commit
  f1387c79c7670cc241986586436e3da43842e877.

  \* Change to relative topic ---------Co-authored-by: Natalia Molina
  \<molina-<munoz@wingcopter.com>\>

- Merge pull request
  [\#1865](https://github.com/mavlink/mavros/issues/1865) from
  scoutdi/warnings Fix / suppress some build warnings

- mavros: Remove extra ';'

- Suppress warnings from included headers

- 1.16.0

- update changelog

- Merge pull request
  [\#1829](https://github.com/mavlink/mavros/issues/1829) from
  snwu1996/latched_gp_origin_pub Made it such that the gp_origin topic
  publisher is latched.

- made it such that the gp_origin topic published latched.

- Merge pull request
  [\#1817](https://github.com/mavlink/mavros/issues/1817) from
  lucasw/pluginlib_hpp use hpp instead of deprecated .h pluginlib
  headers

- use hpp instead of deprecated .h pluginlib headers

- Contributors: Ido Guzi, Lucas Walter, Morten Fyhn Amundsen, Shu-Nong
  Wu, Vladimir Ermakov, natmol

## 2.5.0 (2023-05-05)

- Merge pull request
  [\#1852](https://github.com/mavlink/mavros/issues/1852) from
  robobe/fix-mavlink-header-stamp Fix mavlink header stamp in
  convert_to_rosmsg method
- Delete test_convert_to_rosmsg.py
- fix flake8
- fix flake8
- fix conver_to_rosmsg method fix header stamp field move from
  rclpy.Time to builtin_interfaces Time message
- Merge branch 'mavlink_payload64_fix' into ros2
- Merge pull request
  [\#1851](https://github.com/mavlink/mavros/issues/1851) from
  robobe/mavlink_payload64_fix cast payload_octest to int
- cast payload_octest to int test script ,
- Merge pull request
  [\#1838](https://github.com/mavlink/mavros/issues/1838) from
  vacabun/launch_namespace_fix fix ROS2 launch parameters namespace and
  name.
- fix plugin denylist allowlist name, and fix parameters namespace.
- Merge pull request
  [\#1835](https://github.com/mavlink/mavros/issues/1835) from
  vacabun/multi_uas_launch_fix Multi-UAS launch
- Merge branch 'ros2' into multi_uas_launch_fix
- Merge pull request
  [\#1836](https://github.com/mavlink/mavros/issues/1836) from
  eMrazSVK/ros2 Fix apm_pluginlist.yaml and apm.launch
- naming
- Fix apm config and launch ROS2
- Remove duplicate parameters
- fix parameters name tgt_system and tgt_component and add multi-uas
  launch.
- Merge pull request
  [\#1834](https://github.com/mavlink/mavros/issues/1834) from
  vacabun/px4_launch_fix fix px4 launch file for ROS2
- change plugin odom parameters in apm launch.
- 1.Change part of parameters to be flat In ROS2. 2.Remove plugin
  safety_area in launch parameters file.
- remove event_launcher.yaml mavlink_bridge.launch
- remove file 'apm2.lunch'.
- fix apm launch files to ROS2.
- fix plugin distance_sensor parses yaml from string parameter.
- fix px4 launch file on ROS2.
- Merge pull request
  [\#1833](https://github.com/mavlink/mavros/issues/1833) from
  lopsided98/ftp-segfault plugins: ftp: fix null pointer dereference
- plugins: ftp: fix null pointer dereference df4e529 mistakenly switched
  PayloadHeader::data from using a non-standards compliant (but accepted
  by most compilers) flexible array to a pointer. This resulted in an
  attempt to dereference the uninitialized contents of the array. This
  patch eliminates PayloadHeader::data and instead makes
  FTPRequest::data() use pointer arithmetic to get the data buffer from
  within the payload buffer.
- Contributors: Ben Wolsieffer, Eduard Mraz, Vladimir Ermakov, robo,
  robobe, vacabun

## 2.4.0 (2022-12-30)

- ci: ignore xml lib warn

- Merge branch 'master' into ros2

  \* master: 1.15.0 update changelog ci: update actions Implement debug
  float array handler mavros_extras: Fix a sequence point warning
  mavros_extras: Fix a comparison that shouldn't be bitwise mavros: Fix
  some warnings mavros_extras: Fix buggy check for lat/lon ignored
  libmavconn: fix MAVLink v1.0 output selection

- 1.15.0

- update changelog

- Merge pull request
  [\#1806](https://github.com/mavlink/mavros/issues/1806) from
  scoutdi/fix-some-warnings mavros: Fix some warnings

- mavros: Fix some warnings

- Contributors: Morten Fyhn Amundsen, Vladimir Ermakov

## 2.3.0 (2022-09-24)

- extras: fix linter errors

- mavros: remove custom find script, re-generate

- Merge branch 'master' into ros2

  \* master: 1.14.0 update changelog scripts: waypoint and param files
  are text, not binary libmavconn: fix MAVLink v1.0 output selection
  plugins: add guided_target to accept offboard position targets add
  cmake module path for geographiclib on debian based systems use
  already installed FindGeographicLib.cmake

- 1.14.0

- update changelog

- scripts: waypoint and param files are text, not binary Fix
  [\#1784](https://github.com/mavlink/mavros/issues/1784)

- Merge pull request
  [\#1780](https://github.com/mavlink/mavros/issues/1780) from
  snktshrma/master guided_target: accept position-target-global-int
  messages

- plugins: add guided_target to accept offboard position targets Update
  guided_target.cpp Update guided_target.cpp Update mavros_plugins.xml
  Update CMakeLists.txt Added offboard_position.cpp Update
  apm_config.yaml Update offboard_position.cpp Update
  offboard_position.cpp Rename offboard_position.cpp to
  guided_target.cpp Update CMakeLists.txt Update mavros_plugins.xml
  Update apm_config.yaml Update guided_target.cpp

- Merge pull request
  [\#1775](https://github.com/mavlink/mavros/issues/1775) from
  acxz/find-geographiclib use already installed FindGeographicLib.cmake

- add cmake module path for geographiclib on debian based systems

- Merge pull request
  [\#1771](https://github.com/mavlink/mavros/issues/1771) from
  alehed/fix/update_comment Put correct version in comment

- Put correct version in comment Now that the change has been merged
  into master in pymavlink, it will be in the next tagged release.

- Contributors: Alexander Hedges, Sanket Sharma, Vladimir Ermakov, acxz

## 2.2.0 (2022-06-27)

- extras: fix build

- Merge branch 'master' into ros2

  \* master: mount_control.cpp: detect MOUNT_ORIENTATION stale messages
  ESCTelemetryItem.msg: correct RPM units apm_config.yaml: add mount
  configuration sys_status.cpp fix free memory for values \> 64KiB
  uncrustify cellular_status.cpp Add CellularStatus plugin and message
  \*\_config.yaml: document usage of multiple batteries diagnostics
  sys_status.cpp: fix compilation sys_status.cpp: support diagnostics on
  up-to 10 batteries sys_status.cpp: do not use harcoded constants
  sys_status.cpp: Timeout on MEMINFO and HWSTATUS mavlink messages and
  publish on the diagnostics sys_status.cpp: fix enabling of mem_diag
  and hwst_diag sys_status.cpp: Do not use battery1 voltage as voltage
  for all other batteries (bugfix). sys_status.cpp: ignore sys_status
  mavlink messages from gimbals mount_control.cpp: use mount_nh for
  params to keep similarities with other plugins set diag settings
  before add() sys_status.cpp: remove deprecated BATTERY2 mavlink
  message support Mount control plugin: add configurable diagnostics
  Bugfix: increment_f had no value asigned when input LaserScan was
  bigger than obstacle.distances.size() Bugfix: wrong interpolation when
  the reduction ratio (scale_factor) is not integer. Disable
  startup_px4_usb_quirk in px4_config.yaml

- cmake: style fix

- cmake: downgrade to C++17 as 20 breaks something in rclcpp

- pylib: fix flake8 for checkid

- cmake: hide -std=c++2a

- Merge pull request
  [\#1752](https://github.com/mavlink/mavros/issues/1752) from
  alehed/fix/make_compatible_with_mavlink_pr_666 Make compatible with
  pymavlink type annotations PR

- Make compatible with pymavlink type annotations PR In that PR, the
  attribute name is changed to msgname due to conflicts with message
  instance variables.

## 1.17.0 (2023-09-09)

- cog: regenerate all

- Bugfix/update map origin with home position
  ([\#1892](https://github.com/mavlink/mavros/issues/1892))

  - Update map origin with home position
  - Uncrustify

  \* Revert "Uncrustify" This reverts commit
  f1387c79c7670cc241986586436e3da43842e877.

  \* Change to relative topic ---------Co-authored-by: Natalia Molina
  \<molina-<munoz@wingcopter.com>\>

- Merge pull request
  [\#1865](https://github.com/mavlink/mavros/issues/1865) from
  scoutdi/warnings Fix / suppress some build warnings

- mavros: Remove extra ';'

- Suppress warnings from included headers

- Contributors: Morten Fyhn Amundsen, Vladimir Ermakov, natmol

## 1.16.0 (2023-05-05)

- Merge pull request
  [\#1829](https://github.com/mavlink/mavros/issues/1829) from
  snwu1996/latched_gp_origin_pub Made it such that the gp_origin topic
  publisher is latched.
- made it such that the gp_origin topic published latched.
- Merge pull request
  [\#1817](https://github.com/mavlink/mavros/issues/1817) from
  lucasw/pluginlib_hpp use hpp instead of deprecated .h pluginlib
  headers
- use hpp instead of deprecated .h pluginlib headers
- Contributors: Lucas Walter, Shu-Nong Wu, Vladimir Ermakov

## 1.15.0 (2022-12-30)

- Merge pull request
  [\#1806](https://github.com/mavlink/mavros/issues/1806) from
  scoutdi/fix-some-warnings mavros: Fix some warnings
- mavros: Fix some warnings
- Contributors: Morten Fyhn Amundsen, Vladimir Ermakov

## 1.14.0 (2022-09-24)

- scripts: waypoint and param files are text, not binary Fix
  [\#1784](https://github.com/mavlink/mavros/issues/1784)
- Merge pull request
  [\#1780](https://github.com/mavlink/mavros/issues/1780) from
  snktshrma/master guided_target: accept position-target-global-int
  messages
- plugins: add guided_target to accept offboard position targets Update
  guided_target.cpp Update guided_target.cpp Update mavros_plugins.xml
  Update CMakeLists.txt Added offboard_position.cpp Update
  apm_config.yaml Update offboard_position.cpp Update
  offboard_position.cpp Rename offboard_position.cpp to
  guided_target.cpp Update CMakeLists.txt Update mavros_plugins.xml
  Update apm_config.yaml Update guided_target.cpp
- Merge pull request
  [\#1775](https://github.com/mavlink/mavros/issues/1775) from
  acxz/find-geographiclib use already installed FindGeographicLib.cmake
- add cmake module path for geographiclib on debian based systems
- Merge pull request
  [\#1744](https://github.com/mavlink/mavros/issues/1744) from
  amilcarlucas/pr_gimbal_diagnostics_fixes mount_control.cpp: detect
  MOUNT_ORIENTATION stale messages
- mount_control.cpp: detect MOUNT_ORIENTATION stale messages correct
  MountConfigure response success correct constructor initialization
  order some gimbals send negated/inverted angle measurements, correct
  that to obey the MAVLink frame convention using run-time parameters
- Update global_position.py
- Merge pull request
  [\#1745](https://github.com/mavlink/mavros/issues/1745) from
  antonyramsy/ros2 fix subscribe_raw_salellites typo
- fix subscribe_raw_salellites typo subscribe_raw_salellites -\>
  subscribe_raw_satellites
- Merge pull request
  [\#1743](https://github.com/mavlink/mavros/issues/1743) from
  amilcarlucas/pr_apm_config apm_config.yaml: add mount configuration
- apm_config.yaml: add mount configuration
- Merge pull request
  [\#1732](https://github.com/mavlink/mavros/issues/1732) from
  amilcarlucas/pr-meminfo-fix MEMINFO fixes
- sys_status.cpp fix free memory for values \> 64KiB
- Merge pull request
  [\#1716](https://github.com/mavlink/mavros/issues/1716) from
  amilcarlucas/avoid-harcoded-values sys_status.cpp: do not use harcoded
  constants
- Merge pull request
  [\#1711](https://github.com/mavlink/mavros/issues/1711) from
  amilcarlucas/diagnose-up-to-n-batteries Diagnose up-to 10 batteries
- \*\_config.yaml: document usage of multiple batteries diagnostics
- sys_status.cpp: fix compilation
- sys_status.cpp: support diagnostics on up-to 10 batteries Uses as many
  battery monitors as the user specified in min_voltage parameter. Add
  myself as a contributor, this is not my first patch to this file
- Merge pull request
  [\#1712](https://github.com/mavlink/mavros/issues/1712) from
  amilcarlucas/fix-disabled-diagnostics sys_status.cpp: fix enabling of
  mem_diag and hwst_diag
- sys_status.cpp: do not use harcoded constants
- sys_status.cpp: Timeout on MEMINFO and HWSTATUS mavlink messages and
  publish on the diagnostics Use atomic variable to prevent potential
  threading problems
- sys_status.cpp: fix enabling of mem_diag and hwst_diag
- Merge pull request
  [\#1704](https://github.com/mavlink/mavros/issues/1704) from
  amilcarlucas/correct-bat-voltages sys_status.cpp: Do not use battery1
  voltage for all batteries.
- sys_status.cpp: Do not use battery1 voltage as voltage for all other
  batteries (bugfix). Support both cell and total voltages above 65V
  Support up-to 14S batteries If available, add cell voltage information
  to the battery diagnostic
- Merge pull request
  [\#1707](https://github.com/mavlink/mavros/issues/1707) from
  amilcarlucas/ignore-gimbal-sys-status sys_status.cpp: ignore
  sys_status mavlink messages from gimbals
- sys_status.cpp: ignore sys_status mavlink messages from gimbals
- Merge pull request
  [\#1703](https://github.com/mavlink/mavros/issues/1703) from
  amilcarlucas/remove-deprecated-battery2 sys_status.cpp: remove
  deprecated BATTERY2 mavlink message support
- sys_status.cpp: remove deprecated BATTERY2 mavlink message support
- Merge pull request
  [\#1696](https://github.com/mavlink/mavros/issues/1696) from
  okalachev/patch-2 Disable startup_px4_usb_quirk in px4_config.yaml
- Disable startup_px4_usb_quirk in px4_config.yaml
- Contributors: Alexander Hedges, Dr.-Ing. Amilcar do Carmo Lucas,
  Karthik Desai, Oleg Kalachev, Vladimir Ermakov, antonyramsy

## 2.1.1 (2022-03-02)

- Merge pull request
  [\#1717](https://github.com/mavlink/mavros/issues/1717) from
  rob-clarke/fix--sys-status-callbacks Maybe fix sys status callbacks
- uncrustify
- Cleanup for pr
- Initialise common client
- Add debug
- Use common client Add debug
- plugins: Fix misprint Fix
  [\#1709](https://github.com/mavlink/mavros/issues/1709)
- Contributors: Rob Clarke, Vladimir Ermakov

## 2.1.0 (2022-02-02)

- plugin: sys_status: Add temporary hack from @Michel1968
  <https://github.com/mavlink/mavros/issues/1588#issuecomment-1027699924>

- py-lib: make linters happy again

- py-lib: fix WPL loading

- py-lib: reformat with black, fix WPL

- py-lib: gracefull exiting - need to join to spinner thread

- py-lib: debug shutdown call

- py-lib: fix checkid

- sys: place service servers to separate callback group

- plugins: fix topic names to use prefix for namespaced ones

- py-lib: fix import

- uas: fix linter warnings

- uas: set executor timeout to 1s

- uas: use custom executor derived from MultiThreadedExecutor one

- uas: fix lambda

- ci: fix several lint warnings

- uas: log amount of executor threads

- command: add request header for possible future use

- Merge branch 'master' into ros2

  \* master: 1.13.0 update changelog py-lib: fix compatibility with py3
  for Noetic re-generate all coglets test: add checks for
  ROTATION_CUSTOM lib: Fix rotation search for CUSTOM Removed CamelCase
  for class members. Publish to "report" More explicitly state
  "TerrainReport" to allow for future extension of the plugin to support
  other terrain messages Fixed callback name to match
  <span class="title-ref">handle\_{MESSAGE_NAME.lower()}</span>
  convention Add extra MAV_FRAMES to waypoint message as defined in
  <https://mavlink.io/en/messages/common.html> Fixed topic names to
  match more closely what other plugins use. Fixed a typo. Add plugin
  for reporting terrain height estimate from FCU 1.12.2 update changelog
  Set time/publish_sim_time to false by default plugin: setpoint_raw:
  move getParam to initializer extras: trajectory: backport
  [\#1667](https://github.com/mavlink/mavros/issues/1667)

- 1.13.0

- update changelog

- Merge pull request
  [\#1690](https://github.com/mavlink/mavros/issues/1690) from
  mavlink/fix-enum_sensor_orientation Fix enum sensor_orientation

- py-lib: fix compatibility with py3 for Noetic

- test: add checks for ROTATION_CUSTOM

- lib: Fix rotation search for CUSTOM Fix
  [\#1688](https://github.com/mavlink/mavros/issues/1688).

- 1.12.2

- update changelog

- Merge pull request
  [\#1672](https://github.com/mavlink/mavros/issues/1672) from
  okalachev/patch-1 Set time/publish_sim_time to false by default

- Set time/publish_sim_time to false by default

- Merge pull request
  [\#1669](https://github.com/mavlink/mavros/issues/1669) from
  Hs293Go/master plugin: setpoint_raw: move getParam to initializer

- plugin: setpoint_raw: move getParam to initializer Repeatedly getting
  the thrust_scaling parameter in a callback that can be invoked from a
  fast control loop may fail spuriously and trigger a fatal error

- Merge pull request
  [\#1670](https://github.com/mavlink/mavros/issues/1670) from
  windelbouwman/fix-uninitialized-struct-member Fix spurious bug because
  class field was uninitialized.

- Fix spurious bug because class field was uninitialized.

- Merge branch 'master' into ros2

  \* master: 1.12.1 update changelog mavconn: fix connection issue
  introduced by [\#1658](https://github.com/mavlink/mavros/issues/1658)
  mavros_extras: Fix some warnings mavros: Fix some warnings

- 1.12.1

- update changelog

- mavconn: fix connection issue introduced by
  [\#1658](https://github.com/mavlink/mavros/issues/1658)

- Merge pull request
  [\#1660](https://github.com/mavlink/mavros/issues/1660) from
  scoutdi/fix-warnings Fix warnings

- mavros: Fix some warnings

- Contributors: Morten Fyhn Amundsen, Oleg Kalachev, Vladimir Ermakov,
  Windel Bouwman, hs293go

## 2.0.5 (2021-11-28)

- fix some build warnings; drop old copter vis

- router: fix [\#1655](https://github.com/mavlink/mavros/issues/1655):
  use MAVConnInterface::connect() from
  [\#1658](https://github.com/mavlink/mavros/issues/1658)

- Merge branch 'master' into ros2

  \* master: 1.12.0 update changelog Fix multiple bugs lib: fix mission
  frame debug print extras: distance_sensor: revert back to zero
  quaternion

- 1.12.0

- update changelog

- Merge pull request
  [\#1658](https://github.com/mavlink/mavros/issues/1658) from
  asherikov/as_bugfixes Fix multiple bugs

- Fix multiple bugs

  - fix bad_weak_ptr on connect and disconnect
  - introduce new API to avoid thread race when assigning callbacks

  \- fix uninitialized variable in TCP client constructor which would
  randomly block TCP server This is an API breaking change: if client
  code creates connections using make_shared\<\>() instead of
  open_url(), it is now necessary to call new connect() method
  explicitly.

- extras: fix some more lint warns

- plugin: fix some compile warnings

- cmake: require C++20 to build all modules

- extras: port distance_sensor plugin

- lib: ignore MAVPACKED-related warnings from mavlink

- lib: fix mission frame debug print

- msgs: update conversion header

- Merge branch 'master' into ros2

  \* master: 1.11.1 update changelog lib: fix build

- 1.11.1

- update changelog

- lib: fix build

- Merge branch 'master' into ros2

  \* master: 1.11.0 update changelog lib: fix ftf warnings msgs: use
  pragmas to ignore unaligned pointer warnings extras: landing_target:
  fix misprint msgs: fix convert const plugin: setpoint_raw: fix
  misprint msgs: try to hide 'unaligned pointer' warning plugin: sys:
  fix compillation error plugin: initialize quaternions with identity
  plugin: sys: Use wall timers for connection management Use meters for
  relative altitude distance_sensor: Initialize sensor orientation
  quaternion to zero Address review comments Add camera plugin for
  interfacing with mavlink camera protocol

- 1.11.0

- update changelog

- lib: fix ftf warnings

- plugin: setpoint_raw: fix misprint

- plugin: sys: fix compillation error

- plugin: initialize quaternions with identity Eigen::Quaternion\[d\|f\]
  () does not initialize with zeroes or identity. So we must initialize
  with identity vector objects that can be left unassigned. Related to
  [\#1652](https://github.com/mavlink/mavros/issues/1652)

- plugin: sys: Use wall timers for connection management Fixes
  [\#1629](https://github.com/mavlink/mavros/issues/1629)

- Merge pull request
  [\#1651](https://github.com/mavlink/mavros/issues/1651) from
  Jaeyoung-Lim/pr-image-capture-plugin Add camera plugin for interfacing
  with mavlink camera protocol

- Add camera plugin for interfacing with mavlink camera protocol Add
  camera image captured message for handling camera trigger information

- extras: port log_transfer

- Contributors: Alexander Sherikov, Jaeyoung-Lim, Vladimir Ermakov

## 2.0.4 (2021-11-04)

- Merge branch 'master' into ros2

  \* master: 1.10.0 prepare release

- 1.10.0

- prepare release

- extras: port esc_status plugin

- plugins: update metadata xml

- mavros: port mav_controller_output plugin

- Merge branch 'master' into ros2

  \* master: (25 commits) Remove reference Catch std::length_error in
  send_message Show ENOTCONN error instead of crash Tunnel: Check for
  invalid payload length Tunnel.msg: Generate enum with cog
  mavros_extras: Create tunnel plugin mavros_msgs: Add Tunnel message
  MountControl.msg: fix copy-paste sys_time.cpp: typo sys_time: publish
  /clock for simulation times 1.9.0 update changelog Spelling
  corrections Changed OverrideRCIn to 18 channels This adds
  functionality to erase all logs on the SD card via mavlink publish
  BATTERY2 message as /mavros/battery2 topic Mavlink v2.0 specs for
  RC_CHANNELS_OVERRIDE accepts upto 18 channels. The plugin publishes
  channels 9 to 18 if the FCU protocol version is 2.0 Added
  NAV_CONTROLLER_OUTPUT Plugin Added GPS_INPUT plugin Update esc_status
  plugin with datatype change on MAVLink. ...

- Merge pull request
  [\#1631](https://github.com/mavlink/mavros/issues/1631) from
  shubham-shahh/ros2 rectified spelling and gramatical errors

- Update mission_protocol_base.cpp

- Update test_uas.cpp

- Update setpoint_raw.cpp

- Update param.cpp

- Update param.cpp

- Update mission_protocol_base.cpp

- Update ftp.cpp

- Update command.cpp

- Update param.py

- Merge pull request
  [\#1626](https://github.com/mavlink/mavros/issues/1626) from
  valbok/crash_on_shutdown Show ENOTCONN error instead of crash on
  socket's shutdown

- Merge pull request
  [\#1627](https://github.com/mavlink/mavros/issues/1627) from
  marcelino-pensa/bug/ma-prevent-race-condition Node dying when calling
  /mavros/param/pull

- Remove reference

- Catch std::length_error in send_message Instead of crashing the
  process

- Merge pull request
  [\#1623](https://github.com/mavlink/mavros/issues/1623) from
  amilcarlucas/pr/more-typo-fixes More typo fixes

- sys_time.cpp: typo

- Merge pull request
  [\#1622](https://github.com/mavlink/mavros/issues/1622) from
  dayjaby/sys_time_pub_clock sys_time: publish /clock for simulation
  times

- sys_time: publish /clock for simulation times

- 1.9.0

- update changelog

- Merge pull request
  [\#1616](https://github.com/mavlink/mavros/issues/1616) from
  amilcarlucas/pr/RC_CHANNELS-mavlink2-extensions Mavlink v2.0 specs for
  RC_CHANNELS_OVERRIDE accepts upto 18 channels.…

- Changed OverrideRCIn to 18 channels

- Merge pull request
  [\#1617](https://github.com/mavlink/mavros/issues/1617) from
  amilcarlucas/pr/NAV_CONTROLLER_OUTPUT-plugin Added
  NAV_CONTROLLER_OUTPUT Plugin

- Merge pull request
  [\#1619](https://github.com/mavlink/mavros/issues/1619) from
  amilcarlucas/pr/BATTERY2-topic publish BATTERY2 message as
  /mavros/battery2 topic

- publish BATTERY2 message as /mavros/battery2 topic

- Mavlink v2.0 specs for RC_CHANNELS_OVERRIDE accepts upto 18 channels.
  The plugin publishes channels 9 to 18 if the FCU protocol version is
  2.0

- Added NAV_CONTROLLER_OUTPUT Plugin

- Merge branch 'master' into master

- plugins: fix lint error

- extras: fix build, add UAS::send_massage(msg, compid)

- extras: port companion_process_status

- style: apply ament_uncrustify --reformat

- Merge branch 'master' into ros2

  \* master: extras: esc_telemetry: fix build extras: fix esc_telemetry
  centi-volt/amp conversion extras: uncrustify all plugins plugins:
  reformat xml extras: reformat plugins xml extras: fix apm
  esc_telemetry msgs: fix types for apm's esc telemetry actually
  allocate memory for the telemetry information fixed some compile
  errors added esc_telemetry plugin Reset calibration flag when
  re-calibrating. Prevent wrong data output. Exclude changes to launch
  files. Delete debug files. Apply uncrustify changes. Set progress
  array to global to prevent erasing data. Move Compass calibration
  report to extras. Rewrite code based on instructions. Remove extra
  message from CMakeLists. Add message and service definition. Add
  compass calibration feedback status. Add service to call the 'Next'
  button in calibrations.

- plugins: reformat xml

- mavros_extras: ported landing_target plugin to ros2

- sanitized code

- Exclude changes to launch files.

- Delete debug files.

- Apply uncrustify changes.

- Move Compass calibration report to extras. Rewrite code based on
  instructions.

- Add compass calibration feedback status. Add service to call the
  'Next' button in calibrations.

- Contributors: André Filipe, BV-OpenSource, David Jablonski, Dr.-Ing.
  Amilcar do Carmo Lucas, Karthik Desai, Marcelino Almeida, Shubham
  Shah, Val Doroshchuk, Vladimir Ermakov

## 2.0.3 (2021-06-20)

- param: fix Foxy build
- Contributors: Vladimir Ermakov

## 2.0.2 (2021-06-20)

- mavros: fix run on Galactic
- plugin: param:
  [\#1579](https://github.com/mavlink/mavros/issues/1579): fix cpplint
  warnings
- plugin: param:
  [\#1579](https://github.com/mavlink/mavros/issues/1579): implement std
  parameter events
- plugin: param:
  [\#1579](https://github.com/mavlink/mavros/issues/1579): rewrite
  plugin to implement standard parameter services
- plugin: add ability to set node options
- lib: fix lint error
- plugin: fix build error
- lib: fix reorder warnings
- lib: fix ftf compilation warnings
- Contributors: Vladimir Ermakov

## 2.0.1 (2021-06-06)

- readme: update source build instruction

- Merge branch 'master' into ros2

  \* master: readme: update 1.8.0 update changelog Create
  semgrep-analysis.yml Create codeql-analysis.yml

- 1.8.0

- update changelog

- Contributors: Vladimir Ermakov

## 2.0.0 (2021-05-28)

- pylib: fixing pep257 errors

- pylib: fixing pep257 errors

- pylib: fixing pep257 errors

- pylib: fixing pep257 errors

- pylib: fix flake8

- pylib: fixing lint erorrs

- includes: include tf2 buffer

- pylib: fix ftp, add flags to wp

- pylib: port mavftp

- test: fix ParamDict test, yapf

- pylib: fix wp load/dump file

- pylib: port mavwp

- pylib: fix param plugin

- pylib: port mavparam

- pylib: add uas settings accessor

- pylib: fix set_mode

- plugin: fix sys_status ~/set_mode service

- pylib: porting mavsys

- pylib: fix checkid

- pylib: port checkid

- pylib: force-create mav script entry point, why console_scripts didn't
  work?

- pylib: small fix for setup

- pylib: fix mavcmd trigger

- pylib: move cmd check to utils

- pylib: move wait flag to global group

- pylib: port mavsafety, drop safetyarea as it completely outdated

- pylib: fix script path

- pylib: wait for services by default

- pylib: add local position plugin

- pylib: port all mavcmd

- pylib: port most of mavcmd

- pylib: start porting mavcmd

- pylib: fix loading

- pylib: port ftp

- pylib: port mavlink helpers

- pylib: port setpoint plugin

- pylib: remove event_lanucher, ros2 should have different way to do the
  same

- pylib: test ParamFile

- pylib: test ParamDict

- pylib: port param

- pylib: add system module

- pylib: fix loading

- pylib: apply yapf

- tests: add simple plan file

- msgs: update command codes

- pylib: move to support ament_python

- pylib: start porting

- plugins: fix all cpplint errors

- plugins: fix some cpplint errors

- test: fix cpplint errors

- lib: fix lint errors

- lib: fixing cpplint

- plugins: waypoint: fix parameter exception

- plugins: geofence: port to ros2

- plugins: rallypoint: port to ros2

- plugins: waypoint: port to ros2

- plugins: mission base ported to ros2

- plugins: mission: noe step further

- mission proto: start port

- mavros: make cpplint happy about includes

- tests: make cpplint happy

- mavros: make cpplint happy

- lib: uncrustify

- Merge branch 'master' into ros2

  \* master: ci: github uses yaml parser which do not support anchors.
  surprise, surprise! ci: install geographiclib datasets extras:
  [\#1370](https://github.com/mavlink/mavros/issues/1370): set obstacle
  aangle offset lib: ftf: allow both Quaterniond and Quaternionf for
  quaternion_to_mavlink() extras: distance_sensor: rename param for
  custom orientation, apply uncrustify px4_config: Add distance_sensor
  parameters distance_sensor: Add horizontal_fov_ratio,
  vertical_fov_ratio, sensor_orientation parameters distance_sensor:
  Fill horizontal_fov, vertical_fov, quaternion

- lib: ftf: allow both Quaterniond and Quaternionf for
  quaternion_to_mavlink()

- extras: distance_sensor: rename param for custom orientation, apply
  uncrustify

- px4_config: Add distance_sensor parameters

- lib: fix misprint

- plugins: param:
  [\#1567](https://github.com/mavlink/mavros/issues/1567): use
  parameters qos

- lib: more lint...

- lib: fix more linter warnings

- lib: fix some linter warnings

- lib: fix some linter warnings

- router: fix lint error, it invalidated after erase

- plugins: ftp: disable ll debug

- plugins: param: add use_sim_time to excluded ids

- plugins: param: set only allowed posparam

- plugins: param: ported to ros2

- plugins: ftp: port to ros2

- plugins: setpoint_position: port to ros2

- plugins: setpoint_attitude: port to ros2

- Merge branch 'master' into ros2

  \* master: convert whole expression to mm

- convert whole expression to mm

- plugins: setpoint_trajectory: port to ros2

- plugins: setpoint_velocity: port to ros2

- plugins: setpoint_accel: port to ros2

- plugins: setpoint_raw: fix sefgault

- plugins: setpoint_raw: port to ros2

- plugins: imu: port to ros2

- plugins: global_position: port to ros2

- plugin: local_position: port to ros2

- plugins: wind_estimation: port to ros2

- plugins: rc_io: port to ros2

- plugins: port manual_control

- plugins: home_position: port to ros2

- plugins: sys_status: update set_message_interval

- plugins: sys_status: implement autopilot version request

- plugins: port command to ros2

- uas: add eigen aligned allocator

- plugin: altitude: port to ros2

- uas: add convinient helpers

- plugins: actuator_control: port to ros2

- uas: fix some more lint errors

- uas: fix some lint errors

- plugin: sys_status: fix some lint errors

- plugins: port sys_time

- Merge branch 'master' into ros2

  \* master: 1.7.1 update changelog re-generate all pymavlink enums
  1.7.0 update changelog

- plugins: sys_status: fix connection timeout

- lib: update cog to match ament-uncrustify

- plugins: sys_status: fixing mav_type

- plugins: sys_state: declare parameters

- plugins: sys_state: ported most of things

- plugins: sys_status: port most of the parts

- plugins: start porting sys_status

- plugins: generate description xml

- plugins: port dummy

- mavros: generate plugin list

- Merge branch 'master' into ros2

  \* master: msgs: re-generate the code lib: re-generate the code
  plugins: mission: re-generate the code MissionBase: correction to file
  information MissionBase: add copyright from origional waypoint.cpp
  uncrustify whitespace add rallypoint and geofence plugins to mavros
  plugins xml add rallypoint and geofence plugins to CMakeList Geofence:
  add geofence plugin Rallypoint: add rallypoint plugin Waypoint:
  inherit MissionBase class for mission protocol MissionBase: breakout
  mission protocol from waypoint.cpp README: Update PX4 Autopilot
  references Fix <https://github.com/mavlink/mavros/issues/849>

- uas: test multiple handlers for same message

- uas: implement test for plugin message router

- uas: fix is_plugin_allowed truth table

- uas: initial unittest

- uas: implement tf helpers

- uas: add parameters callback, testing helper

- node: disable intra process messaging because it's throws errors

- uas: it's compilling!

- uas: still fixing build...

- uas: split uas_data.cpp into smaller units

- uas: fix misprints

- uas: initial implementation porting

- uas: style fixes in headers

- uas: update plugin base class, add registration macro

- uas: begin implementation

- router: use common format for address

- router: add source id to UAS frame_id

- mavros_node: that binary would be similar to old mavros v1 node

- router: fix conponent loading

- router: add test for Endpoint::recv_message

- router: rename mavlink to/from to source/sink, i think that terms more
  descriptive

- router: add diagnostics updater

- router: fix incorrect get_msg_byte

- router: trying to deal with mock cleanup checks

- router: initial import of the test

- router: catch open erros on ROSEndpoint

- router: catch DeviceError

- router: remove debugging printf's

- router: weak_ptr segfaults, replace with shared_ptr

- router: implement routing, cleanup

- tools: remove our custom uncrustify, would use amend-uncrustiry
  instead

- mavros: ament-uncrustify all code. enen unused one

- router: implement params handler

- router: fix build

- router: add handler for parameters and reconnection timer

- router: add some code docs, ament-uncrustify

- router: implement basic part of Endpoint

- lib: add stub code for router

- mavros: router decl done

- mavros: prototyping router

- mavros: update tests

- lib: port most of utilities

- mnavros: lib: apply ament_uncrustify

- lib: port enum_to_string

- lib: update sensor_orientation

- mavros: add rcpputils

- mavros: fix cmake to build libmavros

- mavros: begin porting...

- Merge pull request
  [\#1186](https://github.com/mavlink/mavros/issues/1186) from
  PickNikRobotics/ros2 mavros_msgs Ros2

- Merge branch 'ros2' into ros2

- msgs: start porting to ROS2

- disable all packages but messages

- Contributors: Dr.-Ing. Amilcar do Carmo Lucas, Karthik Desai, Oleg
  Kalachev, Sanket Sharma, Vladimir Ermakov, acxz

## 1.13.0 (2022-01-13)

- Merge pull request
  [\#1690](https://github.com/mavlink/mavros/issues/1690) from
  mavlink/fix-enum_sensor_orientation Fix enum sensor_orientation
- py-lib: fix compatibility with py3 for Noetic
- test: add checks for ROTATION_CUSTOM
- lib: Fix rotation search for CUSTOM Fix
  [\#1688](https://github.com/mavlink/mavros/issues/1688).
- Contributors: Vladimir Ermakov

## 1.12.2 (2021-12-12)

- Merge pull request
  [\#1672](https://github.com/mavlink/mavros/issues/1672) from
  okalachev/patch-1 Set time/publish_sim_time to false by default
- Set time/publish_sim_time to false by default
- Merge pull request
  [\#1669](https://github.com/mavlink/mavros/issues/1669) from
  Hs293Go/master plugin: setpoint_raw: move getParam to initializer
- plugin: setpoint_raw: move getParam to initializer Repeatedly getting
  the thrust_scaling parameter in a callback that can be invoked from a
  fast control loop may fail spuriously and trigger a fatal error
- Contributors: Oleg Kalachev, Vladimir Ermakov, hs293go

## 1.12.1 (2021-11-29)

- mavconn: fix connection issue introduced by
  [\#1658](https://github.com/mavlink/mavros/issues/1658)
- Merge pull request
  [\#1660](https://github.com/mavlink/mavros/issues/1660) from
  scoutdi/fix-warnings Fix warnings
- mavros: Fix some warnings
- Contributors: Morten Fyhn Amundsen, Vladimir Ermakov

## 1.12.0 (2021-11-27)

- Merge pull request
  [\#1658](https://github.com/mavlink/mavros/issues/1658) from
  asherikov/as_bugfixes Fix multiple bugs

- Fix multiple bugs

  - fix bad_weak_ptr on connect and disconnect
  - introduce new API to avoid thread race when assigning callbacks

  \- fix uninitialized variable in TCP client constructor which would
  randomly block TCP server This is an API breaking change: if client
  code creates connections using make_shared\<\>() instead of
  open_url(), it is now necessary to call new connect() method
  explicitly.

- lib: fix mission frame debug print

- Contributors: Alexander Sherikov, Vladimir Ermakov

## 1.11.1 (2021-11-24)

- lib: fix build
- Contributors: Vladimir Ermakov

## 1.11.0 (2021-11-24)

- lib: fix ftf warnings
- plugin: setpoint_raw: fix misprint
- plugin: sys: fix compillation error
- plugin: initialize quaternions with identity Eigen::Quaternion\[d\|f\]
  () does not initialize with zeroes or identity. So we must initialize
  with identity vector objects that can be left unassigned. Related to
  [\#1652](https://github.com/mavlink/mavros/issues/1652)
- plugin: sys: Use wall timers for connection management Fixes
  [\#1629](https://github.com/mavlink/mavros/issues/1629)
- Merge pull request
  [\#1651](https://github.com/mavlink/mavros/issues/1651) from
  Jaeyoung-Lim/pr-image-capture-plugin Add camera plugin for interfacing
  with mavlink camera protocol
- Add camera plugin for interfacing with mavlink camera protocol Add
  camera image captured message for handling camera trigger information
- Contributors: Jaeyoung-Lim, Vladimir Ermakov

## 1.10.0 (2021-11-04)

- Merge pull request
  [\#1626](https://github.com/mavlink/mavros/issues/1626) from
  valbok/crash_on_shutdown Show ENOTCONN error instead of crash on
  socket's shutdown
- Merge pull request
  [\#1627](https://github.com/mavlink/mavros/issues/1627) from
  marcelino-pensa/bug/ma-prevent-race-condition Node dying when calling
  /mavros/param/pull
- Remove reference
- Catch std::length_error in send_message Instead of crashing the
  process
- Merge pull request
  [\#1623](https://github.com/mavlink/mavros/issues/1623) from
  amilcarlucas/pr/more-typo-fixes More typo fixes
- sys_time.cpp: typo
- Merge pull request
  [\#1622](https://github.com/mavlink/mavros/issues/1622) from
  dayjaby/sys_time_pub_clock sys_time: publish /clock for simulation
  times
- sys_time: publish /clock for simulation times
- Contributors: David Jablonski, Dr.-Ing. Amilcar do Carmo Lucas,
  Marcelino Almeida, Val Doroshchuk, Vladimir Ermakov

## 1.9.0 (2021-09-09)

- Merge pull request
  [\#1616](https://github.com/mavlink/mavros/issues/1616) from
  amilcarlucas/pr/RC_CHANNELS-mavlink2-extensions Mavlink v2.0 specs for
  RC_CHANNELS_OVERRIDE accepts upto 18 channels.…
- Changed OverrideRCIn to 18 channels
- Merge pull request
  [\#1617](https://github.com/mavlink/mavros/issues/1617) from
  amilcarlucas/pr/NAV_CONTROLLER_OUTPUT-plugin Added
  NAV_CONTROLLER_OUTPUT Plugin
- Merge pull request
  [\#1619](https://github.com/mavlink/mavros/issues/1619) from
  amilcarlucas/pr/BATTERY2-topic publish BATTERY2 message as
  /mavros/battery2 topic
- publish BATTERY2 message as /mavros/battery2 topic
- Mavlink v2.0 specs for RC_CHANNELS_OVERRIDE accepts upto 18 channels.
  The plugin publishes channels 9 to 18 if the FCU protocol version is
  2.0
- Added NAV_CONTROLLER_OUTPUT Plugin
- Merge branch 'master' into master
- plugins: reformat xml
- Exclude changes to launch files.
- Delete debug files.
- Apply uncrustify changes.
- Move Compass calibration report to extras. Rewrite code based on
  instructions.
- Add compass calibration feedback status. Add service to call the
  'Next' button in calibrations.
- Contributors: André Filipe, BV-OpenSource, Karthik Desai, Vladimir
  Ermakov

## 1.8.0 (2021-05-05)

- lib: ftf: allow both Quaterniond and Quaternionf for
  quaternion_to_mavlink()
- extras: distance_sensor: rename param for custom orientation, apply
  uncrustify
- px4_config: Add distance_sensor parameters
- convert whole expression to mm
- Contributors: Alexey Rogachevskiy, Thomas, Vladimir Ermakov

## 1.7.1 (2021-04-05)

- re-generate all pymavlink enums
- Contributors: Vladimir Ermakov

## 1.7.0 (2021-04-05)

- lib: re-generate the code
- plugins: mission: re-generate the code
- MissionBase: correction to file information
- MissionBase: add copyright from origional waypoint.cpp
- uncrustify
- whitespace
- add rallypoint and geofence plugins to mavros plugins xml
- add rallypoint and geofence plugins to CMakeList
- Geofence: add geofence plugin
- Rallypoint: add rallypoint plugin
- Waypoint: inherit MissionBase class for mission protocol
- MissionBase: breakout mission protocol from waypoint.cpp
- README: Update PX4 Autopilot references Much needed fixes to clarify
  the project is named correctly throughout the README for the PX4
  Autopilot, QGroundControl, and MAVLink
- Fix <https://github.com/mavlink/mavros/issues/849>
- Contributors: Charlie-Burge, Ramon Roche, Tobias Fischer, Vladimir
  Ermakov

## 1.6.0 (2021-02-15)

- fix inconsistency in direction of yaw when using set_position in BODY
  frames and fix problems with yaw in setponit_raw
- Contributors: zhouzhiwen2000

## 1.5.2 (2021-02-02)

- readme: add source install note for Noetic release
- Contributors: Vladimir Ermakov

## 1.5.1 (2021-01-04)

- Fix tests for renaming of ECEF cases Introduced in 6234af29
- Initialise message structures Uninitialised Mavlink 2 extension fields
  were sent if the fields were not later set. Initialising the fields to
  zero is the default value for extension fields and appears to the
  receiver as though sender is unaware of Mavlink 2. Instances were
  found with regex below, more may exist:
  mavlink::\[^:\]+::msg::\[^:={\]+ ?\[^:={\]\*;
- Contributors: Rob Clarke

## 1.5.0 (2020-11-11)

- mavros/sys_status: Fill flight_custom_version field
- mavros: Add override specifiers
- mavros: Move ECEF tf enums to separate enum class This avoids a bunch
  of unhandled switch cases, and should improve type safety a bit.
- Contributors: Morten Fyhn Amundsen

## 1.4.0 (2020-09-11)

- mavros: use mavlink::minimal:: after incompatible changes in mavlink
  package Incompatible change:
  <https://github.com/mavlink/mavlink/pull/1463> Fix:
  [\#1483](https://github.com/mavlink/mavros/issues/1483),
  <https://github.com/mavlink/mavlink/issues/1474>
- fixes based on vooon's review
- fix issue what we couldn't set real parameters to 0.0 in mavros
- Add error message
- Fixed compilation error: publish std_msgs::String, not std::string for
  gcs_ip
- Dispatch GCS IP address
- Contributors: Artem Batalov, Marcelino, Morten Fyhn Amundsen, Vladimir
  Ermakov, Øystein Skotheim

## 1.3.0 (2020-08-08)

- fake_gps.cpp: implement speed accuracy
- fake_gps.cpp: Add mocap_withcovariance configuration parameter
- fake_gps.cpp: add initial support for GPS_INPUT MAVLink message
- apm.launch: Avoid warning: Warning: You are using \<arg\> inside an
  \<include\> tag with the default=XY attribute - which is superfluous.
  Use value=XY instead for less confusion. Attribute name:
  respawn_mavros
- Added support for MavProxy parameter file format
- Ignore read-only parameters and statistics parameters in push
  operations
- fix indentation
- transform based on coordinate_frame
- wind plugin: fix ArduPilot wind transformation
- Contributors: Ben Wolsieffer, Dr.-Ing. Amilcar do Carmo Lucas, Yuan,
  Yuan Xu

## 1.2.0 (2020-05-22)

- has_capability only works for enums
- Uncrustify
- Reworked Waypoint plugin to use capabilities_cb Additionally added
  helper functions has_capability and has_capabilities so that people
  can use either ints or enums to check if the UAS has a capability.
  This might make accepting capabilities as a parameter moot though.
- Added alias for capabilities enum to UAS
- Added alias for capabilities enum to UAS
- Added a capabilities change cb queue Plugins can now write functions
  that they add to the capabilities_cb_vec. These functions will be
  called only when there is a change to the capabilities themselves not
  whenever the known status of the fcu_capabilities change. These
  functions should have a parameter of type
  mavlink::common::MAV_PROTOCOL_CAPABILITY which is essentially just a
  uint64_t however being more opinionated is helpful when looking for
  what the canonical enum names are in the mavlink project header files.
- Uncrustify
- Fixed Removed Uncrustify Option I'm not sure why this didn't break
  when I ran uncrustify previously but it seems that the
  align_number_left option was removed a while ago with this merge
  request but I may be mistaken
  <https://github.com/uncrustify/uncrustify/pull/1393> I replaced it
  which align_number_right=true since it seems to be the inverse of
  align_number_left=true.
- Removed deprecated MAV_FRAME values
- Removed use of variant in favor of templates Since ROS messages are
  now the storage type in the node, providing to and from conversion
  functions is sufficient and can be better expressed with function
  templates.
- Encode factor returns double
- Changed encoding factor cog code
- Uncrustify changes
- Added new parameter to config.yamls
- Updated waypoint plugin to support MISSION_ITEM_INT These changes add
  a new parameter use_mission_item_int, which allows users to prefer the
  old behavior. These changes also verify that the flight controller
  supports <span id="int">INT</span> messages since APM only sends
  REQUEST_ITEM messages even though it accepts <span id="int">INT</span>
  items back. This commit is functional and tested with the APM stack
  only. PX4 sitl jmavsim threw: WP: upload failed: Command is not
  supported. FCU: IGN MISSION_ITEM: Busy
- Removed x_lat, y_long, z_alt from WP These values seemed to be used
  due to the fact that double had a greater resolution than float and
  doubles are used in the ros msg. However they were only ever used for
  printing. Since the int version of these messages has a greater
  resolution I figure it is more useful to print the true value in the
  mavlink message rather than the ros message value
- Replaced MISSION_ITEM
- add yaw to CMD_DO_SET_HOME
- fix local angular velocity
- Contributors: Braedon, David Jablonski, Martina Rivizzigno

## 1.1.0 (2020-04-04)

- fixed styling
- fixed indent from using spaces
- updates apmrover2 modes and allows for arduboat mode changes
- mavsafety kill feature for emergency stop
- Include trajectory_msgs in CMakeLists.txt This allows build to
  complete successfully.
- Contributors: Anthony Goeckner, Matt Koos, aykutkabaoglu

## 1.0.0 (2020-01-01)

## 0.33.4 (2019-12-12)

- Replaced estimator status hardcoded definition with cog.
- Refactor.
- Replaced bool with git add -u as already done.
- Added a publisher for estimator status message received from mavlink
  in sys_status.
- Contributors: saifullah3396

## 0.33.3 (2019-11-13)

- package: fix 6fa58e59 - main package depends on trajectory_msgs, not
  extras
- Contributors: Vladimir Ermakov

## 0.33.2 (2019-11-13)

## 0.33.1 (2019-11-11)

- Add mutex
- Initialize type mask
- Handle frame with StaticTF
- Handle different frames
- Set yaw rate from message inputs
- Add setpoint trajectory reset interface
- Fix trajectory timestamp
- Address comments
- Pass reference with oneshot timers
- Set typemasks correctly
- Address more style comments
- Address style comments
- Visualize desired trajectory
- Handle end of trajectory correctly
- Remove message handlers
- Add setpoint_trajectory plugin template
- resolved merge conflict
- Contributors: David Jablonski, Jaeyoung-Lim

## 0.33.0 (2019-10-10)

- Add vtol transition service
- CleanUp
- Update frame name in px4_config to match ROS standards
- Enable publishing multiple static tfs at once, publish standard static
  tfs
- moving ACK_TIMEOUT_DEFAULT out of class
- cog: Update all generated code
- mavros/src/plugins/command.cpp: one more style fix
- mavros/src/plugins/command.cpp: style fixes
- mavros/src/plugins/command.cpp: command_ack_timeout ms -\> s
- mavros/src/plugins/command.cpp: command_ack_timeout_ms int -\> double
- mavros/src/plugins/command.cpp: uncrustify
- mavros/src/plugins/command.cpp: parameter for command's ack timeout
  Sometimes commands take more time than default 5 seconds. Due to a low
  bandwidth of UART and a high rate of some mavlink streams. To
  eliminate this problem it's better to provide the parameter to
  configure the command's ack timeout.
- added manual flag to mavros/state
- Use GeoPoseStamped messages
- Fix build
- Add callback for SET_POSITION_TARGET_GLBOAL_INT
- Contributors: David Jablonski, Jaeyoung-Lim, Sergei Zobov, Vladimir
  Ermakov, kamilritz

## 0.32.2 (2019-09-09)

- uncrustify
- Add boolean to check if IMU data has been received Follow
  sensor_msgs/Imu convention when data not present
- Uncrustify the GPS_GLOBAL_ORIGIN handler in global_position
- Fix global origin conversion to ecef (was using amsl where hae was
  required) Summary: Fix global origin conversion to ecef (was using
  amsl where hae was required)
- moved code to end of function
- added amount of satellites to global_position/raw/
- Contributors: David Jablonski, Nick Steele, Rob Clarke, Robert Clarke

## 0.32.1 (2019-08-08)

- uncrustify
- Removed tf loop
- made small edit to handle augmented gps fix
- added a check for gps fix before setting origin for
  global_position/local odometry topic
- Contributors: Eric, Lucas Hill

## 0.32.0 (2019-07-06)

- use direclty radians in yaml files
- A simple typo error has fixed.
  ([\#1260](https://github.com/mavlink/mavros/issues/1260))
  - fix: a typing error "alredy" to "already"
  - Fix: typo error (helth -\> health)
- Contributors: Martina Rivizzigno, 강정석

## 0.31.0 (2019-06-07)

- readme: fix udp-pb formatting
- launch config: landing_target: fix and improve parameter list
- remove duplicated landing_target parameters
- enum_to_string: simplify landing_target_type_from_str
- enum_to_string: update enumerations and checksum
- extras: landing target: improve usability and flexibility
- remove landing_target from blacklist
- update to use pymavlink generator
- px4_config: landing_target: minor correction
- mav_frame: add frames of reference to wiki page; reference them on
  config
- landing_target: removed child_frame_id
- landing_target: minor code tweak/restructure
- landing_target: uncrustify code
- landing_target: updated to TF2 and Eigen math
- landing_target: adapted to latest master code
- landing_target: added timestamp and target size fields \[!Won't
  compile unless a new mavlink release!\]
- landing_target: first commit
- Switch to double-reflections instead of axes-reassignments
- specialize transform_frame_ned_enu and transform_frame_enu_ned for
  type Vector3d such that input vectors containing a NAN can be
  correctly transformed
- Update README.md update misspelling
- Contributors: Julian Kent, Martina Rivizzigno, Shingo Matsuura, TSC21,
  Vladimir Ermakov

## 0.30.0 (2019-05-20)

- Filter heartbeats by component id as well This addresses
  [\#1107](https://github.com/mavlink/mavros/issues/1107) and
  [\#1227](https://github.com/mavlink/mavros/issues/1227), by filtering
  incoming heartbeats by component ids before publishing the state.
- mavros/src/plugins/command.cpp: log if command's wait ack timeout
  ([\#1222](https://github.com/mavlink/mavros/issues/1222))
  - mavros/src/plugins/command.cpp: log if command's wait ack timeout
  - mavros/src/plugins/command.cpp: log timeout in wait_ack_for
- local_position fix
  [\#1220](https://github.com/mavlink/mavros/issues/1220): initialize
  flags
- plugin waypoint: fix spelling
- Fix leading space before setpoint_raw This causes an error when
  running \`roslaunch\`:
  `` ` error loading <rosparam> tag: file /opt/ros/kinetic/share/mavros/launch/apm_config.yaml contains invalid YAML: while parsing a block mapping in "<string>", line 4, column 1: startup_px4_usb_quirk: false ^ expected <block end>, but found '<block mapping start>' in "<string>", line 103, column 2: setpoint_raw: ^ XML is <rosparam command="load" file="$(arg config_yaml)"/> The traceback for the exception was written to the log file ``\`
- global_position.cpp: spell in comment
- Contributors: Dr.-Ing. Amilcar do Carmo Lucas, Josh Veitch-Michaelis,
  Nico van Duijn, Sergey Zobov, Vladimir Ermakov

## 0.29.2 (2019-03-06)

## 0.29.1 (2019-03-03)

- All: catkin lint files
- Update apm_config.yaml Setting thrust_scaling in the setpoint_raw
  message (in my case, to use /mavros/setpoint_raw/attitude) Without it,
  when using Gazebo, get the following problem "Recieved thrust, but
  ignore_thrust is true: the most likely cause of this is a failure to
  specify the thrust_scaling parameters on px4/apm_config.yaml.
  Actuation will be ignored." from the function void attitude_cb in
  setpoint_raw.cpp
  (<http://docs.ros.org/kinetic/api/mavros/html/setpoint__raw_8cpp_source.html>)
- cmake: fix [\#1174](https://github.com/mavlink/mavros/issues/1174):
  add msg deps for package format 2
- Issue [\#1174](https://github.com/mavlink/mavros/issues/1174) Added
  dependency for mavros_msgs and mavros
- Contributors: Adam Watkins, KiloNovemberDelta, Pierre Kancir, Vladimir
  Ermakov

## 0.29.0 (2019-02-02)

- Fix broken documentation URLs
- px4_config: set the thrust_scaling to one by default
- local_position: add an aditional topic for velocity on the local frame
- Merge pull request
  [\#1136](https://github.com/mavlink/mavros/issues/1136) from
  angri/param-timeout Request timed up parameters as soon as possible
- Merge branch 'master' into param-timeout
- plugin:param added logging regarding rerequests
- plugin:param fixed second and consequent timeouts in requesting list
- mavros_extras: Wheel odometry plugin updated according to the final
  mavlink WHEEL_DISTANCE message.
- mavros_extras: Wheel odometry plugin fixes after CR.
- mavros_extras: Wheel odometry plugin added.
- mavsys: add do_message_interval
- sys_status: add set_message_interval service
- lib: fix MAV_COMPONENT to_string
- lib: update sensor orientations
- plugin:param rerequest timed out parameters asap Avoid vaiting for the
  next timeout
- Contributors: Dr.-Ing. Amilcar do Carmo Lucas, Pavlo Kolomiiets, Randy
  Mackay, TSC21, Vladimir Ermakov, angri

## 0.28.0 (2019-01-03)

- plugin:param: publish new param value
- Merge pull request
  [\#1148](https://github.com/mavlink/mavros/issues/1148) from
  Kiwa21/pr-param-value param plugin : add msg and publisher to catch
  latest param value
- sys_status: fix build
- sys_state: Small cleanup of
  [\#1150](https://github.com/mavlink/mavros/issues/1150)
- VehicleInfo : add srv into sys_status plugin to request basic info
  from vehicle
- sys_status: Fix
  [\#1151](https://github.com/mavlink/mavros/issues/1151) bug -
  incorrect hex print
- plugins:sys_status: Update diag decoder
- frame_tf: mavlink_urt_to_covariance_matrix: make matrix symetrical
- uas_data: add comment on the reverse tf fcu_frd-\>fcu
- odom: add ODOMETRY handler and publisher
- Handle LOCAL_POSITION_NED_COV messages, add pose_cov, velocity_cov,
  accel topics
- sys_status : add MAV_TYPE as a parameter
- rc_io: extend handle_servo_output_raw to 16 channels
- param plugin : add msg and publisher to catch latest param value
- plugin:command: Update for C++11, style fix Signed-off-by: Vladimir
  Ermakov \<vooon341@gmail.com\>
- Fixed NavSatFix bug in mavcmd takeoffcur and landcur
- Fix mavros/param.py to work in python2 and python3,
  [\#940](https://github.com/mavlink/mavros/issues/940) Simplify python3
  fixes, [\#940](https://github.com/mavlink/mavros/issues/940) Remove
  unnecessary functools
- Fix mavros/param.py to work in python2 and python3,
  [\#940](https://github.com/mavlink/mavros/issues/940) Simplify python3
  fixes, [\#940](https://github.com/mavlink/mavros/issues/940)
- Fix mavros/param.py to work in python2 and python3,
  [\#940](https://github.com/mavlink/mavros/issues/940)
- correct the to_string function
- set value back to 30
- add autogenerated to_string function
- style clean up
- Use component_id to determine message sender
- change message name from COMPANION_STATUS to COMPANION_PROCESS_STATUS
- change message to include pid
- Change from specific avoidance status message to a more generic
  companion status message
- add plugin to receive avoidance status message
- Added RPYrT and uncrustified. Pushing version without spaces. Version
  with tabs? Fixed all? Finally fixed. Fixed requestes by @vooon Fixed a
  def. Fixed log format. Fixed time for log.
- apm_config: enable timesync and system for ardupilot
- Contributors: Dan Nix, Gregoire Linard, Oleg Kalachev, Randy Mackay,
  TSC21, Vladimir Ermakov, baumanta, fnoop, pedro-roque

## 0.27.0 (2018-11-12)

- fix: a typing error "alredy" to "already"
- plugins [\#1110](https://github.com/mavlink/mavros/issues/1110)
  [\#1111](https://github.com/mavlink/mavros/issues/1111): add eigen
  aligment to plugins with eigen-typed members
- plugins: fix style
- with this fix ,it will avoid eigen error on 32 bits system
- Add service to send mavlink TRIGG_INTERVAL commands Adapt
  trigger_control service to current mavlink cmd spec. Add a new service
  to change trigger interval and integration time
- launch: fix [\#1080](https://github.com/mavlink/mavros/issues/1080):
  APM now support mocap messages
- Contributors: Gaogeolone, Moritz Zimmermann, Vladimir Ermakov,
  rapsealk

## 0.26.3 (2018-08-21)

- test: Fix sensor orientation. RPY 315 was removed in recent mavlink.
  <https://github.com/mavlink/mavlink/commit/3d94bccfedc5fc7f2ffad247adecff0c2dc03501>
- lib: update generated entries
- Contributors: Vladimir Ermakov

## 0.26.2 (2018-08-08)

- Moving gps_rtk to mavros_extras
- Update copyright name
- Updating the gps_rtk plugin to fit mavros guidelines:
  - Updating max_frag_len to allow changes in size in MAVLink seamlessly
  - Using std::copy instead of memset
  - Zero fill with std::fill
  - Preapply the sequence flags
  - Use of std iterators
  - Add the maximal data size in the mavros_msgs
- uncrustify
- Update comments for the renaming
- Renaming the GPS RTK module, Adding fragmentation, Changing the RTCM
  message
- RTK Plugin; to forward RTCM messages Signed-off-by: Alexis Paques
  \<alexis.paques@gmail.com\>
- Contributors: Alexis Paques

## 0.26.1 (2018-07-19)

- setpoint_velocity: fix yaw rate setpoint rotation
- lib fix [\#1051](https://github.com/mavlink/mavros/issues/1051): Add
  APM BOAT modes support. Currently SURFACE_BOAT uses same code as
  Rover2, just different vehicle type.
- Contributors: TSC21, Vladimir Ermakov

## 0.26.0 (2018-06-06)

- lib: add tunable timeout to gcs_quiet_mode
- udp bridge: pass only HEARTBEATs when GCS is offline
- sys_time : add advanced timesync algorithm
- libmavconn: add scheme for permanent UDP broadcasting
- GPS accuracy wo approximations
  ([\#1034](https://github.com/mavlink/mavros/issues/1034))
  - GPS horizontal and vertical accuracy are based now on h_acc, v_acc
    of GPS_RAW_INT.

  \* GPS horizontal and vertical accuracy are based now on h_acc, v_acc
  of GPS_RAW_INT if on mavlink v2.0, or on DOP values otherwise.
  - GPS accuracy update.
- Contributors: Mohammed Kabir, Oleg Kalachev, Pavlo Kolomiiets,
  Vladimir Ermakov

## 0.25.1 (2018-05-14)

## 0.25.0 (2018-05-11)

- wind plugin: uncrustify
- use eigen and tf conversions (fix conventions), sync timestamp, fix
  typos
- add wind estimation plugin
- launch: fix style and keep apm.launch consistent with px4.launch
- Updated apm.launch to forward new fcu_protocol parameter
- glob pos plugin: correct gps velocity convention (NEU-\>ENU)
- Split temperature publisher.
- setpoint_raw: correct yaw transform; remove yaw transform methods
- extras: odom: improve way frame naming is handled
- extras: update odom plugin to send ODOMETRY msgs
- lib: enum_to_string: update enums
- setpoint_attitude: rename topic from target_attitude to attitude
- imu plugin: fix pressure units
- imu plugin: publish differential pressure
  ([\#1001](https://github.com/mavlink/mavros/issues/1001))
  - imu plugin: publish differential pressure
  - imu plugin: fix doxygen snippets
- lib: add PX4 mode AUTO.PRECLAND
- extras: add covariance parsing to vision_speed_estimate
  ([\#996](https://github.com/mavlink/mavros/issues/996))
- Contributors: Anthony Lamping, Nuno Marques, Oleg Kalachev, Sondre
  Engebråten, TSC21, Thomas Stastny, Timo Hinzmann, Vladimir Ermakov

## 0.24.0 (2018-04-05)

- frame_tf: add assertion over size of covariance matrix URT
- extras: update vision_pose_estimate plugin so it can send the
  covariance matrix also
- plugins fix [\#990](https://github.com/mavlink/mavros/issues/990):
  Explicitly cast boolean values. Else someone can shoot in his foot.
- Update Readme for serial0: receive: End of file
- launch : remove vision_pose_estimate from blacklist on ardupilot
- plugin: ftp: fix typo
- Add ability to send STATUSTEXT messages
- Contributors: Anass Al, Andrei Korigodski, Pierre Kancir, TSC21,
  Vladimir Ermakov

## 0.23.3 (2018-03-09)

- lib: simplify geolib cmake module, try to fix CI
- Contributors: Vladimir Ermakov

## 0.23.2 (2018-03-07)

- launch: add optional respawn_mavros arg
- Contributors: Anthony Lamping

## 0.23.1 (2018-02-27)

- lib: Update to_string
- plugin fix [\#957](https://github.com/mavlink/mavros/issues/957): set
  MISSION_ITEM::mission_type
- Contributors: Vladimir Ermakov

## 0.23.0 (2018-02-03)

- launch fix [\#935](https://github.com/mavlink/mavros/issues/935): use
  orientation convention from message descr
  <https://mavlink.io/en/messages/common.html#DISTANCE_SENSOR>
- Blacklist HIL for APM since it is not relevent
- add MAV_DISTANCE_SENSOR enum to_string
- px4: add fcu_protocol argument to choose mavlink v1.0 or v2.0 to start
  mavros in node.launch
- node: add fcu_protocol parameter to be able to choose mavlink v1.0 or
  v2.0 when starting mavros node
- mavros: default fcu_protocol parameter to mavlink v2.0
- manual_control: <span class="title-ref">send</span> topic for sending
  MANUAL_CONTROL message to FCU
- imu plugin: fix doxygen comments
- imu plugin: change sufixes to match the body coordinate frame
- Fix vision odom.
- IMU plugin: add raw IMU conversion for PX4
- mention rotation convention and fix NED to ENU description
- Contributors: ChristophTobler, James Goppert, James Mare, Martina,
  Oleg Kalachev, TSC21, Vladimir Ermakov

## 0.22.0 (2017-12-11)

- scripts: Use non global mavros-ns allow to work \_\_ns parameter
- update script to support cycle_time on cmd trigger_control
- plugin: Fix setpoint_position code style
- Global position setpoint plugin
  ([\#764](https://github.com/mavlink/mavros/issues/764))
  - fix fake gps rate
  - fix
  - fix plugin_list
  - fix
  - add global position setpoint plugin
  - add plugin to CMakeList
  - fix bugs
  - add altitude
  - move GPS setpoints to setpoint_position plugin
  - fix gps setpoint subscriber name
  - move GeographicLib::Geocentric earth inside callback
  - add warning msg if timestamp is not updates
  - Fix ROS_WARN
- doc: move contributing.md to root
- tools: add cogall.sh
- split contribuion guide to GH file
- Readme: add help for cog
  ([\#876](https://github.com/mavlink/mavros/issues/876))
- Setpoints: remove mav_frame string for local variable
- Setpoints: add params for initial frame
- Setpoint_velocity: uncrustify
- Setpoint_position: uncrustify
- Setpoints: add service to specify frame
- Fix typo [\#867](https://github.com/mavlink/mavros/issues/867)
- Improve output of script, replace which with more reliable hash
  [\#867](https://github.com/mavlink/mavros/issues/867)
- Ensure dataset files exist, not just directories
  [\#867](https://github.com/mavlink/mavros/issues/867)
- Remove previous duplicated link
- Fixed issue link.
- Fixed section header. Ready for troubleshooting PR.
- Pushing troubleshooting section for Mavros.
- Contributors: Mohamed Abdelkader Zahana, Pierre Kancir, Vladimir
  Ermakov, andresR8, fnoop, khancyr, pedro-roque

## 0.21.5 (2017-11-16)

- Yet another formatting.
- px4_config.yaml updated. Minor formatting update.
- global_position/raw/gps_vel should still be in earth fixed frame.
- GPS fix's frame_id changed to body-fixed.
- global_position/local angular twist changed from NANs to zeroes to be
  able to show in RViz.
- readme: source install: add note on fetching all the deps
- geolib_dataset: script: fix interpreter
- Contributors: Pavlo Kolomiiets, TSC21

## 0.21.4 (2017-11-01)

- lib ftf: update dox, uncrustify
- ENU\<-\>ECEF transforms fix.
  ([\#847](https://github.com/mavlink/mavros/issues/847))
  - ENU\<-\>ECEF transforms fix.
  - Changes after review. Unit tests added.
- test: fix copy-paste error in frame_tf
- Contributors: Vladimir Ermakov, pavloblindnology

## 0.21.3 (2017-10-28)

- Update geographiclib script to work with zsh
- scripts: fix typos and improve help messages consistency commad -\>
  command safty -\> safety Start help messages with a capital letter.
- uncrustify
- plugin waypoints: Use stamped message
- plugin waypoint: Add MISSION_ITEM_REACHED publisher
  \* Changes to be committed: modified: mavros/src/plugins/waypoint.cpp
  modified: mavros_msgs/CMakeLists.txt new file:
  mavros_msgs/srv/WaypointReached.srv
  - change reached service name to classic topic
  - Changed reached service to topic
  - removed unused file
  - Removed WaypointReached service
  - Change reached message type to std_msgs::UInt16
  - Delete WaypointReached.srv
  - Restore WaypointPush.srv
  - Fix tipo
  - Update waypoint.cpp
- launch: sync APM and PX4 configs
- add debug plugin
- Contributors: Jonas Vautherin, Patrick Jose Pereira, TSC21, Vladimir
  Ermakov, gui2dev

## 0.21.2 (2017-09-25)

- plugin: setpoint_attitude: Finish Andres fix
- fix: attitude callback trigger
- lib uas: remove inline on not inlined method
- odom: general fixes and code tighting
- Use tf2 for odom plugin and set reasoable defaults for local pos cov.
- Contributors: Andres Rengifo, James Goppert, TSC21, Vladimir Ermakov

## 0.21.1 (2017-09-22)

- mavsys: mode: add solutions for setting AUTO.MISSION and AUTO.LOITER
  modes ([\#814](https://github.com/mavlink/mavros/issues/814))
  - mavsys: add notes on how to change mode to AUTO.MISSION on PX4 Pro
  - enum_to_string: update enums
  - mavsys: mode: move AUTO submodes info to argparser
  - sys_status: leave note that MAV_TYPE_ONBOARD_CONTROLLER will be
    supported on PX4
  - mavsys: mode: add note on changing to AUTO.LOITER
- Solve the subscriber initialization
- lib frame_tf: Add to_eigen() helper
- Contributors: Alexis Paques, Nuno Marques, Vladimir Ermakov

## 0.21.0 (2017-09-14)

- plugin waypoint: Uncrustify, update init list
- lib: Add to_sting for MAV_MISSION_RESULT
- plugin waypoint: Rename current seq in wp list message
- waypoint: Publish current waypoint seq
- waypoint partial: Check parameter first with hasParam
- waypoint partial: Documentation updates
- waypoint: Document mid level helpers and fix indenting on rx handlers
- waypoint: Document rx handlers
- waypoint partial: Move FCU detection to connection_cb
- waypoint partial: recommended changes to mavwp
- waypoint partial: code style cleanup
- waypoint partial: enable only on apm but allow override with parameter
- waypoint partial: Handle case when partial push is out of range with
  local list and uncrustify
- waypoint partial: enable only on apm through yaml
- waypoint partial: stopped partial push from clearing parts of local
  waypoint copy
- waypoint partial: uncrustify
- waypoint partial: extend mavwp cli tool to do partial updating in push
- waypoint partial: extended push in waypoint plugin to implement push
  partial
- waypoint: uncrustify
- waypoint: handle invalid_sequence mission_ack to prevent TXWP failure
- Partial waypoint: added wp_transfered to push partial service response
- Partial waypoint: renamed mavwp partial load arguments for consistency
- Partial waypoint: fixed end index and added partial tx state
- Partial Waypoint: handle service call in waypoint plugin
- Partial waypoint: added partial updating to mavwp
- imu_plugin: remove documentation of override func
- imu plugin: uncrustify
- imu plugin: don't be so explicit about in/out params
- imu plugin: fix indentation
- imu plugin: update setup_covariance method to use Eigen capabilities
- imu plugin: use simpler format for one line comments
- imu plugin: add code snippets to Doxygen documentation
- IMU and attitude: general clean-up
- CMake: explicitly link the atomic library
  ([\#797](https://github.com/mavlink/mavros/issues/797)) For arm & mips
  architecture, the linker must explicitly be asked to link the atomic
  library (with <span class="title-ref">-latomic</span>). Otherwise, the
  linking fails with:
  `` ` | devel/lib/libmavros.so: undefined reference to `__atomic_load_8' | devel/lib/libmavros.so: undefined reference to `__atomic_store_8' | collect2: error: ld returned 1 exit status ``<span class="title-ref">
  Linking \`atomic</span> unconditionally as library is strictly needed
  only for arm & mips, but it seems not to imply any further differences
  with other architectures. Hence, this commit simply adds
  <span class="title-ref">atomic</span> unconditionally for a uniform
  handling of all machine architectures. This is an alternative solution
  to the proposed solution in
  [\#790](https://github.com/mavlink/mavros/issues/790). The issue was
  discovered cross-compiling mavros in meta-ros, the OpenEmbedded layer
  for ROS. Some further pointers are available at:
  <https://github.com/bmwcarit/meta-ros/issues/525> Signed-off-by: Lukas
  Bulwahn \<lukas.bulwahn@gmail.com\>
- setpoint_attitude: privatize message_filters subscribers
- Updating comments for PX4Flow
- Removing copter_visualization from the yaml files. Adding odometry to
  apm_config Changing frame_id to base_link for vibration
- Update the apm_config and px4flow_config files
- Update configuration from mavros_extras
- Updating default settings from px4.yaml
- - global_position/tf/send default to false
  - imu, checked
  - local_position/tf/send default to false
  - local_position/tf/send_fcu default to false
  - mission/pull_after_gcs default to true
- Update time reference to fcu Adding global_frame_id: 'earth' to
  apm_config
- fcu to base_link
- Changing fcu_utm to fcu
- Solving default frame consistency in config files
- Contributors: Alexis Paques, James Mare, James Stewart, Lukas Bulwahn,
  TSC21, Vladimir Ermakov

## 0.20.1 (2017-08-28)

## 0.20.0 (2017-08-23)

- update generated code in plugins
- update generated code
- geolib: datasets: warn when not installed; update install script;
  launch SIGINT when not installed
  ([\#778](https://github.com/mavlink/mavros/issues/778))
  - geolib: make dataset install mandatory
  - travis_ci: install python3; use geographiclib-datasets-download
  - CMakeLists.txt: set datasets path
  - travis_ci: create a path for the geoid dataset
  - travis_ci: remove python3 install
  - CMakeLists.txt: remove restriction regarding the geoid model
  - CMakeLists.txt: only launch a warning if the geoid dataset is not
    installed
  - CMakeLists.txt: simplify dataset path search and presentation
  - scripts: install_geographiclib_datasets becomes version aware
  - uas_data: dataset init: shutdown node if exception caught
  - README: update GeographicLib info; geolib install script: check for
    more OS versions
  - uas_data: small typo fix
  - install_geolib_datasets: some fix
  - CMakeLists.txt: be more clear on geoid dataset fault
  - CMakeLists: push check geolib datasets to a cmake module
  - travis_ci: update ppa repository
  - uas_data: shutdown node and increase log level instead
  - install_geographiclib_datasets: simplify script to only check
    download script version available
  - uas_data: remove signal.h import
- HIL Plugin
  - add HilSensor.msg, HilStateQuaternion.msg, and add them in
    CMakeLists.txt
  - Add hil_sensor.cpp plugin to send HIL_SENSOR mavlink message to FCU.
  - fix HilSensor.msg. Make it more compact.
  - Fix HilStateQuaternion.msg. Make it more compact.
  - Add hil_state_quaternion plugin
  - fix files: some variable names were wrong+some syntax problems
  - fix syntax error in plugin .cpp files, make msg files match
    corresponding mavlink definitions
  - fix plugin source files
  - fix syntax
  - fix function name. It was wrong.
  - add HIL_GPS plugin
  - add HilGPS.msg to CMakeList
  - fix missing semicolon
  - fix call of class name
  - Add ACTUATOR_CONTROL_TARGET MAVLink message
  - fix code
  - increase number of fake satellites
  - control sensor and control rates
  - change control rate
  - change control rate
  - fix fake gps rate
  - fix
  - fix plugin_list
  - fix
  - remove unnecessary hil_sensor_mixin
  - update HilSensor.msg and usage
  - update HilStateQuaterion.msg and usage
  - redo some changes; update HilGPS.msg and usage
  - update hil_controls msg - use array of floats for aux channels
  - merge actuator_control with actuator_control_target
  - remove hil_sensor_mixin.h
  - update actuator_control logic
  - merge all plugins into a single one
  - delete the remaining plugin files
  - update description
  - redo some changes; reduce LOC
  - fix type cast on gps coord
  - add HIL_OPTICAL_FLOW send based on OpticalFlowRad sub
  - update authors list
  - update subscribers names
  - refactor gps coord convention
  - add HIL_RC_INPUTS_RAW sender; cog protec msg structure and content
  - apply correct rc_in translation; redo cog
  - apply proper rotations and frame transforms
  - remote throttle
  - fix typo and msg api
  - small changes
  - refactor rcin_raw_cb
  - new refactor to rcin_raw_cb arrays
  - update velocity to meters
  - readjust all the units so to match mavlink msg def
  - update cog
  - correct cog conversion
  - refefine msg definitions to remove overhead
  - hil: apply frame transform to body frame
- apm_config.yaml: change prevent collision in distance_sensor id
- Extras: add ardupilot rangefinder plugin
- msgs fix [\#625](https://github.com/mavlink/mavros/issues/625): Rename
  SetMode.Response.success to mode_sent
- \[WIP\] Plugins: setpoint_attitude: add sync between thrust and
  attitude ([\#700](https://github.com/mavlink/mavros/issues/700))
  - plugins: setpoint_attitude: add sync between throttle and attitude
    topics to be sent together
  - plugins: typo correction: replace throttle with thrust
  - plugins: msgs: setpoint_attitude: replaces Float32Stamped for Thrust
    msg
  - plugins: setpoint_attitude: add sync between twist and thrust
    (RPY+Thrust)
  - setpoint_attitude: update the logic of thrust normalization
    verification
  - setpoint_attitude: implement sync between tf listener and thrust
    subscriber
  - TF sync listener: generalize topic type that can be syncronized with
    TF2
  - TF2ListenerMixin: keep class template, use template for tf sync
    method only
  - TF2ListenerMixin: fix and improve sync tf2_start method
  - general update to yaml config files and parameters
  - setpoint_attitude: add note on Thrust sub name
  - setpoint_attitude: TF sync: pass subscriber pointer instead of
    binding it
- apm_config: add mavros_extras/fake_gps plugin param config
- px4_config: add gps_rate param
- frame tf: move ENU\<-\>ECEF transforms to ftf_frame_conversions.cpp
- extras: mocap_fake_gps-\>fake_gps: generalize plugin and use
  GeographicLib possibilites
- UAS: Share egm96_5 geoid via UAS class
- Move FindGeographicLib.cmake to libmavconn, that simplify
  installation, simplify datasets instattator
- Use GeographicLib tools to guarantee ROS msg def and enhance features
  ([\#693](https://github.com/mavlink/mavros/issues/693))
  - first commit
  - Check for GeographicLib first without having to install it from the
    beginning each compile time
  - add necessary cmake files
  - remove gps_conversions.h and use GeographicLib to obtain the UTM
    coordinates
  - move conversion functions to utils.h
  - geographic conversions: update CMakeLists and package.xml
  - geographic conversions: force download of the datasets
  - geographic conversions: remove unneeded cmake module
  - dependencies: use SHARED libs of geographiclib
  - dependencies: correct FindGeographicLib.cmake so it can work for
    common Debian platforms
  - CMakeList: do not be so restrict about GeographicLib dependency
  - global position: odometry-use ECEF instead of UTM; update other
    fields
  - global position: make travis happy
  - global position: fix ident
  - global_position: apply correct frames and frame transforms given
    each coordinate frame
  - global_position: convert rcvd global origin to ECEF
  - global_position: be more explicit about the ecef-enu transform
  - global position: use home position as origin of map frame
  - global position: minor refactoring
  - global position: shield code with exception catch
  - fix identation
  - move dataset install to script; update README with new
    functionalities
  - update README with warning
  - global_position: fix identation
  - update HomePosition to be consistent with the conversions in
    global_position to ensure the correct transformation of height
  - home\|global_position: fix compile errors, logic and dependencies
  - home position: add height conversion
  - travis: update to get datasets
  - install geo dataset: update to verify alternative dataset folders
  - travis: remove dataset install to allow clean build
  - hp and gp: initialize geoid dataset once and make it thread safe
  - README: update description relative to GeographicLib; fix typos
  - global position: improve doxygen references
  - README: update with some tips on rosdep install
- \[WIP\] Set framework to define offset between global origin and
  current local position
  ([\#691](https://github.com/mavlink/mavros/issues/691))
  - add handlers for GPS_GLOBAL_ORIGIN and SET_GPS_GLOBAL_ORIGIN
  - fix cast of encoding types
  - refactor gps coord conversions
  - uncrustify
  - global_position: add LOCAL_POSITION_NED_SYSTEM_GLOBAL_OFFSET handler
  - global_position: add trasform sender for offset
  - global_origin: refactor covariance matrix
  - global_position: update copyright
  - global_position: add initial support to REP 105
  - px4_config: global_position: update frame description
  - global_position: correct identation
  - global position: be consistent with frame and methods names
    (ecef!=wgs84, frame_id!=global_frame_id)
  - global_position: updates to code structure
  - global_position: fix identation
- lib: frame_tf: Style fix
- extras: odom: Minor fixes
- extras: Add odom plugin
- lib: frame_tf: Add support for 6d and 9d covariance matrices
- Contributors: James Goppert, Nuno Marques, TSC21, Vladimir Ermakov,
  khancyr

## 0.19.0 (2017-05-05)

- launch: remove setpoint-attitude from apm blacklist
- lib: cleanup in enum_to_string
- extras: Add ADSB plugin
- plugin: home_position: Log poll
- plugin: home_position: Log report
- plugin [\#695](https://github.com/mavlink/mavros/issues/695): Fix
  plugin
- plugin: Add home_position
- Added SAFETY_ALLOWED_AREA rx handler
  ([\#689](https://github.com/mavlink/mavros/issues/689))
  - Added SAFETY_ALLOWED_AREA rx handler and publish PolygonStamped msg
    with the 2 points
  - add resize to array to avoid sigfault
- lib: Fix millis timesync passthrough
- Plugin: Add unstamped Twist subscriber for setpoint_velocity
- uas: Move timesync_mode enum to utils.h + fixes That enum are used for
  utils too, but forward declaration of class internal enum is
  impossible.
- sys_time: Add timesync mode selection parameter.
- sys_time : add multi-mode timesync
- uas : add multi-mode timesync
- uas : add multi-mode timesync
- launch fix [\#670](https://github.com/mavlink/mavros/issues/670): Add
  configuration of distance_sensor plugin for APM
- Contributors: Kabir Mohammed, Nuno Marques, Pierre Kancir, Randy
  Mackay, Vladimir Ermakov

## 0.18.7 (2017-02-24)

- readme: Add serial-hwfc:// proto
- trigger interface : rename to cycle_time to be consistent with PX4
- Contributors: Kabir Mohammed, Vladimir Ermakov

## 0.18.6 (2017-02-07)

- lib [\#626](https://github.com/mavlink/mavros/issues/626): Porting of
  PR [\#650](https://github.com/mavlink/mavros/issues/650) - Fix OSX
  pthread set name.
- uas fix [\#639](https://github.com/mavlink/mavros/issues/639): Remove
  Boost::signals2 from UAS
- Plugins: system_status change status field to system_status Add
  comment to State.msg for system_status enum
- Plugins: add system_status to state message
- Contributors: Fadri Furrer, Pierre Kancir, Vladimir Ermakov

## 0.18.5 (2016-12-12)

- lib: update ArduPilot modes
- Contributors: Randy Mackay

## 0.18.4 (2016-11-11)

- lib: Add ArduSub modes
- readme: Fix mavlink rosinstall_generator call
- mavros: README.md: its -\> it's Here "it's" is a short form for "it
  is".
- add hil_actuator_controls mavlink message
- lib: Make cog.py scrips compatioble with Py3
- plugin:sys_status: Add logging health report
- Update README for all packages
- Update README.md Fix instructions: Only the Kinetic distro actually
  works for MAVLink 2.0
- Contributors: Beat Kung, Georgii Staroselskii, Lorenz Meier, Vladimir
  Ermakov

## 0.18.3 (2016-07-07)

- plugin:param: Use mavlink::set_string() helper
- Update README.md
- Update README.md Fix very confusing instructions mixing steps.
- Update README.md
- Update README.md
- python [\#569](https://github.com/mavlink/mavros/issues/569):
  convert_to_rosmsg() support for 2.0. NO SIGNING.
- python [\#569](https://github.com/mavlink/mavros/issues/569): Update
  mavlink.convert_to_bytes()
- Contributors: Lorenz Meier, Vladimir Ermakov

## 0.18.2 (2016-06-30)

- plugin:sys_status: Fix STATUSTEXT log prefix
- Contributors: Vladimir Ermakov

## 0.18.1 (2016-06-24)

- lib: Fix base mode flag check
- plugins: Move pluginlib macros.h to tail
- plugin:param fix
  [\#559](https://github.com/mavlink/mavros/issues/559): Ignore PX4
  <span id="hash_check">HASH_CHECK</span> param
- Contributors: Vladimir Ermakov

## 0.18.0 (2016-06-23)

- lib [\#439](https://github.com/mavlink/mavros/issues/439): MAV_CMD
  to_string is not required.

- plugin:sys_status
  [\#458](https://github.com/mavlink/mavros/issues/458): Hanlde
  BATTERY_STATUS (PX4)

- plugin:sys_status fix
  [\#458](https://github.com/mavlink/mavros/issues/458): Use
  sensor_msgs/BatteryState message. Minimal data, for all other need to
  handle BATTERY_STATUS.

- plugin:command fix
  [\#561](https://github.com/mavlink/mavros/issues/561): PX4 now sends
  COMMAND_ACK. And like APM do not check confirmation field. :)

- readme [\#544](https://github.com/mavlink/mavros/issues/544): add
  udp-b://@ URL

- plugin:hil_controls: Update plugin API

- Merge branch 'feature/hil_controls_plugin' of
  <https://github.com/pvechersky/mavros> into
  pvechersky-feature/hil_controls_plugin

  \* 'feature/hil_controls_plugin' of
  <https://github.com/pvechersky/mavros>: Adding anchor to the
  HIL_CONTROLS message reference link Ran uncrustify on hil_controls
  plugin Utilizing synchronise_stamp and adding reference to MAVLINK msg
  documentation Added a plugin that publishes HIL_CONTROLS as ROS
  messages

- node: fix subscription message type checks

- plugin: use mavlink::to_string() for std::array\<char, N\>

- readme: update CI, no more MAVLINK_DIALECT

- plugin:waypoint: Fix target id's on MISSION_ITEM

- node: Add ~fcu_protocol parameter

- Ran uncrustify on hil_controls plugin

- Utilizing synchronise_stamp and adding reference to MAVLINK msg
  documentation

- node: set gcs_url on internal GCS bridge diag hardware Id

- plugins: Use UAS::msg_set_target()

- Added a plugin that publishes HIL_CONTROLS as ROS messages

- lib: PX4 add AUTO.FOLLOW_TARGET

- mavros: Update tests

- extras: Update UAS

- UAS: Update plugins for FTF module

- UAS: move enum stringify functions

- lib: Generate MAV_SENSOR_ORIENTATION

- UAS: move MAV_SENSOR_ORIENTATION out

- UAS: Move transformation utilities to ftf module

- plugin:rc_io: Fix log printf-format warning

- make GCC 4.8 happy. (travis)

- gcs_bridge: done

- param:ftp: Update API

- plugin:param: Works. Tested on APM

- plugin:param: Update, almost work

- plugin:waypoint: Fix Item - ROS binding

- Message type mismatch code do not work

- plugin:waypoint: Update API

- plugin:sys_time: Update API

- plugin:sys_status: Update API

- plugin:setpoint_raw: Update API

- plugin:setpoint_attitude: Update API

- plugin:setpoint_accel: Update API

- plugin:setpoint_velocity: Update API

- plugin:setpoint_position: Update API

- plugin:vfr_hud: Update API

- plugin:safety_area: Update API

- plugin:rc_io: Update API

- plugin:manual_control: Update API, fix uas init

- plugin:local_position: Update API

- plugin:imu_pub: Update API

- plugin:global_position: Update API

- mavros: make_handle() this shouldn't be const

- plugin:common: Update API

- plugin:altitude: uncrustify

- plugins: Rutine sed + fix misprint

- plugin:altitude: Update API

- plugins: Automatic replacement of routine API changes (sed)

- plugin:actuator_control: Update API

- plugin:3dr_radio: Update API

- node: Update plugin loading and message routing

- node: type_info -\> SIGSEGV

- node: prepare new plugin loading

- node: Rename plugib base class - API incompatible to old class

- labmavconn: finding sigsegv

- Contributors: Pavel, Vladimir Ermakov

## 0.17.3 (2016-05-20)

- libmavconn [\#543](https://github.com/mavlink/mavros/issues/543):
  support build with mavlink 2.0 capable mavgen
- node: Remove warning about MAVLINK_VERSION redefine
- Fix bug with orientation in setpoint_raw plugin Fixes a bug where the
  ned_desired_orientation was not actually passed into
  set_attitude_target. Instead, the desired_orientation (wrong frame)
  was passed.
- Contributors: Justin Thomas, Vladimir Ermakov

## 0.17.2 (2016-04-29)

- Update README.md
- Update README.md Updated / completed examples.
- Update README.md
- Fix for kinetic std::isnan.
- Contributors: James Goppert, Lorenz Meier

## 0.17.1 (2016-03-28)

- lib: Add QLAND mode of APM:Plane
  <https://github.com/mavlink/mavlink/commit/a0ed95c3a7d97a8f8d86ce3f95c4bf269f439c46>
- Update contributing guide We forgot to mention uncrustify commit.
- Treat submarine vehicles like copter vehicles
- Contributors: Josh Villbrandt, Vladimir Ermakov

## 0.17.0 (2016-02-09)

- update README
- rebased with master
- Fixed ROS_BREAK
- Updates for ROS_BREAK and code style
- Nitpicks and uncrustify
- Updated frame transformations and added odom publisher to local
  position plugin
- Contributors: Eddy, Vladimir Ermakov, francois

## 0.16.6 (2016-02-04)

- node fix [\#494](https://github.com/mavlink/mavros/issues/494): Report
  FCU firmware type in rosonsole log
- scripts fix [\#478](https://github.com/mavlink/mavros/issues/478):
  Remove guided_enable garbage. I'm missed this when do
  [\#407](https://github.com/mavlink/mavros/issues/407).
- Contributors: Vladimir Ermakov

## 0.16.5 (2016-01-11)

- scripts: mavwp [\#465](https://github.com/mavlink/mavros/issues/465):
  Remove WaypointGOTO from scrips and python library
- node: Report mavlink package version
- lib: Add APM:Plane QuadPlane modes. Sync with:
  <https://github.com/mavlink/mavlink/commit/1fc4aef08a54130f297943c246f95b8c7e37b1bf>
- readme: pixhawk dialect removed.
- Contributors: Vladimir Ermakov

## 0.16.4 (2015-12-14)

- scripts: checkid: be always verbose, add --follow
- scripts: fix copyright indent
- scripts: mavcmd: Fix bug: param7 not passed to service call!
- scripts [\#382](https://github.com/mavlink/mavros/issues/382): Add ID
  checker script. It is not complete, but i hope it helps in current
  state.
- scripts: mavcmd: Add support for broadcast requests
- event_launcher: fix bug: Trigger service server is not saved in
  Launcher Also fixes: environment variables may contain ~ (user dir) in
  expansion.
- using timestamp from mavlink message
- Update mavlink message documentation links
- lib: update MAV_TYPE stringify
- lib: Add RATTITUDE PX4 mode
- remove "altitude\_" prefix from members
- updated copyright
- implemented altitude plugin
- Contributors: Andreas Antener, Vladimir Ermakov

## 0.16.3 (2015-11-19)

- use safe methods to get imu data in local_position plugin
- Contributors: Andreas Antener

## 0.16.2 (2015-11-17)

- transform yaw and yaw rate from enu to ned
- Contributors: Andreas Antener

## 0.16.1 (2015-11-13)

- python: fix import error of goto service
- don't warn anymore about px4 not supporting rc_io
- Contributors: Andreas Antener, Vladimir Ermakov

## 0.16.0 (2015-11-09)

- lib: Update ArduCopter mode list
- plugin: sys_status
  [\#423](https://github.com/mavlink/mavros/issues/423): set_mode set
  arming and HIL flags based on previous state
- lib [\#423](https://github.com/mavlink/mavros/issues/423): Save
  base_mode in UAS.
- Finalized local position topic names
- readme: add link to catkin-tools docs
- readme [\#409](https://github.com/mavlink/mavros/issues/409): merge
  mavlink and mavros installation instruction
- Fixed redundant rotation of IMU data and redundant orientation data
- plugin: setpoint_raw fix
  [\#418](https://github.com/mavlink/mavros/issues/418): add attitude
  raw setpoint Related
  [\#402](https://github.com/mavlink/mavros/issues/402).
- Added velocity output of FCU's local position estimate to ROS node
- plugin: sys_status fix
  [\#417](https://github.com/mavlink/mavros/issues/417): remove APM
  statustext quirk
- plugin: waypoint fix
  [\#414](https://github.com/mavlink/mavros/issues/414): remove GOTO
  service. It is replaced with more standard global setpoint messages.
- plugin: setpoint_raw fix
  [\#415](https://github.com/mavlink/mavros/issues/415): add global
  position target support Related to
  [\#402](https://github.com/mavlink/mavros/issues/402).
- plugin: command fix
  [\#407](https://github.com/mavlink/mavros/issues/407): remove
  guided_enable sevice
- plugin: setpoint_raw
  [\#402](https://github.com/mavlink/mavros/issues/402): implement
  loopback.
- plugin: setpoint_raw
  [\#402](https://github.com/mavlink/mavros/issues/402): Initial import.
- readme fix [\#410](https://github.com/mavlink/mavros/issues/410): use
  only catkin tool
- readme: add defaults for URL
- pass new extended state to ros
- python: add util to convert pymavlink message to Mavlink.msg
- python: convert input to bytearray
- python: add payload convertion util
- gcs_bridge [\#394](https://github.com/mavlink/mavros/issues/394):
  enable both UDPROS and TCPROS transports
- EL: add try-except on handlers
- event_launcher: show logfile path
- event_launcher [\#386](https://github.com/mavlink/mavros/issues/386):
  expand shell vars for logfile
- Mavros library depends on mavros_msgs headers Adding this dependency
  makes sure that mavros_msgs message headers are generated before the
  mavros library is built, since it needs those headers.
- Contributors: Andreas Antener, Eddy, Jon Binney, Vladimir Ermakov

## 0.15.0 (2015-09-17)

- lib: fix timesync uninit bug. Uninitialized variable caused wrong
  timestamps with APM.
- python [\#286](https://github.com/mavlink/mavros/issues/286): use
  checksum - save ticks
- script [\#385](https://github.com/mavlink/mavros/issues/385): output
  to log-file
- script [\#385](https://github.com/mavlink/mavros/issues/385): remove
  RosrunHandler and RoslaunchHandler
- script [\#385](https://github.com/mavlink/mavros/issues/385): attempt
  to implement rosrun fails. ROSLaunch class wants all node operations
  from main thread. That is not possible.
- script [\#385](https://github.com/mavlink/mavros/issues/385): fix
  shell-killer, but logging are broken and removed
- script [\#385](https://github.com/mavlink/mavros/issues/385):
  shell-launcher now works!
- script [\#385](https://github.com/mavlink/mavros/issues/385): add
  example configuration
- script [\#385](https://github.com/mavlink/mavros/issues/385): shell
  handler done. next - rosparam handling
- script [\#385](https://github.com/mavlink/mavros/issues/385): starting
  work on simple shell launcher
- scripts: starting event_launcher
- python: Remove unneded slice operation. Fix copyright year.
  <span class="title-ref">list\[:len(list)\]</span> is equal to
  <span class="title-ref">list</span>, but creates new list with data
  from that slice.
- updated mavlink byte buffer conversion
- plugin: manual_control: Use shared pointer message Fix alphabetic
  order of msgs.
- python: add helper for converting mavros_msgs/Mavlink to pymavlink
- Add MANUAL_CONTROL handling with new plugin
- Contributors: Andreas Antener, Vladimir Ermakov, v01d

## 0.14.2 (2015-08-20)

## 0.14.1 (2015-08-19)

- package: Fix depend on rosconsole-bridge
- Removed \<remap\>
- Contributors: Vladimir Ermakov, devbharat

## 0.14.0 (2015-08-17)

- python: call of mavros.set_namespace() is required.
- scripts: mavftp fix
  [\#357](https://github.com/mavlink/mavros/issues/357): add verify
  command
- scripts: mavftp [\#357](https://github.com/mavlink/mavros/issues/357):
  progressbar on download operation
- scripts: mavftp [\#357](https://github.com/mavlink/mavros/issues/357):
  progress bar for upload operation.
- scripts: mavftp: New command <span class="title-ref">cd</span>. All
  path arguments now may handle relative paths.
- readme: fix frame tansform section
- mavros: readme: update info on frame conversions
- mavros: readme: update contribution steps
- node: Replace deprecated copy functions. Also allow mavlink to & from
  topics to be namespaced.
- extras: scripts: use API from mavros module
- scripts: fix for new message location
- python: update mavros lib to new message location
- package: remove not exist dependency
- plugin: waypoint: Fix message include
- plugin: vfr_hud: Fix message include
- plugin: rc_io: Fix message include
- plugin: param: Fix message include
- plugin: ftp: Fix message include
- plugin: sys_status: Fix message include
- plugin: command: Fix message include
- plugin: 3dr_radio: Fix message include
- plugin: actuator_control: Fix message include.
- msgs: update copyright year
- msgs: deprecate mavros::Mavlink and copy utils.
- msgs: change description, make catkin lint happy
- msgs [\#354](https://github.com/mavlink/mavros/issues/354): move all
  messages to mavros_msgs package.
- Minor typo fix.
- node: increase diag timer to 2 Hz
- node: move diagnostic to AsyncSpinner threads.
- Contributors: TSC21, Tony Baltovski, Vladimir Ermakov

## 0.13.1 (2015-08-05)

- lib [\#358](https://github.com/mavlink/mavros/issues/358): cleanup.
  Replace UAS::getYaw() with UAS::quaternion_get_yaw().

- lib [\#358](https://github.com/mavlink/mavros/issues/358): found
  correct getYaw(). Test for each degrees in -180..180.

- test [\#358](https://github.com/mavlink/mavros/issues/358): test more
  different angles. Compare rotation result.

- lib [\#358](https://github.com/mavlink/mavros/issues/358): try to
  implement algo from wikipedia.

- lib [\#358](https://github.com/mavlink/mavros/issues/358): still
  failing. add recursive test for range -Pi..+Pi

- lib [\#358](https://github.com/mavlink/mavros/issues/358): try solve
  issue using older eulerAngles()

- lib [\#358](https://github.com/mavlink/mavros/issues/358): remove
  to_rpy test

- Merge branch 'master' of github.com:mavlink/mavros

  \* 'master' of github.com:mavlink/mavros: global_position: move
  relative_alt and compass_heading init back add nav_msgs to
  dependencies so to make Travis happy global_position: update pose and
  twist to odom msg

- test fix [\#359](https://github.com/mavlink/mavros/issues/359): split
  out quaternion tests.

- lib [\#359](https://github.com/mavlink/mavros/issues/359): move
  quaternion utils.

- global_position: move relative_alt and compass_heading init back

- add nav_msgs to dependencies so to make Travis happy

- global_position: update pose and twist to odom msg

- test [\#358](https://github.com/mavlink/mavros/issues/358): add tests
  for negative values and quaternion_to_rpy tf2 compatibility check
  Tests now fails!

- sctipts: fix gps topic path

- lib: fix input validation in UAS::orientation_from_str()

- test: add case for num str-\>sensor orientation

- package: fix CHANGELOG.rst

- Contributors: TSC21, Vladimir Ermakov

## 0.13.0 (2015-08-01)

- plugin: setpoint_attitude
  [\#352](https://github.com/mavlink/mavros/issues/352): use new helper.

- plugin: sys: Fix cppcheck and YouCompleteMe warnings

- plugin: ftp: Fix cppcheck errors.

- lib [\#352](https://github.com/mavlink/mavros/issues/352): Add helper
  function UAS::quaternion_to_mavlink()

- Fixed bug in send_attitude_target() The transformed quaternion wasn't
  being passed to set_attitude_target(), resulting in an incorrect
  attitude setpoint. I've now fixed this issue.

- scripts: fix mavwp

- test: add test cases for new sensor orientation functions

- remove tf1 dep

- lib [\#319](https://github.com/mavlink/mavros/issues/319): Remove TF
  types from UAS

- plugin: param: new message type: ParamValue

- msgs: Move MAV_CMD values to separate msg

- plugin: command: fix build

- fix whitespaces in python scripts

- Merge pull request
  [\#312](https://github.com/mavlink/mavros/issues/312) from
  mhkabir/cam_imu_sync Camera IMU synchronisation support added

- Added launch file for PX4 posix sitl to launch gcs_bridge node for
  bridging posix and gazebo

- scripts: mavftp: little speed up by aligning access to payload length

- launch: Add optional log_output arg

- Merge branch 'orientation_enum_name'

  \* orientation_enum_name: distance_sensor
  [\#342](https://github.com/mavlink/mavros/issues/342): correct
  orientation parameter handling. lib
  [\#342](https://github.com/mavlink/mavros/issues/342): try to convert
  numeric value too px4_config: adapt to distance_sensor params to new
  features distance_sensor: restructure orientation matching and
  verification lib
  [\#342](https://github.com/mavlink/mavros/issues/342): Added sensor
  orientation string repr.

- lib [\#342](https://github.com/mavlink/mavros/issues/342): try to
  convert numeric value too

- px4_config: adapt to distance_sensor params to new features

- lib [\#342](https://github.com/mavlink/mavros/issues/342): Added
  sensor orientation string repr.

- launch: update local_position conf

- test: Add test for UAS::sensor_orientation_matching()

- Update cmake Eigen3 finding rules. Migration described at:
  <http://wiki.ros.org/jade/Migration#Eigen_CMake_Module_in_cmake_modules>

- lib [\#319](https://github.com/mavlink/mavros/issues/319),
  [\#341](https://github.com/mavlink/mavros/issues/341): preparation for
  str-\>MAV_SENSOR_ORIENTATION func

- lib [\#319](https://github.com/mavlink/mavros/issues/319): Return
  quaternion from UAS::sensor_matching()

- lib: Remove unneded NodeHandle

- launch fix [\#340](https://github.com/mavlink/mavros/issues/340):
  update default component id of PX4.

- plugin: sys_status: Add fallback to adressed version request.

- Can not remove tf package before
  [\#319](https://github.com/mavlink/mavros/issues/319) is done.
  tf::Vector3 and other tf1-bullet still in use.

- plugin: sys_status: Use broadcast for version request.

- fix [\#71](https://github.com/mavlink/mavros/issues/71): replace
  depend tf to tf2_ros.

- plugin: Use UAS::syncronized_header() for reduce LOC.

- lib [\#319](https://github.com/mavlink/mavros/issues/319): use similar
  names for covariances as eigen vector

- lib [\#319](https://github.com/mavlink/mavros/issues/319):
  transform_frame() for Covariance3x3

- lib [\#319](https://github.com/mavlink/mavros/issues/319): remove
  unused bullet based transform_frame()

- extras: vision_pose
  [\#71](https://github.com/mavlink/mavros/issues/71): Use TF2 listener.
  Also [\#319](https://github.com/mavlink/mavros/issues/319).

- plugin [\#71](https://github.com/mavlink/mavros/issues/71): Implement
  TF2 listener. Change param names. Breaks extras.

- uas [\#71](https://github.com/mavlink/mavros/issues/71): Use single
  TF2 objects for broadcasting and subscription.

- launch: Update configs.

- lib: Add UAS::quaternion_to_rpy()

- plugin: safety_area
  [\#319](https://github.com/mavlink/mavros/issues/319): Change
  transform_frame()

- plugin: local_position
  [\#71](https://github.com/mavlink/mavros/issues/71)
  [\#319](https://github.com/mavlink/mavros/issues/319): port to TF2 and
  Eigen

- lib: Add UAS::synchonized_header()

- plugin: command: Add command broadcasting support.

- Perform the autopilot version request as broadcast

- lib: Update PX4 mode list

- plugin: global_position
  [\#325](https://github.com/mavlink/mavros/issues/325): port tf
  broadcaster to tf2 Also
  [\#71](https://github.com/mavlink/mavros/issues/71).

- plugin: global_position
  [\#325](https://github.com/mavlink/mavros/issues/325): reenable UTM
  calc

- plugin: gps [\#325](https://github.com/mavlink/mavros/issues/325):
  remove gps plugin.

- plugin: global_position
  [\#325](https://github.com/mavlink/mavros/issues/325): merge
  gps_raw_int handler

- plugin: setpoint_accel
  [\#319](https://github.com/mavlink/mavros/issues/319): use eigen frame
  transform. I don't think that PX4 support any other frame than
  LOCAL_NED. So i removed comment. Also style fix in setpoint_velocity.

- plugin: setpoint_velocity
  [\#319](https://github.com/mavlink/mavros/issues/319): use eigen based
  frame transform.

- plugin: setpoint_position
  [\#273](https://github.com/mavlink/mavros/issues/273): remove PX4
  quirk, it is fixed.

- plugin: ftp: Update command enum.

- plugin: imu_pub fix
  [\#320](https://github.com/mavlink/mavros/issues/320): move constants
  outside class, else runtime linkage error.

- plugin: imu_pub [\#320](https://github.com/mavlink/mavros/issues/320):
  first attempt

- eigen [\#319](https://github.com/mavlink/mavros/issues/319): handy
  wrappers.

- eigen [\#319](https://github.com/mavlink/mavros/issues/319): add
  euler-quat function. Also
  [\#321](https://github.com/mavlink/mavros/issues/321).

- test [\#321](https://github.com/mavlink/mavros/issues/321): remove
  duplicated test cases, separate by library. Add test for checking
  compatibility of tf::quaternionFromRPY() and Eigen based math.

- test [\#321](https://github.com/mavlink/mavros/issues/321): testing
  eigen-based transforms. We should check what convention used by
  tf::Matrix to be sure that our method is compatible.

- mavros [\#319](https://github.com/mavlink/mavros/issues/319): Add
  Eigen dependency and cmake rule.

- test: test for UAS::transform_frame_attitude_rpy() (ERRORs!)

- test: test for UAS::transform_frame_xyz()

- test: Initial import test_frame_conv

- cam_imu_sync : fix running

- imu_cam_sync : fix formatting

- command handling in mavcmd for camera trigger

- Camera IMU synchronisation support added

- Contributors: Anurag Makineni, Lorenz Meier, Mohammed Kabir, TSC21,
  Vladimir Ermakov, devbharat

## 0.12.0 (2015-07-01)

- plugin: sys_time, sys_status
  [\#266](https://github.com/vooon/mavros/issues/266): check that rate
  is zero
- test [\#321](https://github.com/vooon/mavros/issues/321): disable
  tests for broken transforms.
- lib [\#321](https://github.com/vooon/mavros/issues/321): frame
  transform are broken. again! revert old math. RULE for me: do not
  accept patch without wide testing from author. That PR changes all
  plugins code, instead of do API, test and only after that touching
  working code. My bad.
- unittest: added 6x6 Covariance conversion test
- frame_conversions: update comments; filter covariance by value of
  element 0
- unittests: corrected outputs from conversion tests
- test: other quaternion transform tests
- test: UAS::transform_frame_attitude_q()
- test: test for UAS::transform_frame_attitude_rpy() (ERRORs!)
- test: test for UAS::transform_frame_xyz()
- test: Initial import test_frame_conv
- coverity: make them happy
- uncrustify: fix style on frame conversions
- uncrustify: includes
- plugin: sys_status
  [\#266](https://github.com/vooon/mavros/issues/266): replace period
  with rate parameter
- plugin: sys_time [\#266](https://github.com/vooon/mavros/issues/266):
  Replace period with rate parameters
- frame_conversion: last fix patch
- frame_conversions: use inline functions to identify direction of
  conversion
- changed frame conversion func name; add 3x3 cov matrix frame
  conversion; general doxygen comment cleanup
- frame_conversions: added covariance frame conversion for full pose 6x6
  matrix
- frame_conversions: added frame_conversion specific lib file; applied
  correct frame conversion between ENU\<-\>NED
- sys_status [\#300](https://github.com/vooon/mavros/issues/300): PX4
  place in \[0\] lest significant byte of git hash.
- sys_status fix [\#300](https://github.com/vooon/mavros/issues/300):
  fix u8-\>hex func.
- plugin: waypoint: cosmetics.
- vibration_plugin: first commit
- Changes some frames from world to body conversion for NED to ENU.
- mavsys [\#293](https://github.com/vooon/mavros/issues/293): add --wait
  option
- mavsys: Fix arguments help
- mavcmd [\#293](https://github.com/vooon/mavros/issues/293): Add --wait
  option. New function: util.wait_fcu_connection(timeout=None) implement
  wait option.
- sys_status [\#300](https://github.com/vooon/mavros/issues/300):
  AUTOPILOT_VERSION APM quirk
- mavros [\#302](https://github.com/vooon/mavros/issues/302): fix style
- mavros [\#302](https://github.com/vooon/mavros/issues/302): split UAS
  impl by function blocks
- mavros fix [\#301](https://github.com/vooon/mavros/issues/301): move
  sensor orientation util to UAS
- distance_sensor: typo; style fixe
- sensor_orientation: list values correction
- launch: APM:Plane 3.3.0 now support local_position. Blacklist
  distance_sensor.
- sensor_orientation: use MAX as last index macro
- distance_sensor: changed to usable config
- launch: APM:Plane 3.3.0 now support local_position. Blacklist
  distance_sensor.
- sensor_orientation: updated orientation enum; updated data type
- sensor_orientation: included array type on utils.h
- sensor_orientation: added sensor orientation matching helper func
- distance_sensor: updated config file
- distance_sensor: define sensor position through param config
- distance_sensor: array limiting; cast correction; other minor correc
- distance_sensor: small enhancements
- sys_status [\#293](https://github.com/vooon/mavros/issues/293):
  initialize state topic
- sys_status [\#293](https://github.com/vooon/mavros/issues/293): expose
  connection flag in mavros/State.
- Contributors: TSC21, Tony Baltovski, Vladimir Ermakov

## 0.11.2 (2015-04-26)

- plugin: param fix [\#276](https://github.com/vooon/mavros/issues/276):
  add check before reset request downcounter. If on MR request FCU
  responses param with different
  <span class="title-ref">param_index</span> do not reset repeat counter
  to prevent endless loop.
- gcs bridge fix [\#277](https://github.com/vooon/mavros/issues/277):
  add link diagnostics
- plugin: setpoint_position
  [\#273](https://github.com/vooon/mavros/issues/273): add quirk for
  PX4.
- readme: fir glossary misprint
- readme: add notes about catkin tool
- Contributors: Vladimir Ermakov

## 0.11.1 (2015-04-06)

- scripts [\#262](https://github.com/vooon/mavros/issues/262): update
  mavwp
- scripts [\#262](https://github.com/vooon/mavros/issues/262): mavsetp,
  new module mavros.setpoint
- mavftpfuse [\#129](https://github.com/vooon/mavros/issues/129): cache
  file attrs
- mavparam [\#262](https://github.com/vooon/mavros/issues/262): use
  get_topic()
- mavsys [\#262](https://github.com/vooon/mavros/issues/262): use
  get_topic()
- mavcmd [\#262](https://github.com/vooon/mavros/issues/262): use
  get_topic()
- mavftp [\#263](https://github.com/vooon/mavros/issues/263),
  [\#262](https://github.com/vooon/mavros/issues/262): use crc32
  checksums
- python [\#262](https://github.com/vooon/mavros/issues/262): add
  get_topic()
- Update local_position.cpp removed irritating comment
- readme: add short glossary
- plugin: setpoint_attitude: remove unneded ns
- Contributors: Marcel Stuettgen, Vladimir Ermakov

## 0.11.0 (2015-03-24)

- plugin: setpoint_position
  [\#247](https://github.com/vooon/mavros/issues/247): rename topic
- launch [\#257](https://github.com/vooon/mavros/issues/257): rename
  blacklist.yaml to pluginlists.yaml
- node [\#257](https://github.com/vooon/mavros/issues/257): implement
  while list.
- plugin: actuator_control
  [\#247](https://github.com/vooon/mavros/issues/247): update topic
  name.
- mavros: Initialize UAS before connecting plugin routing. Inspired by
  [\#256](https://github.com/vooon/mavros/issues/256).
- plugin: sys_status: Check sender id. Inspired by
  [\#256](https://github.com/vooon/mavros/issues/256).
- plugin: sys_status: Use WARN severity for unknown levels
- uas: Add <span class="title-ref">UAS::is_my_target()</span> Inspired
  by [\#256](https://github.com/vooon/mavros/issues/256).
- plugin: global_position: Fill status and covariance if no raw_fix.
  Additional fix for
  [\#252](https://github.com/vooon/mavros/issues/252).
- launch: change apm target component id APM uses 1/1 (sys/comp) by
  default.
- plugin: sys_status: publish state msg after updating uas Before this
  commit, the custom mode string published in the state message was
  computed using the autopilot type from the previous heartbeat
  message--*not* the autopilot type from the current hearbeat message.
  Normally that isn't a problem, but when running a GCS and mavros
  concurrently, both connected to an FCU that routes mavlink packets
  (such as APM), then this causes the custom mode to be computed
  incorrectly, because the mode string for the GCS's hearbeat packet
  will be computed using the FCU's autopilot type, and the mode string
  for the FCU's heartbeat packet will be computed using the GCS's
  autopilot type.
- plugin: global_position: fix nullptr crash This fixes a crash in cases
  where a GLOBAL_POSITION_INT message is received before a GPS_RAW_INT
  message, causing the <span class="title-ref">gps_fix</span> pointer
  member to be dereferenced before it has been set.
- msgs: fix spelling, add version rq.
- coverity: init ctor in 3dr_radio
- launch fix [\#249](https://github.com/vooon/mavros/issues/249): update
  apm blacklist
- launch: rename APM2 to APM.
- launch [\#211](https://github.com/vooon/mavros/issues/211): update
  configs
- plugin: gps: remove unused param
- plugin: sys_time: remove unused param
- launch fix [\#248](https://github.com/vooon/mavros/issues/248): remove
  radio launch
- plugin: 3dr_radio [\#248](https://github.com/vooon/mavros/issues/248):
  add/remove diag conditionally
- plugin: sys_status: move connection params to ns
- plugin: sys_time: fix
  [\#206](https://github.com/vooon/mavros/issues/206) (param ns)
- node: Inform what dialect built-in node
- plugin: sys_status: Conditionaly add APM diag
- plugin: sys_status: fix
  [\#244](https://github.com/vooon/mavros/issues/244)
- uas [\#244](https://github.com/vooon/mavros/issues/244): add enum
  lookups
- package: update lic
- license [\#242](https://github.com/vooon/mavros/issues/242): update
  mavros headers
- plugin: local_positon: use auto
- plugin: imu_pub: Update UAS store.
- plugin: gps: remove diag class, change UAS storage API.
- plugin api [\#241](https://github.com/vooon/mavros/issues/241): move
  diag updater to UAS.
- plugin api [\#241](https://github.com/vooon/mavros/issues/241): remove
  global private node handle. Now all plugins should define their local
  node handle (see dummy.cpp). Also partially does
  [\#233](https://github.com/vooon/mavros/issues/233) (unmerge setpoint
  topic namespace).
- plugin api [\#241](https://github.com/vooon/mavros/issues/241): remove
  <span class="title-ref">get_name()</span>
- package: mavros now has any-link proxy, not only UDP
- Update years. I left gpl header, but it is BSD too.
- Add BSD license option
  [\#220](https://github.com/vooon/mavros/issues/220)
- plugin: sys_status: AUTOPILOT_VERSION support. Fix
  [\#96](https://github.com/vooon/mavros/issues/96).
- mavros fix [\#235](https://github.com/vooon/mavros/issues/235): Use
  AsyncSpinner to allow plugins chat. Old single-threaded spinner have a
  dead-lock if you tried to call a service from for example timer
  callback. For now i hardcoded thread count (4).
- uncrustify: actuator_control
- Merge branch 'master' of github.com:mstuettgen/Mavros
- fixed missing ;
- code cosmetics
- further removed unneeded white spaces and minor code cosmetics
- fixed timestamp and commented in the not-working function call
- code cosmetics, removed whitespaces and re-ordered function signatures
- more code comment cosmetic
- code comment cosmetic
- uncrustify: fix style
- readme: add contributing notes
- uncrustify: mavros base plugins
- uncrustify: mavros lib
- uncrustify: mavros headers
- tools: add uncrustify cfg for fixing codestyle Actually it different
  from my codestyle, but much closer than others.
- added more const to function calls to ensure data consistency
- modified code to fit new message
- added group_mix to ActuatorControl.msg and a link to mixing-wiki
- plugin: rc_io: Add override support warning
- REALLY added ActuatorControl.msg
- added ActuatorControl.msg
- fixed latest compiler error
- renamed cpp file to actuator_control.cpp and added the new plugin to
  mavros_plugins.xml
- removed unneeded Mixinx and reverse_throttle, and unneeded variables
  in function signatures
- inital draft for set_actuator_control plugin
- launch: enable setpoint plugins for APM As of ArduCopter 3.2, APM
  supports position and velocity setpoints via
  SET_POSITION_TARGET_LOCAL_NED.
- plugin: setpoint_velocity: Fix vx setpoint vz should have been vx.
- Contributors: Clay McClure, Marcel Stuettgen, Vladimir Ermakov

## 0.10.2 (2015-02-25)

- Document launch files
- launch: Fix vim modelines
  [\#213](https://github.com/vooon/mavros/issues/213)
- launch [\#210](https://github.com/vooon/mavros/issues/210): blacklist
  image_pub by px4 default. Fix
  [\#210](https://github.com/vooon/mavros/issues/210).
- Contributors: Clay McClure, Vladimir Ermakov

## 0.10.1 (2015-02-02)

- Fix @mhkabir name in contributors.
- uas [\#200](https://github.com/vooon/mavros/issues/200): Add APM:Rover
  custom mode decoding. Fix
  [\#200](https://github.com/vooon/mavros/issues/200).
- uas [\#200](https://github.com/vooon/mavros/issues/200): Update
  APM:Plane and APM:Copter modes.
- Contributors: Vladimir Ermakov

## 0.10.0 (2015-01-24)

- mavros [\#154](https://github.com/vooon/mavros/issues/154): Add IO
  stats to diagnostics. Fix
  [\#154](https://github.com/vooon/mavros/issues/154).
- Add rosindex metadata
- plugin: ftp: init ctor.
- plugin: sts_time: Code cleanup and codestyle fix.
- plugin: command: Quirk for older FCU's (component_id) Older FCU's
  expect that commands addtessed to MAV_COMP_ID_SYSTEM_CONTROL. Now
  there parameter:
  <span class="title-ref">~cmd/use_comp_id_system_control</span>
- plugin: rc_io: [\#185](https://github.com/vooon/mavros/issues/185) Use
  synchronized timestamp.
- plugin: gps: [\#185](https://github.com/vooon/mavros/issues/185) use
  synchronized timestamp common.xml tells that GPS_RAW_INT have
  time_usec stamps.
- uas: Fix ros timestamp calculation. Issues:
  [\#186](https://github.com/vooon/mavros/issues/186),
  [\#185](https://github.com/vooon/mavros/issues/185).
- plugin: add synchronisation to most plugins (fixed) Closes
  [\#186](https://github.com/vooon/mavros/issues/186).
- readme: Add notes about coordinate frame conversions
  [\#49](https://github.com/vooon/mavros/issues/49)
- Contributors: Mohammed Kabir, Vladimir Ermakov

## 0.9.4 (2015-01-06)

- plugin: sys_time: enable EMA
- Contributors: Mohammed Kabir

## 0.9.3 (2014-12-30)

- plugin: visualization finshed
- Restore EMA. Works better for low rates.
- Update sys_time.cpp
- plugin : add time offset field to dt_diag
- Final fixes
- minor
- plugin : fixes timesync. FCU support checked.
- Visualisation system import
- param: Fix float copying too
- param: Fix missing
- param: Trynig to fix 'crosses initialization of XXX' error.
- param: Try to fix [\#170](https://github.com/vooon/mavros/issues/170).
- Update units
- New message, moving average compensation
- Initial import new sync interface
- plugin: sys_status: Enable TERRAIN health decoding.
- Contributors: Mohammed Kabir, Vladimir Ermakov

## 0.9.2 (2014-11-04)

## 0.9.1 (2014-11-03)

- Update installation notes for
  [\#162](https://github.com/vooon/mavros/issues/162)
- Contributors: Vladimir Ermakov

## 0.9.0 (2014-11-03)

## 0.8.2 (2014-11-03)

- REP140: update package.xml format. Hydro don't accept this format
  correctly, but after split i can update.
- Contributors: Vladimir Ermakov

## 0.8.1 (2014-11-02)

- fix build deps for gcs_bridge
- mavconn [\#161](https://github.com/vooon/mavros/issues/161): Enable
  rosconsole bridge.
- mavconn [\#161](https://github.com/vooon/mavros/issues/161): Move
  mavconn tests.
- mavconn [\#161](https://github.com/vooon/mavros/issues/161): Fix
  headers used in mavros. Add readme.
- mavconn [\#161](https://github.com/vooon/mavros/issues/161): Fix
  mavros build.
- mavconn [\#161](https://github.com/vooon/mavros/issues/161): Move
  library to its own package Also rosconsole replaced by console_bridge,
  so now library can be used without ros infrastructure.
- plugin: sys_time: Set right suffixes to uint64_t constants. Issue
  [\#156](https://github.com/vooon/mavros/issues/156).
- plugin: sys_time: Add time syncronization diag. Issue
  [\#156](https://github.com/vooon/mavros/issues/156).
- plugin: sys_time: Debug result. Issue
  [\#156](https://github.com/vooon/mavros/issues/156).
- plugin: Store time offset in UAS. TODO: implement fcu_time(). Issue
  [\#156](https://github.com/vooon/mavros/issues/156).
- plugin: sys_time: Fix code style. Also reduce class variables count
  (most not used outside the method). Issue
  [\#156](https://github.com/vooon/mavros/issues/156).
- Update repo links. Package moved to mavlink organization.
- Nanosecond fix
- Fix
- Fixes
- Update sys_time.cpp
- Update sys_time.cpp
- Update sys_time.cpp
- Update sys_time.cpp
- Update CMakeLists.txt
- Update mavros_plugins.xml
- Update sys_time.cpp
- Fix build
- sys_time import. Removed all time related stuff from gps and
  sys_status
- Initial sys_time plugin import
- plugin: ftp: Bytes written now transfered in payload.
- Contributors: Mohammed Kabir, Vladimir Ermakov

## 0.8.0 (2014-09-22)

- plugin: ftp: Disable debugging and change level for some log messages.
  Issue [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Translate protocol errors to errno. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- scripts: mavftp: Add upload subcommand. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- python: Add more ftp utils. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Fix write offset calculation. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Add <FTP:Checksum>. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Add support for <FTP:Rename>. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- python: Add <FTP:Truncate>
- plugin: ftp: Add <FTP:Truncate> call. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- python: Move common mission classes to mavros.mission module. Issue
  [\#157](https://github.com/vooon/mavros/issues/157).
- python: Move useful utils to mavros.param module. Issue
  [\#157](https://github.com/vooon/mavros/issues/157).
- python: Move common utils to mavros.utils module. Issue
  [\#157](https://github.com/vooon/mavros/issues/157).
- python: Create python module for ftp utils. Issue
  [\#128](https://github.com/vooon/mavros/issues/128),
  [\#157](https://github.com/vooon/mavros/issues/157).
- scripts: ftp: Implement file-like object for IO. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Implement write file. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- scripts: mavftp: Add remove subcommand. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Add <FTP:Remove> call. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Add response errno from server.
- plugin: ftp: Add support for 'Skip' list entries. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- scripts: mavftp: Add mkdir/rmdir support. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Add mkdir/rmdir support. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugins: ftp: Update protocol headers. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- Revert "Update package.xml format to REP140 (2)." This reverts commit
  81286eb84090a95759591cfab89dd9718ff35b7e. ROS Hydro don't fully
  support REP140: rospack can't find plugin descriptions. Fix
  [\#151](https://github.com/vooon/mavros/issues/151).
- scripts: mavwp: Fix --follow mode
- plugin: imu_pub: Fix RAW_IMU/SCALED_IMU angular scale constant. Fix
  [\#152](https://github.com/vooon/mavros/issues/152).
- launch: remove px4_local_gcs.launch again. It removed in
  826be386938c2735c9dab72283ba4ac1c68dc860, but accidentally returned.
- extras: launch: Use includes. Fix
  [\#144](https://github.com/vooon/mavros/issues/144).
- launch: PX4: use node.launch in PX4 scripts. Also remove
  px4_local_gcs.launch: please use <span class="title-ref">roslaunch
  mavros px4.launch gcs_url:=udp://@localhost</span> instead. Issue
  [\#144](https://github.com/vooon/mavros/issues/144).
- launch: APM2: Add node.launch and update apm scripts to use it. Issue
  [\#144](https://github.com/vooon/mavros/issues/144).
- plugin: command: Fix CommandInt x,y types.
- Update package.xml format to REP140 (2). Fix
  [\#104](https://github.com/vooon/mavros/issues/104).
- launch: Blacklist FTP for APM.
- scripts: mavwp: Add decoding for some DO-\* mission items.
- scripts: mavwp: Add preserve home location option at load operation.
  Useful if FCU stores home location in WP0 (APM).
- Added src location.
- Updated README wstool instructions.
- plugin: ftp: Init ctor
- service: mavftp: Initial import. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Implemnet reset call. Sometimes kCmdReset can restore
  normal operation, but it might be dangerous. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Implement <FTP:Read> call. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Fix open error. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Implement <FTP:Open> (read) and <FTP:Close>. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Implement <FTP:List> method. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Implement list parsing Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Fix CRC32 calculation. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Add plugin skeleton. Based on QGroundContol
  QGCUASFileManager.h/cc. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: ftp: Add size info
- plugin: ftp: Add plugin service API. Issue
  [\#128](https://github.com/vooon/mavros/issues/128).
- plugin: vfr_hud: Initial import. Also this plugin publish APM specific
  WIND estimation message. Fix
  [\#86](https://github.com/vooon/mavros/issues/86).
- node: coverity fails at UAS initilizer list
- plugin: setpoint_attitude: Init ctor, remove code dup.
- cmake: Add check MAVLINK_DIALECT value Fix
  [\#139](https://github.com/vooon/mavros/issues/139).
- Move common cmake rules to modules. Same mech as in
  <span class="title-ref">cmake_modules</span> package. Issue
  [\#139](https://github.com/vooon/mavros/issues/139).
- launch: corrected launch for gcs bridge
- scripts: mavsetp: Fix misprint.
- launch files: added px4 launch files for connection with radio and gcs
- scripts: mavsetp: Fix twist.angular vector construction. Small style
  fix.
- Update doxygen documentation. Add split lines in UAS, and make
  UAS.connection atomic. Add rosdoc configuration for mavros_extras.
- scripts: mavsetp: corrected API; added possibility of parse angles in
  dg or rad
- scripts: mavsetp: corrected msg API; mavteleop: added prefix to rc
  override
- scripts: mavsetp: added local accel; corrected how the OFFBOARD mode
  is swtch.
- scripts: mavsetp: changed the way offboard mode is switched
- node: init ctor (coverity)
- nodelib: add std::array header
- return msg generator deps for mavconn
- scripts: mavsys: Implement set rate command.
- scripts: Add mavsys tool. Implented only
  <span class="title-ref">mode</span> operation. Issue
  [\#134](https://github.com/vooon/mavros/issues/134).
- plugin: sys_status: Implement set_mode service. Previous command
  shortcut removed. Issue
  [\#136](https://github.com/vooon/mavros/issues/136),
  [\#134](https://github.com/vooon/mavros/issues/134).
- node: Implement reverse mode lookup. Issue
  [\#136](https://github.com/vooon/mavros/issues/136).
- plugin: sys_status: Move custom mode decoder to UAS. Issue
  [\#136](https://github.com/vooon/mavros/issues/136).
- node: Catch URL open exception. Also update connection pointer type.
- nodelib: move sources to subdir
- node: Move UAS to mavros namespace
- node: Move node code to library.
- node: Catch DeviceError; use C++11 foreach shugar.
- plugin: command: Add COMMAND_INT suport. Fix
  [\#98](https://github.com/vooon/mavros/issues/98).
- Contributors: Nuno Marques, Tony Baltovski, Vladimir Ermakov

## 0.7.1 (2014-08-25)

- plugins: setpoint: Update SET_POSITION_TARGET_LOCAL_NED message. Fix
  [\#131](https://github.com/vooon/mavros/issues/131).
- scripts: mavsetp: Enable OFFBOARD mode. Issue
  [\#126](https://github.com/vooon/mavros/issues/126).
- plugin: command: Add guided_enable shortcut It enable PX4 OFFBOARD
  mode. Issue [\#126](https://github.com/vooon/mavros/issues/126).
- scripts: Add mavsetp script. Only local setpoint for now. Issue
  [\#126](https://github.com/vooon/mavros/issues/126).
- plugins: Change UAS FCU link name. Reduce smart pointer count, that
  hold fcu link object.
- scripts: mavcmd: Add takeoffcur and landcur commands Fix
  [\#91](https://github.com/vooon/mavros/issues/91),
  [\#92](https://github.com/vooon/mavros/issues/92). Inspired by
  [\#125](https://github.com/vooon/mavros/issues/125).
- Closes [\#122](https://github.com/vooon/mavros/issues/122), closes
  [\#123](https://github.com/vooon/mavros/issues/123); plugins: move
  mocap & vision plugins to extras, change vision plugins name
- plugins: UAS remove std::atomic\<double\> It don't work at some
  compilers. Issue [\#89](https://github.com/vooon/mavros/issues/89).
- plugin: global_position: Fill NavSatFix status filed. Issue
  [\#87](https://github.com/vooon/mavros/issues/87),
  [\#118](https://github.com/vooon/mavros/issues/118).
- plugins: Add GPS data to UAS
- plugins: Move setpoint_mixin.h Fix
  [\#120](https://github.com/vooon/mavros/issues/120).
- plugin: mocap: Fix load. Issue
  [\#121](https://github.com/vooon/mavros/issues/121).
- plugins: global_position: get pose orientation from the one stored in
  uas
- plugins: global_position: use relative_alt on position.z;
  mavros_plugins.xml - corrected declaration of mocap_pose_estimate
- plugin - global_position - changed parameter path / orientation source
- launch: APM2 blacklist global_position plugin
- plugin: global_position: Unit unification.
- plugin: global_position: Move heaedr; Style fix.
- added rel_pos and compass_hdg pub; minor corrections
- Merge branch 'master' of <https://github.com/vooon/mavros> into
  global_position
- global_position plugin - initial commit
- launch: APM2 blacklist mocap plugin.
- Updated mavros_plugins.xml
- Fixed dual sources error warning.
- Fixed styles.
- Minor changes.
- added time stamp to received msgs
- Removed un-needed times.
- Added mocap_pose_estimate plugin.
- Code style update
- setpoint attitude change - warning message
- Update on setpoint_attitude plugin
  - changed Twist to TwistStamped
  - added reverse_throttle option for throttle control
  - use cmd_vel as the same topic to control linear a angular velocities
    (it's commonly used by controllers)
  - added normalization filter to thrust
- node: Remove deprecated conn parameters. Fix
  [\#108](https://github.com/vooon/mavros/issues/108)
- plugin: vision_speed: Update plugin API.
- plugin: setpoint_attitude: Update plugin API.
- plugin: setpoint_accel: Update plugin API.
- plugin: setpoint_velocity: Update plugin API.
- plugin: 3dr_radio: Update plugin API.
- plugin: safety_area: Update plugin API.
- plugin: setpoint_position: Update plugin API.
- plugin: vision_position: Update plugin API.
- plugin: local_position: Update plugin API.
- plugin: command: Update plugin API.
- plugin: rc_io: Update plugin API.
- plugin: waypoint: Update plugin API.
- plugin: param: Update plugin API.
- plugin: gps: Update plugin API.
- plugin: imu_pub: Update plugin API.
- plugin: sys_status: Update plugin API.
- plugin: Update plugin API.
- plugins: disable most of plugins
- plugin: setpoint_attitude: Add thrust topic. Fix
  [\#106](https://github.com/vooon/mavros/issues/106).
- Fix URLs in readme
- mavros -\> ros-message parameter fix only parameter1 was forwarded
  into the ros message
- Switch travis to pixhawk dialect. Default dialect build by ros
  buildfarm. Also remove duplicate ci statuses from mavros readme.
- Contributors: Nuno Marques, Tony Baltovski, Vladimir Ermakov, mthz

## 0.7.0 (2014-08-11)

- Add package index readme, Fix
  [\#101](https://github.com/vooon/mavros/issues/101)

- move mavros to subdirectory,
  [\#101](https://github.com/vooon/mavros/issues/101)

- Merge branch 'master' of github.com:vooon/mavros

  \* 'master' of github.com:vooon/mavros: Add link to ros-\*-mavlink
  package wiki page.

- plugins: setpoint: Update setpoint message name. Issue
  [\#94](https://github.com/vooon/mavros/issues/94), Fix
  [\#97](https://github.com/vooon/mavros/issues/97).

- plugin: setpoint_attitude: Update message name. Issues
  [\#94](https://github.com/vooon/mavros/issues/94),
  [\#97](https://github.com/vooon/mavros/issues/97).

- Add link to ros-\*-mavlink package wiki page.

- plugin: gps: Fix gcc 4.6 build (atomic). Not recommended to use
  std::atomic with gcc 4.6. So i limited to prederined atomics for
  simple types like int, float etc.

- plugin: sys_status: Implement PX4 mode decoding. Fix
  [\#84](https://github.com/vooon/mavros/issues/84).

- plugin: gps: Add EPH & EPV to diagnostic. Issue
  [\#95](https://github.com/vooon/mavros/issues/95)

- plugin: gps: Move message processing to individual handlers. Issue
  [\#95](https://github.com/vooon/mavros/issues/95).

- plugin: rc_io: Replace override service with topic. (ROS API change).
  Fix [\#93](https://github.com/vooon/mavros/issues/93).

- Add dialect selection notes

- plugins: Change severity for param & wp done messages.

- plugins: Store raw autopilot & mav type values. This may fix or not
  issue [\#89](https://github.com/vooon/mavros/issues/89).

- plugins: init ctor (coverity)

- plugin: imu_pub: Add ATTITUDE_QUATERNION support. Also reduce
  copy-paste and use mode readable bitmask check. Fix
  [\#85](https://github.com/vooon/mavros/issues/85).

- scriptis: mavcmd: Spelling

- scripits: Add mavcmd tool

- Add links to mavros_extras

- param: sys_status: Option to disable diagnostics (except heartbeat)

- plugin: command: Add takeoff and land aliases. Issue
  [\#68](https://github.com/vooon/mavros/issues/68).

- plugin: command: Add quirk for PX4. Fix
  [\#82](https://github.com/vooon/mavros/issues/82).

- plugin: Add UAS.is_px4() helper. Replace some locks with atomic. Issue
  [\#82](https://github.com/vooon/mavros/issues/82).

- launch: Clear PX4 blacklist. Issue
  [\#68](https://github.com/vooon/mavros/issues/68).

- launch: Add target ids. Also fix PX4 wrong ?ids usage (it set mavros
  ids, not target). Issue
  [\#68](https://github.com/vooon/mavros/issues/68).

- plugin: imu_pub: Fix HRIMU pressure calc. 1 mBar is 100 Pa. Fix
  [\#79](https://github.com/vooon/mavros/issues/79).

- plugins: C++11 chrono want time by ref, return \*\_DT Fix
  [\#80](https://github.com/vooon/mavros/issues/80).

- plugins: Replace boost threads with C++11. And remove boost thread
  library from build rules. Issue
  [\#80](https://github.com/vooon/mavros/issues/80).

- plugins: Replace Boost condition variables with C++11 Issue
  [\#80](https://github.com/vooon/mavros/issues/80).

- plugins: Replace boost mutexes with C++11. Issue
  [\#80](https://github.com/vooon/mavros/issues/80).

- travis clang to old, fails on boost signals2 library. disable.

- travis: enable clang build.

- node: Make project buildable by clang. Clang produce more readable
  errors and provide some static code analysis, so i want ability to
  build mavros with that compilator.

- plugins: replace initial memset with c++ initializer list

- launch: PX4 default ids=1,50. Also waypoint plugin works (with
  first_pos_control_flight-5273-gd3d5aa9). Issue
  [\#68](https://github.com/vooon/mavros/issues/68).

- launch: Use connection URL

- plugin: vision_speed: Initial import. Fix
  [\#67](https://github.com/vooon/mavros/issues/67).

- plugin: sys_status: Add SYSTEM_TIME sync send. Fix
  [\#78](https://github.com/vooon/mavros/issues/78).

- plugin: sys_status: Decode sensor health field. Fix
  [\#75](https://github.com/vooon/mavros/issues/75).

- Add ci badges to readme

- plugin: param: erase invalidates iterator. Real error found by
  coverity :)

- plugins: Init ctor

- plugins: Add ctor initialization. Coverity recommends init all data
  members.

- test: trying travis-ci && coverity integration. Real ci doing by ros
  buildfarm.

- plugins: Fix clang-check errors.

- test: Add tcp client reconnect test. Issue
  [\#72](https://github.com/vooon/mavros/issues/72).

- test: Split open_url test to individual tests. Also removed tcp client
  deletion on close, heisenbug here. Issue
  [\#72](https://github.com/vooon/mavros/issues/72).

- mavconn: Emit port_closed after thread stop. Also use tx state flag,
  improve error messages and move io post out of critical section. Issue
  [\#72](https://github.com/vooon/mavros/issues/72).

- mavconn: Fix TCP server client deletion. Issue
  [\#72](https://github.com/vooon/mavros/issues/72).

- test: Remove not needed sleep.

- mavconn: Remove new MsgBuffer dup. Message drop if closed. Issue
  [\#72](https://github.com/vooon/mavros/issues/72).

- mavconn: Fix TCP server. Issue
  [\#72](https://github.com/vooon/mavros/issues/72).

- launch: APM2: Blacklist extras.

- mavconn: Add mutex to channel allocation.

- mavconn: Fix TCP server for gcc 4.6 Fix
  [\#74](https://github.com/vooon/mavros/issues/74).

- Remove libev from package. Issue
  [\#72](https://github.com/vooon/mavros/issues/72).

- mavconn: GCC 4.6 does not support typedef like using. Issue
  [\#74](https://github.com/vooon/mavros/issues/74).

- Merge pull request [\#73](https://github.com/vooon/mavros/issues/73)
  from vooon/mavconn-revert-asio mavconn: Revert to Boost.ASIO

- mavconn: Cleanup boost threads. I will use C++11 standard libs. Issue
  [\#72](https://github.com/vooon/mavros/issues/72).

- mavconn: Remove libev default loop thread. Issue
  [\#72](https://github.com/vooon/mavros/issues/72).

- mavconn: Port MAVConnTCPServer to Boost.ASIO. TCP send test fails.
  Issue [\#72](https://github.com/vooon/mavros/issues/72).

- mavconn: Port MAVConnTCPClient to Boost.ASIO. Also it disables
  MAVConnTCPServer before i rewrite it. Issue
  [\#72](https://github.com/vooon/mavros/issues/72).

- mavconn: Revert MAConnSerial back to Boost.ASIO. Issue
  [\#72](https://github.com/vooon/mavros/issues/72).

- test: Fix send_message tests. Use C++11. Issue
  [\#72](https://github.com/vooon/mavros/issues/72).

- mavconn: Revert MAVConnUDP back to Boost.ASIO. Also starting to change
  boost threads and mutexes to C++11. Issue
  [\#72](https://github.com/vooon/mavros/issues/72).

- test: Enable send tests. Issue
  [\#72](https://github.com/vooon/mavros/issues/72).

- test: And hand test for mavconn hangs. Issue
  [\#72](https://github.com/vooon/mavros/issues/72).

- node: Remove anonimous flag from gcs_bridge. Rename node if you want
  start several copies.

- install: Remove duplicate

- node: Fix mavros_node termination message. Issue
  [\#58](https://github.com/vooon/mavros/issues/58).

- node: Use URL in mavros_node. Fix
  [\#58](https://github.com/vooon/mavros/issues/58).

- node: Use URL in gcs_bridge. Issue
  [\#58](https://github.com/vooon/mavros/issues/58).

- node: Rename ros_udp to gcs_bridge. Because now it's not UDP only.
  Issue [\#58](https://github.com/vooon/mavros/issues/58).

- Cleanup boost components

- mavconn: Implement URL parsing. Supported shemas:

  - Serial:
    <span class="title-ref">/path/to/serial/device\[:baudrate\]</span>
  - Serial:
    <span class="title-ref">serial:///path/to/serial/device\[:baudrate\]\[?ids=sysid,compid\]</span>
  - UDP:
    <span class="title-ref">udp://\[bind_host\[:port\]\]@\[remote_host\[:port\]\]\[/?ids=sysid,compid\]</span>
  - TCP client:
    <span class="title-ref">tcp://\[server_host\]\[:port\]\[/?ids=sysid,compid\]</span>

  \* TCP server:
  <span class="title-ref">tcp-l://\[bind_port\]\[:port\]\[/?ids=sysid,compid\]</span>
  Note: ids from URL overrides ids given to open_url(). Issue
  [\#58](https://github.com/vooon/mavros/issues/58).

- test: Add tests for UDP, TCP, SERIAL. Send message testa are broken,
  need to find workaround. Fix
  [\#70](https://github.com/vooon/mavros/issues/70).

- plugin: vision_position: Add transform timestamp check. Issue
  [\#60](https://github.com/vooon/mavros/issues/60).

- mavconn: Implement TCP server mode. Fix
  [\#57](https://github.com/vooon/mavros/issues/57).

- mavconn: Initial support for TCP client mode. Issue
  [\#57](https://github.com/vooon/mavros/issues/57).

- mavconn: Boost::asio cleanup.

- plugin: Remove TimerService from UAS. Fix
  [\#59](https://github.com/vooon/mavros/issues/59).

- plugin: param: Add state check to sheduled pull.

- mavparam: Add force pull.

- plugin: param: Use ros::Timer for timeouts Also new option for force
  pull parameters from FCU instead of cache. Fix
  [\#59](https://github.com/vooon/mavros/issues/59).

- Add mavsafety info to README.

- launch: Add apm2_radio.launch (for use with 3DR Radio)

- plugin: 3dr_radio: Fix build error. Issue
  [\#62](https://github.com/vooon/mavros/issues/62).

- plugin: 3dr_radio: Publish status data for rqt_plot Also tested with
  SiK 1.7. Fix [\#62](https://github.com/vooon/mavros/issues/62).

- plugin: setpoint_attitude: Fix ENU-\>NED conversion. Fix
  [\#64](https://github.com/vooon/mavros/issues/64). Related
  [\#33](https://github.com/vooon/mavros/issues/33),
  [\#49](https://github.com/vooon/mavros/issues/49).

- launch: Add setpoint plugins to APM2 blacklist

- plugin: setpoint_attitude: Initial import. XXX: need frame conversion
  [\#49](https://github.com/vooon/mavros/issues/49). Issue
  [\#33](https://github.com/vooon/mavros/issues/33),
  [\#64](https://github.com/vooon/mavros/issues/64).

- plugin: Move common tf code to mixin. Remove copy-paste tf_listener.
  Issue [\#33](https://github.com/vooon/mavros/issues/33).

- plugin: setpoint_position: Generalize topic NS with other
  <span class="title-ref">setpoint\_\*</span> Issue
  [\#33](https://github.com/vooon/mavros/issues/33),
  [\#61](https://github.com/vooon/mavros/issues/61).

- plugin: setpoint_accel: Initial import. Issues:
  [\#33](https://github.com/vooon/mavros/issues/33),
  [\#61](https://github.com/vooon/mavros/issues/61).

- plugin: position_velocity: Initial import. Also it fix ignore mask in
  setpoint_position. Issues
  [\#33](https://github.com/vooon/mavros/issues/33),
  [\#61](https://github.com/vooon/mavros/issues/61).

- plugins: 3rd_radio: Initial import. Untested. Issue
  [\#61](https://github.com/vooon/mavros/issues/61).

- scripts: Add mavsafety tool. Also add safety_area to APM2 blacklist.
  Fix [\#51](https://github.com/vooon/mavros/issues/51).

- plugins: safty_area: Initial import. This plugin listen
  <span class="title-ref">~/safety_area/set</span> and send it's data to
  FCU. Issue [\#51](https://github.com/vooon/mavros/issues/51).

- plugins: position: Add TF rate limit. Issue
  [\#33](https://github.com/vooon/mavros/issues/33).

- plugin: waypoint: Use ros::Timer for timeouts. Also add some debug
  messages for next debugging PX4. Issue
  [\#59](https://github.com/vooon/mavros/issues/59).

- plugin: sys_status: Use ros::Timer for timeouts Also move message rx
  to it's own handlers. Issue
  [\#59](https://github.com/vooon/mavros/issues/59).

- Remove rosdep.yaml and update readme

- Add deb build notes to readme. Issue
  [\#55](https://github.com/vooon/mavros/issues/55).

- Add sudo notes to readme.

- Merge pull request [\#56](https://github.com/vooon/mavros/issues/56)
  from vooon/54_try_libev Switch to libev

- Add libev to README

- package: Add temporary rosdep for libev-dev. Issue
  [\#54](https://github.com/vooon/mavros/issues/54).

- mavconn: Move MAVConnUDP to libev. And fix docs in serial. Issue
  [\#54](https://github.com/vooon/mavros/issues/54).

- mavconn: Move MAVConnSerial to libev. Adds stub for open URL function.
  Issure [\#54](https://github.com/vooon/mavros/issues/54).

- Contributors: Vladimir Ermakov, Mohammed Kabir, Nuno Marques, Glenn
  Gregory

## 0.6.0 (2014-07-17)

- plugin: local_position: Use same timestamp in topic and TF. Issue
  [\#33](https://github.com/vooon/mavros/issues/33).
- plugins: TF thread required, remove notes. Issue
  [\#33](https://github.com/vooon/mavros/issues/33).
- launch: Add example launch for PX4 Issue
  [\#45](https://github.com/vooon/mavros/issues/45).
- plugin: imu_pub: Fix attitude store in UAS Issue
  [\#33](https://github.com/vooon/mavros/issues/33). Fix
  [\#53](https://github.com/vooon/mavros/issues/53).
- plugins: Disable position topics if tf_listen enabled Also change
  default frame names: <span class="title-ref">vision</span> and
  <span class="title-ref">setpoint</span>. Issue
  [\#33](https://github.com/vooon/mavros/issues/33).
- plugins: Fix typo in frame_id params. Issue
  [\#33](https://github.com/vooon/mavros/issues/33).
- plugins: Add vision and setpoint TF listeners Also change parameter
  names to same style. Issue
  [\#33](https://github.com/vooon/mavros/issues/33).
- plugin: vision_position: Add PositionWithCovarianceStamped option
  Issue [\#33](https://github.com/vooon/mavros/issues/33).
- Add boost filesystem lib to link On some platforms its absence breaks
  build by: undefined reference to
  <span class="title-ref">boost::filesystem::path::codecvt()</span>
- launch: Add example for APM2 Fix
  [\#45](https://github.com/vooon/mavros/issues/45).
- plugin: setpoint_position: Initial import And some small doc changes
  in other position plugins. Issue
  [\#33](https://github.com/vooon/mavros/issues/33).
- node: Add connection change message Fix
  [\#52](https://github.com/vooon/mavros/issues/52).
- plugins: vision_position: Initial import TODO: check ENU-\>NED maths.
  Issue [\#33](https://github.com/vooon/mavros/issues/33).
- plugins: Remove unneded 'FCU' from diag
- plugin: local_position: Change plane conversion Bug:
  [\#49](https://github.com/vooon/mavros/issues/49).
- plugin: imu_pub: Fix magnetic vector convertions Bug:
  [\#49](https://github.com/vooon/mavros/issues/49).
- Use dialects list from package
- plugin: local_position: Fix orientation source Part of
  [\#33](https://github.com/vooon/mavros/issues/33).
- node: Show target system on startup Fix
  [\#47](https://github.com/vooon/mavros/issues/47).
- plugin: local_position: Initial add Receive LOCAL_POSITION_NED message
  and publish it via TF and PoseStamped topic in ENU frame. Part of
  [\#33](https://github.com/vooon/mavros/issues/33).
- node: Use boost::make_shared for message allocation Fix
  [\#46](https://github.com/vooon/mavros/issues/46).
- plugins: Use boost::make_shared for message allocation Part of
  [\#46](https://github.com/vooon/mavros/issues/46).
- plugin: imu_pub: Fix misprint in fill function Fix magnetometer vector
  convertion (HR IMU). Related
  [\#33](https://github.com/vooon/mavros/issues/33).
- plugin: imu_pub: setup cleanup.
- Update readme
- plugin: gps: Fix gps_vel calculation Fix
  [\#42](https://github.com/vooon/mavros/issues/42).
- plugins: Make name and messages methods const. (breaking). WARNING:
  this change broke external plugins. Please add const to get_name() and
  get_supported_messages(). Part of
  [\#38](https://github.com/vooon/mavros/issues/38).
- plugins: Use [mavlink_msg]()\*\_pack_chan() functions Fix
  [\#43](https://github.com/vooon/mavros/issues/43).
- mavconn: Reuse tx buffer (resize by extents) Part of
  [\#38](https://github.com/vooon/mavros/issues/38).
- mavconn: Do not finalize messages if id pair match [mavlink]()\*\_pack
  also do finalize, so explicit finalization just recalculate crc and
  seq number (doubles work). Test later if we need check seq too.
- mavconn: Documentation and cleanup Make MAVConn classes noncopyable.
  Remove copy-paste copy and following async_write calls. Reserve some
  space in tx queues. Replace auto_ptr with unique_ptr.
- test: Fix header include
- mavconn: Fix possible array overrun in channel alocation. Problem
  found by clang.
- fix some roslint errors
- mavconn: move headers to include
- node: Implement plugin blacklist. New parameter:
  <span class="title-ref">~/plugin_blacklist</span> lists plugin aliases
  with glob syntax. Fix
  [\#36](https://github.com/vooon/mavros/issues/36).
- plugins: Change constants to constexpr (for gcc 4.6)
- mavconn: Add gencpp dependency (utils.h requiers generated header)
- Move duplicate Mavlink.msg copy to utils.h
- Remove tests that requires connection to FCU
- plugins: imu_pub: Fix PX4 imu/data linear_accelerarion field Should
  fix: [\#39](https://github.com/vooon/mavros/issues/39).
- plugins: imu_pub: Add magnitic covariance Trying to move constants
  with constexpr. Related:
  [\#13](https://github.com/vooon/mavros/issues/13).
- Remove testing info Need to remove tests that could not run on build
  farm.
- Contributors: Vladimir Ermakov

## 0.5.0 (2014-06-19)

- Remove mavlink submodule and move it to package dependency Bloom
  release tool don't support git submodules, so i've ceate a package as
  described in <http://wiki.ros.org/bloom/Tutorials/ReleaseThirdParty> .
  Fix [\#35](https://github.com/vooon/mavros/issues/35).
- plugins: param: add missing gcc 4.6 fix.
- plugins: fix const initializers for gcc 4.6
- plugins: imu_pub: fix const initializers for gcc 4.6 Fix for build
  failure devel-hydro-mavros
  [\#4](https://github.com/vooon/mavros/issues/4).
- Add support for GCC 4.6 (C++0x, ubuntu 12.04) I don't use complete
  c++11, so we could switch to c++0x if it supported.
- plugins: rc_io: Add override rcin service Fix:
  [\#22](https://github.com/vooon/mavros/issues/22).
- plugins: sys_status: fix timeouts Fix
  [\#26](https://github.com/vooon/mavros/issues/26).
- plugins: sys_status: add set stream rate service Some additional
  testing required. Fix
  [\#23](https://github.com/vooon/mavros/issues/23).
- Remove unused boost libarary: timer Build on jenkins for hydro failed
  on find boost_timer.
- 0.4.1
- Add changelog for releasing via bloom

## 0.4.1 (2014-06-11)

- node: Show serial link status in diag Now 'FCU connection' shows
  actual status of connection (HEARTBEATS).
- Fix [\#29](https://github.com/vooon/mavros/issues/29). Autostart
  mavlink via USB on PX4 Changes mavconn interface, adds new parameter.
- Fix installation rules. Fix
  [\#31](https://github.com/vooon/mavros/issues/31).
- Setup UDP transport for /mavlink messages
- Fix mavlink dialect selection Fix
  [\#28](https://github.com/vooon/mavros/issues/28).
- Add link to wiki.ros.org Part of
  [\#27](https://github.com/vooon/mavros/issues/27).

## 0.4.0 (2014-06-07)

- Release 0.4.0 And some docs for CommandPlugin.

- plugins: command: Command shortcuts Fix
  [\#12](https://github.com/vooon/mavros/issues/12).

- plugins: command: Add ACK waiting list Part of
  [\#12](https://github.com/vooon/mavros/issues/12).

- plugins: command: Initial naive realization. Partial
  [\#12](https://github.com/vooon/mavros/issues/12),
  [\#25](https://github.com/vooon/mavros/issues/25).

- mavconn: Fix build on Odroid with Ubuntu 13.10 Fix
  [\#24](https://github.com/vooon/mavros/issues/24).

- plugins: rc_io: initial add RC_IO plugin Topics:

  - ~/rc/in -- FCU RC inputs in raw microseconds

  \* ~/rc/out -- FCU Servo outputs Fix
  [\#17](https://github.com/vooon/mavros/issues/17). Partiall
  [\#22](https://github.com/vooon/mavros/issues/22).

- Fix installation wstool command. <span class="title-ref">wstool
  set</span>, not <span class="title-ref">wstool add</span>.

- Add installation notes to README Installing pymavlink is not required,
  but try if errors.

- Fix headers in README.md

- ros_udp: New node for UDP proxing Add some examples to README.md. Fix
  [\#21](https://github.com/vooon/mavros/issues/21).

- sys_status: Add state publication Fix
  [\#16](https://github.com/vooon/mavros/issues/16).

- sys_status: Sent HEARTBEAT if conn_heartbeat \> 0 Fix
  [\#20](https://github.com/vooon/mavros/issues/20).

- sys_status: add sensor diagnostic See
  [\#16](https://github.com/vooon/mavros/issues/16).

- sys_status: Add battery status monitoring Fix
  [\#19](https://github.com/vooon/mavros/issues/19), partial
  [\#16](https://github.com/vooon/mavros/issues/16).

- sys_status: HWSTATUS support Fix
  [\#18](https://github.com/vooon/mavros/issues/18), partial
  [\#20](https://github.com/vooon/mavros/issues/20).

- plugins: imu_pub: Add RAW_IMU, SCALED_IMU and SCALED_PRESSURE handlers
  Fix [\#13](https://github.com/vooon/mavros/issues/13). Refactor
  message processing. Combination of used messages: On APM: ATTITUDE +
  RAW_IMU + SCALED_PRESSURE On PX4: ATTITUDE + HIGHRES_IMU On other:
  ATTITUDE + (RAW_IMU[\|SCALED_IMU +
  SCALED_PRESSURE)\|](##SUBST##|SCALED_IMU + SCALED_PRESSURE)|)HIGHRES_IMU
  Published topics:

  - ~imu/data - ATTITUDE + accel data from \*\_IMU
  - ~imu/data_raw - HIGHRES_IMU or SCALED_IMU or RAW_IMU in that order
  - ~imu/mag - magnetometer (same source as data_raw)
  - ~imu/temperature - HIGHRES_IMU or SCALED_PRESSURE
  - ~imu/atm_pressure - same as temperature

- Update readme

- mavwp: Add --pull option for 'show' operation. Reread waypoints before
  show.

- MissionPlanner use format QGC WPL, Fix
  [\#15](https://github.com/vooon/mavros/issues/15) Code cleanup;

- Update mavlink version.

- Update mavlink version

- mavparam: fix [\#14](https://github.com/vooon/mavros/issues/14)
  support for QGC param files

- mavwp: Add mavwp to install

## 0.3.0 (2014-03-23)

- Release 0.3.0

- mavwp: Add MAV mission manipulation tool Uses WaypointPlugin ROS API
  for manipulations with FCU mission.

  - show -- show current mission table
  - pull -- update waypoint table
  - dump -- update and save to file
  - load -- loads mission from file
  - clear -- delete all waypoints
  - setcur -- change current waypoint

  \- goto -- execute guided goto command (only APM) Currently supports
  QGroundControl format only.

- plugins: wp: Add GOTO, update documentation

- plugins: wp: Auto pull

- plugins: wp: SetCurrent & Clear now works

- plugins: wp: Push service works

- plugins: wp: push almost done

- plugins: wp: Pull done

- plugins: param: remove unused ptr

- plugins: wp: mission pull almost done

- plugins: wp: Add convertors & handlers

- plugins: Waypoint plugin initial

- Use C++11 feuture - auto type

- plugins: refactor context & link to single UAS class UAS same
  functions as in QGC.

- plugins: Add msgs and srvs for Waypoint plugin

- Update mavlink library

- Update mavlink version

- mavparam: Fix for DroidPlanner param files & cleanup DroidPlanner adds
  some spaces, don't forget to strip it out. Cleanup unused code from
  Parameter class.

## 0.2.0 (2014-01-29)

- mavparam: Add MAV parameter manipulation tool Uses ParamPlugin ROS API
  for manipulating with fcu params.

  - load -- load parameter from file
  - dump -- dump parameter to file
  - get -- get parameter

  \- set -- set parameter Currently supports MissionPlanner format only.
  But DroidPlanner uses same format.

- Update README and documentation

- plugins: param: implement ~param/push service Also implement sync for
  rosparam:

  - ~param/pull service pulls data to rosparam
  - ~param/push service send data from rosparam
  - ~param/set service update rosparam if success

- plugins: param: implement ~param/set service

- plugins: param: implement ~param/get service

- plugins: param: Implement automatic param list requesting

- plugins: use recursive_mutex everywhere

- plugins: param now automaticly requests data after connect

- plugins: Add common io_service for plugins, implement connection
  timeout Some plugin require some delayed processes. Now we can use
  boost::asio::\*timer. New parameter:

  - ~/conn_timeout connection timeout in seconds

- plugins: add param services

- mavconn: set thread names WARNING: pthread systems only (BSD/Linux)

- plugins: implement parameters fetch service

- plugins: fix string copying from mavlink msg

- plugins: Setup target in mav_context New params:

  - ~target_system_id - FCU System ID
  - ~target_component_id - FCU Component ID

- plugins: IMU Pub: add stdev parameters, change topic names. Add
  parameters:

  - ~imu/linear_acceleration_stdev - for linear acceleration covariance
  - ~imu/angular_velocity_stdev - for angular covariance

  \- ~imu/orientation_stdev - for orientation covariance Change topic
  names (as in other IMU drivers):

  - ~imu -\> ~/imu/data
  - ~raw/imu -\> ~/imu/data_raw

- plugins: Params initial dirty plugin

- Fix mavlink dialect choice.

- plugins: Add context storage for automatic quirk handling ArduPlilot
  requires at least 2 quirks:

  - STATUSTEXT severity levels
  - parameter values is float

- Implement MAVLink dialect selection ArduPilotMega is default choice.

- doc: add configuration for rosdoc_lite

## 0.1.0 (2014-01-05)

- Version 0.1.0 Milestone 1: all features from mavlink_ros package.xml
  was updated.

- Fix typo and add copyright string NOTE: Please check typos before
  coping and pasting :)

- plugins: gps: Add GPS_RAW_INT handler GPS_STATUS not supported by
  APM:Plane. ROS dosen't have standard message for satellites
  information.

- mavconn: small debug changes Limit no GCS message to 10 sec.

- node: Terminate node on serial port errors

- plugins: Add GPS plugin SYSTEM_TIME to TimeReference support. TODO GPS
  fix.

- Fix build and update MAVLink library

- plugins: sys_status: Add SYSTEMTEXT handler Two modes:

  - standard MAV_SEVERITY values

  \- APM:Plane (default) TODO: add mavlink dialect selection option

- plugins: add some header doxygen tags Add license to Dummy.cpp (plugin
  template).

- plugins: sys_status: Add MEMINFO handler MEMINFO from
  ardupilotmega.xml message definition. Optional.

- update README

- update TODO

- plugins: Add imu_pub plugin. Publish ATTITUDE and HIGHRES_IMU data.
  HIGHRES\_\_IMU not tested: Ardupilot sends ATTITUDE only :(

- node: publish Mavlink.msg only if listners \> 0

- plugins: Add sys_status plugin. Initial.

- plugins: implement loading & rx routing

- plugins: initial

- node: Add diagnostics for mavlink interfaces

- mavconn: add information log wich serial device we use.

- mavconn: fix overloaded MAVConn\*::send_message(msg)

- mavros: Add mavros_node (currently serial-ros-udp bridge) Message
  paths: Serial -+-\> ROS /mavlink/from +-\> UDP gcs_host:port ROS
  /mavlink/to -+-\> Serial UDP bind_host:port -+

- Add README and TODO files.

- mavconn: fix MAVConnUDP, add mavudpproxy test mavudpproxy --
  connection proxy for QGroundControl, also used as test for MAVConnUDP
  and MAVConnSerial.

- mavconn: add UDP support class

- mavconn: fix: should use virtual destructor in interface class

- mavconn: add getters/setters for sys_id, comp_id; send_message return.

- mavconn: simple test. tested with APM:Plane: works.

- mavconn: fix linking

- mavconn: serial interface

- Add mavconn library prototype mavconn - handles MAVLink connections
  via Serial, UDP and TCP.

- Add MAVLink library + build script

- Initial Import Mavlink.msg from mavlink_ros package (
  <https://github.com/mavlink/mavlink_ros> ).

- Contributors: Vladimir Ermakov
