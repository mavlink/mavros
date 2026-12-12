^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package libmavconn
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.18.0 (2026-12-12)
-------------------
* Merge pull request `#2420 <https://github.com/mavlink/mavros/issues/2420>`_ from mavlink/mavconn-txq-drop-oldest
  libmavconn: drop the oldest message when the send queue is full
* libmavconn: drop the oldest message when the send queue is full
  A full send queue used to throw std::length_error, so the message just
  sent was the one lost and up to MAX_TXQ_SIZE stale ones were kept. On a
  link that does not keep up (a slow or stalled serial port, a TCP server
  that does not read) the other side got old setpoints and lost new ones.
  Now the oldest message waiting makes room for the new one, and nothing
  is thrown. The message being written is moved out of the queue first
  (for UDP: the messages of the datagram being sent), so that the queue
  holds only what waits and its head can go at any time.
  Drops are counted in IOStat::tx_dropped_msgs and logged once per
  MAX_TXQ_SIZE of them, not for each message.
  A client of the TCP server that does not read is still disconnected.
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
* Merge pull request `#2416 <https://github.com/mavlink/mavros/issues/2416>`_ from mavlink/docs-consistency
  docs: stale links and connection URL examples
* docs: fix stale links, libmavconn README after the peers change
  - Links to files on GitHub pointed at the master (ROS 1) branch; one of
  them, test_compose.launch.py, does not exist there.
  - Dead or moved sites: ardupilot.com, dev.ardupilot.com, pixhawk.org SITL
  page, Eigen, cog.
  - Package website links: ROS wiki to the current documentation.
  - libmavconn README: the shared io example used asio::io_service, which
  the API no longer takes; wss-l lists verify=; pointer to the options.
  - Installation: the same distro in the example as in the links.
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
* Merge pull request `#2413 <https://github.com/mavlink/mavros/issues/2413>`_ from mavlink/mavconn-peers
  libmavconn, router: peers, TCP reconnect, WebSocket and TLS links
* libmavconn: send without the queue when nothing is waiting
  Sending a message used to mean a queue node, a handler posted to the
  io thread, an asynchronous send and its completion handler, with the
  link mutex taken three times. On the router io thread that was about
  0.8 us of user time per message and target, more than parsing and
  routing together.
  UDP, TCP and plain WebSocket links now write to the socket right in
  the caller's thread, with one system call, when nothing is queued. The
  queue is left for a full socket buffer, UDP batching and TLS. UDP
  receive waits for the socket to become readable and then takes up to
  32 datagrams, instead of a trip through the reactor for each.
  New mavros-router-forward-benchmark: UDP in, route, UDP out, with the
  CPU time of the io thread per message.
  before    after
  io thread user time, 1 GCS   2.1 us    1.0 us
  io thread user time, 4 GCS   4.4 us    1.3 us
  forwarded messages/s, 1 GCS  330k      560k
  UDP link, messages/s         600k      1.74M
  TCP link, messages/s         978k      1.47M
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
* libmavconn: WebSocket interop tests on older websockets libraries
  Skipped with websockets 9 (Ubuntu 22.04), which does not work with
  Python 3.10 itself. The test server closes its client before it shuts
  down: websockets 10 on Python 3.12 hangs otherwise.
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
* libmavconn: IPv6, TCP keepalive, bounded queues for peers that do not read
  From the review of the branch:
  - IPv6: [addr]:port in URLs, UDP and TCP sockets of the family of the
  bind address, TCP client connects to whatever the name resolves to.
  The query may follow the port without a path.
  - A client of a TCP/WebSocket server that does not read is disconnected
  when its queue is full. It used to throw out of the loop over the
  clients, so the ones after it missed the message.
  - At most 16 control frames wait to be sent; a flood of pings from a
  peer that does not read the pongs ends the connection.
  - TCP sockets get no-delay and keepalive (dead peer noticed in ~30 s),
  the listener allows TCP Fast Open. The reconnect delay starts over
  only after a connection that lasted 10 s.
  - UDP does not learn its own address as a peer.
  - TLS: server_name= for the name to verify, certificate subject, key
  type and SHA-256 fingerprint are logged for our and the peer's
  certificate, a key with a pass phrase fails instead of prompting.
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
* libmavconn: client certificates are required only with verify=peer
  ca= on a wss-l server used to turn on mutual TLS by itself. Whether
  clients have to authenticate is a choice of its own now: verify=peer
  on the server asks for a certificate signed by ca=, and without it
  nobody is asked.
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
* libmavconn: optional batching of messages in UDP datagrams
  With ?batch=on a UDP link sends the messages that are waiting in its
  queue for the same peer in one datagram, up to 1232 bytes (the IPv6
  minimum MTU less headers). Nothing is delayed to fill a datagram.
  Off by default: the receiver has to parse a datagram as a stream.
  Also a test for mutual TLS (ca= on a wss-l server).
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
* libmavconn: WebSocket interop tests against the Python websockets library
  Our RFC 6455 implementation is checked against an independent one, in
  both directions and over TLS: handshake and subprotocol selection,
  masking, messages batched in one frame or cut over several, fragmented
  messages, ping/pong, the close handshake, declined compression, text
  frames, several clients, reconnect.
  The ctypes shim can open any link from a URL for that.
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
* libmavconn: peer limits from the URL, inline vector moved from mavros
  The limits on learned UDP remotes (16) and TCP server clients (64) were
  compile-time constants. They are defaults now, and ?max_peers=N in the
  URL changes them.
  InlineVector moves from mavros to libmavconn, which uses it for the
  destinations of a message, so that sending to a few peers does not
  allocate. mavros/inline_vector.hpp keeps the old name working.
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
* docs: peers, WebSocket and TLS connection URLs, client reconnect
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
* libmavconn: peers, TCP reconnect, WebSocket and TLS links
  A link now has peers: the remote parties it talks to. Messages are
  received with the peer they came from, can be sent to one peer, and the
  link reports peers as they come and go.
  UDP:
  - Every remote address is a peer with its own parser state. The remote
  from the URL is a fixed peer.
  - A sender becomes a peer only after a datagram with a valid (and, with
  signing, correctly signed) frame, and is added next to the known ones.
  Before, any datagram replaced the send destination of the link.
  - Learned peers are capped at 16 and can be dropped by the user.
  - A send error for one datagram no longer closes the link.
  - The receive buffer holds a whole datagram.
  TCP:
  - The client connects in background and reconnects with a growing delay,
  instead of failing in the constructor and staying dead after a drop.
  - Every client accepted by the server is a peer.
  - An accept error no longer shuts the server down, and closing it cannot
  throw from the acceptor any more.
  WebSocket (ws://, ws-l://) and TLS (wss://, wss-l://) run on top of the
  TCP links: MAVLink bytes in binary frames, RFC 6455 without extensions.
  TLS needs OpenSSL at build time; certificate and key files are given in
  the URL query (cert=, key=, ca=, verify=).
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
* Contributors: Vladimir Ermakov

2.17.0 (2026-11-11)
-------------------
* Merge pull request `#2357 <https://github.com/mavlink/mavros/issues/2357>`_ from zekesarosi/feat/rt-sched-fifo-upstream
  mavros: optional SCHED_FIFO for router io and executor threads
* Merge branch 'ros2' into feat/rt-sched-fifo-upstream
* Merge pull request `#2348 <https://github.com/mavlink/mavros/issues/2348>`_ from zekesarosi/fix/mavconn-lifecycle
  libmavconn: harden UDP/TCP/serial lifecycle
* mavros: optional SCHED_FIFO for router io and executor threads
  Add mavconn::utils::set_this_thread_sched_fifo(), which returns the error
  code from pthread_setschedparam(). The new rt_sched_fifo_priority
  parameter (mavros_node, mavros_router, UAS) defaults to 0, which leaves
  scheduling untouched and logs nothing.
  When set, it applies to the router io thread (now named mudp-io), the
  mavros_node executor and the UAS executor; executor worker threads are
  spawned by the spinning thread and inherit its policy.
  The router reads the parameter in its constructor, before it starts the io
  thread, so it is read-only; mavros_node forwards its value through
  NodeOptions parameter overrides instead of set_parameters().
* libmavconn: harden UDP/TCP/serial lifecycle
  - capture shared_from_this() in the initial asio::post so the first
  read/accept cannot run on a destroyed object
  - UDP: keep receiving on transient errors (ECONNREFUSED, ENETUNREACH,
  EHOSTUNREACH, EAGAIN) instead of closing the link
  - UDP: drop a datagram that fails to send with a transient error instead
  of retrying it forever and wedging tx_q
  - tests: close connections explicitly and lock the test fixture mutex
* Contributors: Vladimir Ermakov, Zeke Sarosi

2.16.0 (2026-09-27)
-------------------
* Merge pull request `#2290 <https://github.com/mavlink/mavros/issues/2290>`_ from mavlink/fix-io-context
  libmavconn: fix IoContextRunner self-close lifetime and restart (fix `#2275 <https://github.com/mavlink/mavros/issues/2275>`_)
* libmavconn: fix IoContextRunner self-close lifetime and restart (fix `#2275 <https://github.com/mavlink/mavros/issues/2275>`_)
  On a shutdown initiated from the owned I/O thread (self-close), join_owned()
  detaches the worker thread. The runner then called restart() while run() was
  still active on that thread (undefined behaviour) and, after the worker
  detached, could be destroyed while the thread still wrote is_running\_.
  Move the io_context, work guard, and is_running flag into a heap-shared State
  that the worker thread also holds. The worker restarts the io_context only
  after run() returns, and the State (and thus the io_context) survives even if
  the owning connection is destroyed before the detached thread completes.
* Merge pull request `#2289 <https://github.com/mavlink/mavros/issues/2289>`_ from mavlink/check-cbg
  plugins: fix cmd/command service deadlocks and const shared_ptr deprecation warnings
* libmavconn: consume nodiscard result in baudrate test
  The serial baudrate regression test calls open_url_no_connect() expecting it
  to throw DeviceError; the [[nodiscard]] return was left unconsumed, producing
  -Wunused-result warnings. Capture it in a [[maybe_unused]] variable.
* Merge pull request `#2287 <https://github.com/mavlink/mavros/issues/2287>`_ from christophebedard/christophebedard/fix-libmavconn-missing-ament-cmake-google-benchmark-dep
* Add missing test_depend on ament_cmake_google_benchmark to libmavconn
  It's used in tests since `#2256 <https://github.com/mavlink/mavros/issues/2256>`_, but it wasn't declared as a (test)
  dependency, resulting in build failures on the ROS 2 buildfarm:
  https://build.ros2.org/view/Hbin_uJ64/job/Hbin_uJ64__libmavconn__ubuntu_jammy_amd64__binary/160/console
  ```
  23:58:37 CMake Error at CMakeLists.txt:117 (find_package):
  23:58:37   By not providing "Findament_cmake_google_benchmark.cmake" in
  23:58:37   CMAKE_MODULE_PATH this project has asked CMake to find a package
  23:58:37   configuration file provided by "ament_cmake_google_benchmark", but CMake
  23:58:37   did not find one.
  23:58:37
  23:58:37   Could not find a package configuration file provided by
  23:58:37   "ament_cmake_google_benchmark" with any of the following names:
  23:58:37
  23:58:37     ament_cmake_google_benchmarkConfig.cmake
  23:58:37     ament_cmake_google_benchmark-config.cmake
  ```
* Contributors: Christophe Bedard, Vladimir Ermakov

2.15.1 (2026-08-22)
-------------------
* libmavconn: fix serial baudrate parsing above uint16
  url_parse_host hardcoded a uint16 port limit and error label, which
  rejected serial baudrates above 65535 (e.g. 921600) with a misleading
  'invalid port value' error. Make the value range and field name
  configurable and allow baudrate to use the full int range.
  Adds a regression test covering a high valid baudrate and invalid
  zero/non-numeric baudrates.
  Fix `#2265 <https://github.com/mavlink/mavros/issues/2265>`_
* Merge pull request `#2260 <https://github.com/mavlink/mavros/issues/2260>`_ from mavlink/fix-deprecations
  Fix deprecations
* libmavconn: fix deprecated literal operator whitespace
* libmavconn: avoid -Wformat-security in format() with no args
* Contributors: Vladimir Ermakov

2.15.0 (2026-08-08)
-------------------
* Merge pull request `#2259 <https://github.com/mavlink/mavros/issues/2259>`_ from mavlink/docs-refresh
  docs: refresh, refactor extractor
* docs: refresh subpackage READMEs
  - mavros: point the API docs link at readthedocs/plugin reference instead of
  the dead wiki.ros.org page; fix ROS1 roslaunch examples to ros2 launch; note
  that up-to-date install instructions live in the readthedocs guide.
  - mavros_extras: link to the full plugin reference.
  - libmavconn: link to the docs and API reference.
  - mavros_msgs: add the missing README (message/service overview + API links).
  - test_mavros: mark the ROS1-era SITL hand-tests as historical.
* Merge pull request `#2256 <https://github.com/mavlink/mavros/issues/2256>`_ from mavlink/try-optimize-router
  Optimize MAVROS router and MAVConn send path
* libmavconn: speed up utils::format with a stack-buffer fast path
  The old format() called snprintf twice (once to measure, once to fill) and
  wrote through &ret.front()/capacity(), which is UB for empty output. Format
  into a small stack buffer first (single snprintf), re-formatting into a heap
  string only when the output exceeds it. Handles encoding errors and the
  empty-output case.
* libmavconn: skip send post when chain active, use composed async_write
  Only the producer that turns the tx queue from idle to active posts a send
  handler; an in-progress chain drains everything enqueued meanwhile. This
  removes the per-message asio::post handler allocation and shared_from_this
  churn on the send path in steady state.
  Use composed asio::async_write for TCP/serial so partial writes are
  handled internally, deleting the manual MsgBuffer::pos tracking and resend
  loop (and the fragile capture of a reference into the tx queue).
* libmavconn: fix serial close deadlock, add serial pair benchmark
  MAVConnSerial::close() held mutex while joining the io thread, while the
  io thread (do_read error handler) blocked on that same mutex -> deadlock.
  Release the mutex before shutdown_owned(), matching UDP/TCP.
  Add a serial throughput benchmark case over a socat PTY,link=... pair
  (stable device paths for both ends), now that the close hang is fixed.
  UDP/TCP/serial pair throughput all benchmark cleanly.
* libmavconn: add tcp pair benchmark, make benchmark standalone
  Add a TCP client/server pair throughput case next to the UDP one, and
  rename the UDP case MavconnUdpBenchmark for naming consistency. The
  benchmark is kept as a standalone executable (not a CI test) because the
  MAVConn async close/shutdown race intermittently hangs the TCP case under
  the test harness; run it manually to check mavconn hot-path regressions.
  A serial (tty) case was attempted over a socat pty pair but dropped: it
  works in isolation yet reproduces the same intermittent close() hang, and
  the pty master has no clean device path for a second MAVConnSerial.
* libmavconn: add end-to-end transport pair benchmark
  A sender/receiver MAVConn UDP pair over loopback measuring sustained
  message throughput through the full send (enqueue + async send) and
  receive (async recv + parse_buffer + callback) paths, to catch mavconn
  hot-path regressions.
* libmavconn: revert pool allocator experiment (benchmark showed it slower)
  benchmark (deque<MsgBuffer> push/pop, ros2-lyrical, 16-core):
  PushPopPlain        ~71 ns/op
  PushPopPool         ~175 ns/op   (~2.5x slower)
  PushPopPlainInline   ~73 ns/op
  PushPopPoolInline   ~185 ns/op   (still ~2.5x slower even when the queue
  fits entirely in the inline chunk)
  The overhead is intrinsic per-op (chunk_of, free_list\_ vector ops, in_use
  counters, shrink_if_idle on every release); glibc's tcache malloc/free is
  faster than the hand-rolled pool even for same-size blocks. Restore plain
  std::deque<MsgBuffer>.
* libmavconn: experiment: pool the tx queue MsgBuffer nodes
  Back std::deque<MsgBuffer> with a chunked pool allocator: the first 32
  blocks come from one contiguous inline array (zero alloc), further blocks
  from heap chunks freed when the queue drains back to inline-only. Kept for
  the record only -- see the next commit for why it was rejected.
* build: bump cmake_minimum_required to 3.10
  CMake (4.0+, as shipped on Lyrical/Rolling) emits a deprecation
  warning for cmake_minimum_required < 3.10:
  CMake Deprecation Warning at CMakeLists.txt:1 (cmake_minimum_required):
  Compatibility with CMake < 3.10 will be removed from a future version
  of CMake.
  Raise the floor to 3.10 for all packages that were below it:
  - libmavconn, mavros, mavros_msgs, mavros_extras: 3.5 -> 3.10
  - test_mavros: 2.8.3 -> 3.10
  - mavros_examples: 3.8 -> 3.10
  3.10 is the lowest version that silences the warning while remaining
  compatible with all supported ROS 2 distros (Humble ships CMake 3.22).
* Merge pull request `#2242 <https://github.com/mavlink/mavros/issues/2242>`_ from mavlink/followup-terrain-protocol
  extras: polish terrain protocol integration (PR `#2137 <https://github.com/mavlink/mavros/issues/2137>`_ followup)
* common: reformat py by ruff
* Merge pull request `#2105 <https://github.com/mavlink/mavros/issues/2105>`_ from mavlink/refactor-router
  Refactor router
* libmavconn: skip pymavlink e2e as collected-skip, not import-skip
  pytest.importorskip() at module import collects 0 tests, and pytest exits
  with code 5 ('no tests collected') in that case. ament's run_test.py treats a
  non-zero pytest exit as failure, so on CI runners where pymavlink is not
  installed the e2e test was reported as Failed even though nothing ran.
  Use a module-level pytestmark skipif guarded by importlib.util.find_spec so
  the tests are still collected and then skipped (pytest exits 0). Verified:
  with pymavlink present 6/6 pass; with it blocked, 6 collected + skipped,
  exit 0.
* libmavconn: harden pymavlink e2e against UDP startup race
  The e2e test sends a UDP datagram to the link immediately after creating it.
  The link posts its async receive on a worker io thread, so on a loaded or
  slow CI runner the first datagram can arrive before the receive is posted and
  be silently lost, failing the test intermittently (observed in industrial_ci).
  Add a short settle delay in the link fixture so the io thread is up before
  any test traffic. Verified locally: 6/6 pass, full libmavconn suite green.
* ci: gate pymavlink e2e dep on TEST_ENABLE_E2E for rosdep
  The libmavconn e2e test needs pymavlink, which is pip-only. Gate the
  python3-pymavlink-pip test_depend on TEST_ENABLE_E2E=1 so regular
  source-based rosdep installs do not pull a global pip package; only CI
  enables it (TEST_ENABLE_E2E=1 set in both workflows).
  On PEP 668 distros (jazzy/kilted, Python >= 3.11) rosdep's pip installer is
  blocked from installing globally, which previously failed the industrial_ci
  (jazzy) and coverage libmavconn jobs during Install Dependencies. Set
  PIP_BREAK_SYSTEM_PACKAGES=1 alongside so rosdep may install it there.
  The e2e test self-skips via pytest.importorskip where pymavlink is absent.
* libmavconn: add pymavlink-referenced byte-stream e2e test
  Add an end-to-end test that drives a real MAVConnUDP link through a small
  ctypes shim and checks libmavconn's wire encoding/decoding against pymavlink
  as the reference implementation:
  - TX: libmavconn HEARTBEAT is byte-for-byte identical to pymavlink's frame.
  - RX: pymavlink HEARTBEAT and SYS_STATUS (extension fields) decode to exact
  ids/seq/payload.
  - Signing: signed TX verified by pymavlink, signed RX accepted with
  Framing::ok, and a wrong key yields Framing::bad_signature.
  The pytest is guarded by pytest.importorskip("pymavlink") so it skips
  cleanly where the pip package is absent (CI/buildfarm). Add a setup.cfg so
  the new Python file uses the same flake8 style as mavros. Plan documented in
  docs/mavlink-e2e-tests-plan.md.
* libmavconn: updated deprecated asio API (missed few spots in the patch)
* libmavconn: refactored deprecated asio API
* style - apply ament_uncrustify from kilted
* libmavconn: add MAVLink v2 signing support
* docs: update docs
* conn: improve url error handling
* conn: next c++20 modernization pass 3
* conn: next c++20 modernization pass
* conn: fix thread etrmination
* conn: c++20 modernization pass 1
* conn: use common io context runner helper
* conn: resurce usage - use non-recursive mutexes
* conn: reduce lock time in tcp
* conn: reduce lock time
* conn: reduce lock time
* conn: trigger connected out of lock
* conn: reduce locking in tcp
* conn: add test for io-thread
* conn: fix build
* conn: allow to use external io service
* conn: fix almost impossible division by zero
* docs: correct some more typos and spelling erorors
* docs: fix some spelling errors
* Contributors: Tomas Baca, Vladimir Ermakov

2.14.0 (2025-12-23)
-------------------

2.13.0 (2025-12-12)
-------------------

2.12.0 (2025-09-14)
-------------------

2.11.0 (2025-09-10)
-------------------
* cmake: disable uncrustify for humble
* cmake: update for kilted+, possibly break humble
* regenerate all and uncrustify
* Contributors: Vladimir Ermakov

2.10.1 (2025-06-06)
-------------------

2.10.0 (2025-05-05)
-------------------
* Merge branch 'master' into ros2
  * master:
  1.20.1
  update changelog
  1.20.0
  update changelog
  update mavlink dep branch
  Add missing std_srvs dependency
  add param to odom plugin
  add frame_id parameter
  Fix compile error when compiling with gcc 13
* 1.20.1
* update changelog
* 1.20.0
* update changelog
* Contributors: Vladimir Ermakov

2.9.0 (2024-10-10)
------------------

2.8.0 (2024-06-07)
------------------
* Merge branch 'master' into ros2
  * master:
  1.19.0
  update changelog
  gps_global_origin: remove LLA to ECEF conversion
* 1.19.0
* update changelog
* Contributors: Vladimir Ermakov

1.20.1 (2025-05-05)
-------------------

1.20.0 (2024-10-10)
-------------------

1.19.0 (2024-06-06)
-------------------

2.7.0 (2024-03-03)
------------------
* Merge branch 'master' into ros2
  * master:
  1.18.0
  update changelog
  sys_status.cpp: improve timeout code
  sys_status.cpp: Add a SYS_STATUS message publisher
  [camera plugin] Fix image_index and capture_result not properly filled
  Fix missing semi-colon
  GPS_STATUS Plugin: Fill in available messages for ROS1 legacy
* 1.18.0
* update changelog
* Contributors: Vladimir Ermakov

1.18.0 (2024-03-03)
-------------------

2.6.0 (2023-09-09)
------------------
* fix ament_cpplint
* Merge branch 'master' into ros2
  * master:
  1.17.0
  update changelog
  cog: regenerate all
  Bugfix/update map origin with home position (`#1892 <https://github.com/mavlink/mavros/issues/1892>`_)
  mavros: Remove extra ';'
  mavros_extras: Fix some init order warnings
  Suppress warnings from included headers
  1.16.0
  update changelog
  made it such that the gp_origin topic published latched.
  use hpp instead of deprecated .h pluginlib headers
* 1.17.0
* update changelog
* Merge pull request `#1865 <https://github.com/mavlink/mavros/issues/1865>`_ from scoutdi/warnings
  Fix / suppress some build warnings
* Suppress warnings from included headers
* 1.16.0
* update changelog
* Contributors: Morten Fyhn Amundsen, Vladimir Ermakov

2.5.0 (2023-05-05)
------------------

2.4.0 (2022-12-30)
------------------
* Merge branch 'master' into ros2
  * master:
  1.15.0
  update changelog
  ci: update actions
  Implement debug float array handler
  mavros_extras: Fix a sequence point warning
  mavros_extras: Fix a comparison that shouldn't be bitwise
  mavros: Fix some warnings
  mavros_extras: Fix buggy check for lat/lon ignored
  libmavconn: fix MAVLink v1.0 output selection
* 1.15.0
* update changelog
* Merge pull request `#1794 <https://github.com/mavlink/mavros/issues/1794>`_ from rossizero/master
  libmavconn: fix MAVLink v1.0 output selection
* libmavconn: fix MAVLink v1.0 output selection
  Fix `#1787 <https://github.com/mavlink/mavros/issues/1787>`_
* Contributors: Vladimir Ermakov, rosrunne

2.3.0 (2022-09-24)
------------------
* mavros: remove custom find script, re-generate
* Merge branch 'master' into ros2
  * master:
  1.14.0
  update changelog
  scripts: waypoint and param files are text, not binary
  libmavconn: fix MAVLink v1.0 output selection
  plugins: add guided_target to accept offboard position targets
  add cmake module path for geographiclib on debian based systems
  use already installed FindGeographicLib.cmake
* 1.14.0
* update changelog
* libmavconn: fix MAVLink v1.0 output selection
  Fix `#1787 <https://github.com/mavlink/mavros/issues/1787>`_
* Merge pull request `#1775 <https://github.com/mavlink/mavros/issues/1775>`_ from acxz/find-geographiclib
  use already installed FindGeographicLib.cmake
* use already installed FindGeographicLib.cmake
* Contributors: Vladimir Ermakov, acxz

2.2.0 (2022-06-27)
------------------
* Merge pull request `#1720 <https://github.com/mavlink/mavros/issues/1720>`_ from SylvainPastor/fix/libmavconn/udp/deadlocks
  libmavconn: fix UDP deadlocks
* libmavconn: fix UDP deadlock
  Same problems as for the TCP:
  - `#1682 <https://github.com/mavlink/mavros/issues/1682>`_: fix std::system_error when tcp interface loses connection
  - `#1679 <https://github.com/mavlink/mavros/issues/1679>`_: fix deadlock when call close()
* Contributors: Sylvain Pastor, Vladimir Ermakov

2.1.1 (2022-03-02)
------------------

2.1.0 (2022-02-02)
------------------
* lib: fix reorder
* Merge branch 'master' into ros2
  * master:
  1.13.0
  update changelog
  py-lib: fix compatibility with py3 for Noetic
  re-generate all coglets
  test: add checks for ROTATION_CUSTOM
  lib: Fix rotation search for CUSTOM
  Removed CamelCase for class members.  Publish to "report"
  More explicitly state "TerrainReport" to allow for future extension of the plugin to support other terrain messages
  Fixed callback name to match `handle\_{MESSAGE_NAME.lower()}` convention
  Add extra MAV_FRAMES to waypoint message as defined in https://mavlink.io/en/messages/common.html
  Fixed topic names to match more closely what other plugins use.  Fixed a typo.
  Add plugin for reporting terrain height estimate from FCU
  1.12.2
  update changelog
  Set time/publish_sim_time to false by default
  plugin: setpoint_raw: move getParam to initializer
  extras: trajectory: backport `#1667 <https://github.com/mavlink/mavros/issues/1667>`_
* 1.13.0
* update changelog
* Merge pull request `#1682 <https://github.com/mavlink/mavros/issues/1682>`_ from SylvainPastor/fix/libmavconn/tcp/resource_deadlock
  fix std::system_error when tcp interface loses connection
* fix code style divergences
* fix std::system_error when tcp interface loses connection
  When the tcp connection is lost (remote TCP server stopped), an 'End of file' error is caught
  by the io_thread in the do_recv() that calls the close() function.
  In the close() function, we stop the io_service and wait for the end of the io_thread which
  causes an std::system_error exception (cause: Resource deadlock avoided).
  Error:   mavconn: tcp0: receive: End of file at line 250 in libmavconn/src/tcp.cpp
  terminate called after throwing an instance of 'std::system_error'
  what():  Resource deadlock avoided
  Aborted (core dumped)
  fix:
  - close() function: stop io_service if current thread id != io_thread id
  - ~MAVConnTCPClient(): stop io_service and io_thread if thread is running
* Merge pull request `#1679 <https://github.com/mavlink/mavros/issues/1679>`_ from SylvainPastor/libmavconn/fix-tcp-deadlock-when-close
  libmavconn: fix deadlock when call close()
* fix deadlock when call close()
  When calling the close() function (by a different thread), a lock (mutex) is taken at
  the start of this function which closes the socket and waits the end of io_service thread.
  Closing the socket causes the 'Operation aborted' error in do_recv() function called by
  io_service thread which in turn calls the close() function: sthis->close().
  This causes a 'deadlock'.
  fix: Reduce the scope of the lock in the close() function so that it is released before
  waiting for the thread to end.
* 1.12.2
* update changelog
* lib: fix linter errors
* Merge branch 'master' into ros2
  * master:
  1.12.1
  update changelog
  mavconn: fix connection issue introduced by `#1658 <https://github.com/mavlink/mavros/issues/1658>`_
  mavros_extras: Fix some warnings
  mavros: Fix some warnings
* 1.12.1
* update changelog
* mavconn: fix connection issue introduced by `#1658 <https://github.com/mavlink/mavros/issues/1658>`_
* Contributors: Sylvain Pastor, Vladimir Ermakov

2.0.5 (2021-11-28)
------------------
* extras: fix some linter errors.
  Do you know how to make me mad? Just let ament_uncrustify and
  ament_cpplint require opposite requirements!
* lib: fix linter errors
* fix some build warnings; drop old copter vis
* lib: fix merge artifact
* Merge branch 'master' into ros2
  * master:
  1.12.0
  update changelog
  Fix multiple bugs
  lib: fix mission frame debug print
  extras: distance_sensor: revert back to zero quaternion
* 1.12.0
* update changelog
* Merge pull request `#1658 <https://github.com/mavlink/mavros/issues/1658>`_ from asherikov/as_bugfixes
  Fix multiple bugs
* Fix multiple bugs
  - fix bad_weak_ptr on connect and disconnect
  - introduce new API to avoid thread race when assigning callbacks
  - fix uninitialized variable in TCP client constructor which would
  randomly block TCP server
  This is an API breaking change: if client code creates connections using
  make_shared<>() instead of open_url(), it is now necessary to call new
  connect() method explicitly.
* cmake: require C++20 to build all modules
* lib: ignore MAVPACKED-related warnings from mavlink
* Merge branch 'master' into ros2
  * master:
  1.11.1
  update changelog
  lib: fix build
* 1.11.1
* update changelog
* Merge branch 'master' into ros2
  * master:
  1.11.0
  update changelog
  lib: fix ftf warnings
  msgs: use pragmas to ignore unaligned pointer warnings
  extras: landing_target: fix misprint
  msgs: fix convert const
  plugin: setpoint_raw: fix misprint
  msgs: try to hide 'unaligned pointer' warning
  plugin: sys: fix compillation error
  plugin: initialize quaternions with identity
  plugin: sys: Use wall timers for connection management
  Use meters for relative altitude
  distance_sensor: Initialize sensor orientation quaternion to zero
  Address review comments
  Add camera plugin for interfacing with mavlink camera protocol
* 1.11.0
* update changelog
* Contributors: Alexander Sherikov, Vladimir Ermakov

2.0.4 (2021-11-04)
------------------
* Merge branch 'master' into ros2
  * master:
  1.10.0
  prepare release
* 1.10.0
* prepare release
* mavconn: update to use std::error_code
* Merge branch 'master' into ros2
  * master: (25 commits)
  Remove reference
  Catch std::length_error in send_message
  Show ENOTCONN error instead of crash
  Tunnel: Check for invalid payload length
  Tunnel.msg: Generate enum with cog
  mavros_extras: Create tunnel plugin
  mavros_msgs: Add Tunnel message
  MountControl.msg: fix copy-paste
  sys_time.cpp: typo
  sys_time: publish /clock for simulation times
  1.9.0
  update changelog
  Spelling corrections
  Changed OverrideRCIn to 18 channels
  This adds functionality to erase all logs on the SD card via mavlink
  publish BATTERY2 message as /mavros/battery2 topic
  Mavlink v2.0 specs for RC_CHANNELS_OVERRIDE accepts upto 18 channels. The plugin publishes channels 9 to 18 if the FCU protocol version is 2.0
  Added NAV_CONTROLLER_OUTPUT Plugin
  Added GPS_INPUT plugin
  Update esc_status plugin with datatype change on MAVLink.
  ...
* Merge pull request `#1626 <https://github.com/mavlink/mavros/issues/1626>`_ from valbok/crash_on_shutdown
  Show ENOTCONN error instead of crash on socket's shutdown
* Show ENOTCONN error instead of crash
  When a client suddenly drops the connection,
  socket.shutdown() will throw an exception:
  boost::exception_detail::clone_impl<boost::exception_detail::error_info_injector<boost::system::system_error> >
  what():  shutdown: Transport endpoint is not connected
  Showing an error in this common case looks more reasonable than crashing.
* 1.9.0
* update changelog
* Contributors: Val Doroshchuk, Vladimir Ermakov

2.0.3 (2021-06-20)
------------------

2.0.2 (2021-06-20)
------------------
* lib: yet another fix of cmake module
* lib: fix lint error
* lib: fix cmake lint error
* Contributors: Vladimir Ermakov

2.0.1 (2021-06-06)
------------------
* Merge branch 'master' into ros2
  * master:
  readme: update
  1.8.0
  update changelog
  Create semgrep-analysis.yml
  Create codeql-analysis.yml
* 1.8.0
* update changelog
* Contributors: Vladimir Ermakov

2.0.0 (2021-05-28)
------------------
* pylib: fix flake8
* libmavconn: fix uncrustify test error
* Merge branch 'master' into ros2
  * master:
  1.7.1
  update changelog
  re-generate all pymavlink enums
  1.7.0
  update changelog
* router: rename mavlink to/from to source/sink, i think that terms more descriptive
* mavros: fix cmake to build libmavros
* lib: make ament_lint_cmake happy
* msgs: add linter
* lib: fix all ament_cpplint errors
* lib: make cpplint happy
* lib: make ament_uncrustify happy, update BSD license text to one known by ament_copyright
* lib: try to fix ament_copyright lint
* lib: port cpp, update license headers for ament_copyright
* lib: port to standalone asio
* lib: remove boost usage from headers
* lib: update code style
* lib: rename cpp headers
* lib: provide copy of em_expand()
* lib: update readme
* libmavconn: start porintg, will use plain asio, without boost
* Merge pull request `#1186 <https://github.com/mavlink/mavros/issues/1186>`_ from PickNikRobotics/ros2
  mavros_msgs Ros2
* Merge branch 'ros2' into ros2
* msgs: start porting to ROS2
* disable all packages but messages
* Contributors: Mikael Arguedas, Vladimir Ermakov

1.17.0 (2023-09-09)
-------------------
* Merge pull request `#1865 <https://github.com/mavlink/mavros/issues/1865>`_ from scoutdi/warnings
  Fix / suppress some build warnings
* Suppress warnings from included headers
* Contributors: Morten Fyhn Amundsen, Vladimir Ermakov

1.16.0 (2023-05-05)
-------------------

1.15.0 (2022-12-30)
-------------------
* Merge pull request `#1794 <https://github.com/mavlink/mavros/issues/1794>`_ from rossizero/master
  libmavconn: fix MAVLink v1.0 output selection
* libmavconn: fix MAVLink v1.0 output selection
  Fix `#1787 <https://github.com/mavlink/mavros/issues/1787>`_
* Contributors: Vladimir Ermakov, rosrunne

1.14.0 (2022-09-24)
-------------------
* libmavconn: fix MAVLink v1.0 output selection
  Fix `#1787 <https://github.com/mavlink/mavros/issues/1787>`_
* Merge pull request `#1775 <https://github.com/mavlink/mavros/issues/1775>`_ from acxz/find-geographiclib
  use already installed FindGeographicLib.cmake
* use already installed FindGeographicLib.cmake
* Contributors: Vladimir Ermakov, acxz

1.13.0 (2022-01-13)
-------------------

1.12.2 (2021-12-12)
-------------------

1.12.1 (2021-11-29)
-------------------
* mavconn: fix connection issue introduced by `#1658 <https://github.com/mavlink/mavros/issues/1658>`_
* Contributors: Vladimir Ermakov

1.12.0 (2021-11-27)
-------------------
* Merge pull request `#1658 <https://github.com/mavlink/mavros/issues/1658>`_ from asherikov/as_bugfixes
  Fix multiple bugs
* Fix multiple bugs
  - fix bad_weak_ptr on connect and disconnect
  - introduce new API to avoid thread race when assigning callbacks
  - fix uninitialized variable in TCP client constructor which would
  randomly block TCP server
  This is an API breaking change: if client code creates connections using
  make_shared<>() instead of open_url(), it is now necessary to call new
  connect() method explicitly.
* Contributors: Alexander Sherikov, Vladimir Ermakov

1.11.1 (2021-11-24)
-------------------

1.11.0 (2021-11-24)
-------------------

1.10.0 (2021-11-04)
-------------------
* Merge pull request `#1626 <https://github.com/mavlink/mavros/issues/1626>`_ from valbok/crash_on_shutdown
  Show ENOTCONN error instead of crash on socket's shutdown
* Show ENOTCONN error instead of crash
  When a client suddenly drops the connection,
  socket.shutdown() will throw an exception:
  boost::exception_detail::clone_impl<boost::exception_detail::error_info_injector<boost::system::system_error> >
  what():  shutdown: Transport endpoint is not connected
  Showing an error in this common case looks more reasonable than crashing.
* Contributors: Val Doroshchuk, Vladimir Ermakov

1.9.0 (2021-09-09)
------------------

1.8.0 (2021-05-05)
------------------

1.7.1 (2021-04-05)
------------------

1.7.0 (2021-04-05)
------------------

1.6.0 (2021-02-15)
------------------

1.5.2 (2021-02-02)
------------------

1.5.1 (2021-01-04)
------------------
* Fix test for renaming of HEARTBEAT
* Initialise message structures
  Uninitialised Mavlink 2 extension fields were sent if the fields were
  not later set. Initialising the fields to zero is the default value for
  extension fields and appears to the receiver as though sender is unaware
  of Mavlink 2.
  Instances were found with regex below, more may exist:
  mavlink::[^:]+::msg::[^:={]+ ?[^:={]*;
* Contributors: Rob Clarke

1.5.0 (2020-11-11)
------------------
* libmavconn: Fix build warnings
* Contributors: Morten Fyhn Amundsen

1.4.0 (2020-09-11)
------------------
* Dispatch GCS IP address
* Contributors: Morten Fyhn Amundsen

1.3.0 (2020-08-08)
------------------
* allow mavros to compile in CI environment
* Contributors: Marcelino

1.2.0 (2020-05-22)
------------------

1.1.0 (2020-04-04)
------------------

1.0.0 (2020-01-01)
------------------

0.33.4 (2019-12-12)
-------------------
* add macro for get_io_service() to work with boost>1.70
* Contributors: acxz

0.33.3 (2019-11-13)
-------------------

0.33.2 (2019-11-13)
-------------------

0.33.1 (2019-11-11)
-------------------
* resolved merge conflict
* Contributors: David Jablonski

0.33.0 (2019-10-10)
-------------------
* libmavconn: simplify parse_buffer, and fix dropped_packets and parse_error counters
  Currently the dropped_packets & parse_error counters are always published as 0 in mavros_diag.cpp.
  This seems to be caused by using the wrong status struct.
  Seems like mavros was editing m_status after mavlink_frame_char_buffer. This struct
  seems to be the parsing state, and looks like it shouldn't be modified by the caller (for example
  status->parse_error is zeroed out in the end of mavlink_frame_char_buffer).
  Also, the crc & signature checks done in mavros seems redundant.
  r_mavlink_status seems to be the struct that holds the mavlink connection information, therefore I
  changed get_status to return it instead.
  This fixes `#1285 <https://github.com/mavlink/mavros/issues/1285>`_.
* Contributors: Koby Aizer

0.32.2 (2019-09-09)
-------------------

0.32.1 (2019-08-08)
-------------------

0.32.0 (2019-07-06)
-------------------

0.31.0 (2019-06-07)
-------------------
* readme: fix udp-pb formatting
* Contributors: Vladimir Ermakov

0.30.0 (2019-05-20)
-------------------

0.29.2 (2019-03-06)
-------------------

0.29.1 (2019-03-03)
-------------------
* All: catkin lint files
* Contributors: Pierre Kancir

0.29.0 (2019-02-02)
-------------------
* Merge branch 'master' into param-timeout
* libmavconn: Fix building without installation. Detect CI environment
* ci:test: temporary disable failed udp bind test
* mavconn:pkg: Move generated files to build tree
* Contributors: Vladimir Ermakov

0.28.0 (2019-01-03)
-------------------
* libmavconn: add the possibility to set the source component ID through the send_message method
* Contributors: TSC21

0.27.0 (2018-11-12)
-------------------
* bind should be called after reuse_address is set
* Contributors: Shahar Kosti

0.26.3 (2018-08-21)
-------------------
* Prevent MAVConnTCPClient::do_recv and MAVConnTCPServer::do_accept from running after destruction has begun
* libmavconn/CMakeLists.txt: link mavconn-test against pthread
* Contributors: mlvov

0.26.2 (2018-08-08)
-------------------

0.26.1 (2018-07-19)
-------------------

0.26.0 (2018-06-06)
-------------------
* libmavconn: add scheme for permanent UDP broadcasting
* test python 3 f-string formatting
* Contributors: Oleg Kalachev, Vladimir Ermakov

0.25.1 (2018-05-14)
-------------------
* lib `#1026 <https://github.com/mavlink/mavros/issues/1026>`_: fix logInform compat
* lib `#1026 <https://github.com/mavlink/mavros/issues/1026>`_: add compat header for older console-bridge
* Contributors: Vladimir Ermakov

0.25.0 (2018-05-11)
-------------------
* lib: console-bridge uses macroses...
* lib: fixing console-bridge now prefixed
* Contributors: Vladimir Ermakov

0.24.0 (2018-04-05)
-------------------
* libmavconn: make serial.cpp more portable
* libmavconn : enable low-latency mode on Linux
  Some common USB-UART convertors like the FTDI accumulates individual bytes from the serial link
  in order to send them in a single USB packet (Nagling). This commit sets the ASYNC_LOW_LATENCY flag,
  which the FTDI kernel driver interprets as a request to drop the Nagling timer to 1ms (i.e send all
  accumulated bytes after 1ms.)
  This reduces average link RTT to under 5ms at 921600 baud, and enables the use of mavros in
  systems where low latency is required to get good performance for e.g estimation and controls.
* Contributors: Mohammed Kabir, Vladimir Ermakov

0.23.3 (2018-03-09)
-------------------
* libmavconn: better preprocessor conditions for serial workaround
* libmavconn : fix hardware flow control setting for Boost < v1.66
  This commit fixes handling of hardware flow control. Due to bugs in Boost, set_option() would not work for flow control settings. This is fixed in Boost v1.66. Relevant Boost commit : https://github.com/boostorg/asio/commit/619cea4356
* lib cmake: disable debug message
* lib: simplify geolib cmake module, try to fix CI
* Contributors: Mohammed Kabir, Vladimir Ermakov

0.23.2 (2018-03-07)
-------------------
* mavconn: small style fix
* Libmavconn : Set the serial port on Raw mode to prevent EOF error
* Libmavconn: ensure the ports are cleanly closed before end connexions.
* Contributors: Pierre Kancir, Vladimir Ermakov

0.23.1 (2018-02-27)
-------------------
* compile also with boost >= 1.66.0
  In boost 1.66.0, which includes boost-asio 1.12.0, the asio
  interfaces have been changed to follow the "C++ Extensions for
  Networking" Technical Specification [1]. As a consequence,
  resolvers now produce ranges rather than iterators.
  In boost < 1.66.0, resolver.resolve returns an iterator that must
  be passed to `std::for_each`. As this iterator in boost < 1.66.0
  does not provide begin() and end() member functions, it cannot be
  simply turned into a proper range.
  For boost >= 1.66.0, resolver.resolve returns a range, which
  can be just iterated through with `for (auto v : _)` syntax.
  As it is not possible to have one way to iterate through the result
  independent of the boost version, a preprocessing directive selects
  the proper synactic iteration construction depending on the provided
  boost-asio library version [2].
  This way, this commit is backwards compatible with boost < 1.66.0
  and compiles properly with boost >= 1.66.0.
  The issue was identified in a build with the cross-compilation tool
  chain provided in the meta-ros OpenEmbedded layer [3].
  [1] http://www.boost.org/doc/libs/1_66_0/doc/html/boost_asio/net_ts.html
  [2] https://github.com/boostorg/asio/commit/0c9cbdfbf217146c096265b5eb56089e8cebe608
  [3] http://github.com/bmwcarit/meta-ros
  Signed-off-by: Lukas Bulwahn <lukas.bulwahn@gmail.com>
* Contributors: Lukas Bulwahn

0.23.0 (2018-02-03)
-------------------
* libmavconn: warn->debug table entry message
* Contributors: Anthony Lamping

0.22.0 (2017-12-11)
-------------------

0.21.5 (2017-11-16)
-------------------

0.21.4 (2017-11-01)
-------------------
* cmake: do not warn about datasets, only abuse CI where that messages threated as a problem.
* Contributors: Vladimir Ermakov

0.21.3 (2017-10-28)
-------------------

0.21.2 (2017-09-25)
-------------------

0.21.1 (2017-09-22)
-------------------

0.21.0 (2017-09-14)
-------------------

0.20.1 (2017-08-28)
-------------------
* lib: Fix compilation with mavlink 2017.8.26
* Contributors: Vladimir Ermakov

0.20.0 (2017-08-23)
-------------------
* geolib: datasets: warn when not installed; update install script; launch SIGINT when not installed (`#778 <https://github.com/mavlink/mavros/issues/778>`_)
  * geolib: make dataset install mandatory
  * travis_ci: install python3; use geographiclib-datasets-download
  * CMakeLists.txt: set datasets path
  * travis_ci: create a path for the geoid dataset
  * travis_ci: remove python3 install
  * CMakeLists.txt: remove restriction regarding the geoid model
  * CMakeLists.txt: only launch a warning if the geoid dataset is not installed
  * CMakeLists.txt: simplify dataset path search and presentation
  * scripts: install_geographiclib_datasets becomes version aware
  * uas_data: dataset init: shutdown node if exception caught
  * README: update GeographicLib info; geolib install script: check for more OS versions
  * uas_data: small typo fix
  * install_geolib_datasets: some fix
  * CMakeLists.txt: be more clear on geoid dataset fault
  * CMakeLists: push check geolib datasets to a cmake module
  * travis_ci: update ppa repository
  * uas_data: shutdown node and increase log level instead
  * install_geographiclib_datasets: simplify script to only check download script version available
  * uas_data: remove signal.h import
* Move FindGeographicLib.cmake to libmavconn, that simplify installation, simplify datasets instattator
* Contributors: Nuno Marques, Vladimir Ermakov

0.19.0 (2017-05-05)
-------------------

0.18.7 (2017-02-24)
-------------------
* readme: Add serial-hwfc:// proto
* libmavconn `#649 <https://github.com/mavlink/mavros/issues/649>`_: Add serial-hwfc:// proto (serial + hardware flow control)
  Note: not all platforms support setting
  Boost::asio::serial_port_base::flow_control::hardware option.
* Contributors: Vladimir Ermakov

0.18.6 (2017-02-07)
-------------------
* lib `#626 <https://github.com/mavlink/mavros/issues/626>`_: Porting of PR `#650 <https://github.com/mavlink/mavros/issues/650>`_ - Fix OSX pthread set name.
* Contributors: Fadri Furrer

0.18.5 (2016-12-12)
-------------------

0.18.4 (2016-11-11)
-------------------
* Update README for all packages
* Contributors: Vladimir Ermakov

0.18.3 (2016-07-07)
-------------------
* libmavconn: Enable autoquad dialect. It fixed in mavlink 2016.7.7
* Contributors: Vladimir Ermakov

0.18.2 (2016-06-30)
-------------------
* Revert "libmavconn: Update console_bridge macroses."
  This reverts commit 73fd7f755ed919bc3c170574f514ba6525cd31a2.
  It breaks Travis builds for Indigo and Jade.
* libmavconn: Update console_bridge macroses.
  https://github.com/ros/console_bridge/issues/18
* libmavconn: tcp: enable_shared_from_this
* libmavconn: udp: enable_shared_from_this
* libmavconn: serial: enable_shared_from_this
* libmavconn: std::deque automatically free buffers
* libmavconn fix `#567 <https://github.com/mavlink/mavros/issues/567>`_: Fix tcp server stat calculation
* libmavconn: Fix debug log conn_id
* Contributors: Vladimir Ermakov

0.18.1 (2016-06-24)
-------------------

0.18.0 (2016-06-23)
-------------------
* libmavconn: Fix _KiB literal
* readme `#544 <https://github.com/mavlink/mavros/issues/544>`_: add udp-b://@ URL
* libmavconn fix `#544 <https://github.com/mavlink/mavros/issues/544>`_: New URL for UDP Broadcast (for GCS discovery)
  Broadcast v4 address used until GCS respond.
  udp-b://[bind_host][:bind_port]@[:remote_port]
* libmavconn: fix context.py.in
* libmavconn: Add protocol version selection helpers
* libmavconn: Use monotonic id for logging. Looks better than this ptr.
* node: Update plugin loading and message routing
* node: Rename plugib base class - API incompatible to old class
* labmavconn: remove set_thread_name(), add utils::format()
* libmavconn: APM dialect should be second
* libmavconn fix `#522 <https://github.com/mavlink/mavros/issues/522>`_: place generated files in source tree.
* libmavconn: Use EmPy to generate dialect-enabling files
* libmavconn: update copyright year
* libmavconn: update unit test
* libmavconn: Replace sig-slot with simple std::function() callbacks
* libmavconn: Limit send_message() queue maximum size.
* libmavconn:udp: try to make STL container handle allocations
* libmavconn: Use std::call_once() for init
* libmavconn: Leak in send_message() when it called from self IO thread (such as message_received event)
* libmavconn: update unit test
* libmavconn: support C++ serialization. Warn: RX leaks somewhere.
* libmavconn: Use MAVLink2 C++11
* labmavconn: trying to merge all dialects
* libmavconn: std::thread are invalidated before set_thread_name() called. Result is SIGSEGV
* labmavconn: finding sigsegv
* libmavconn: uncrustify
* libmavconn `#543 <https://github.com/mavlink/mavros/issues/543>`_: remove boost::signals2 (TCP)
* libmavconn `#543 <https://github.com/mavlink/mavros/issues/543>`_: remove boost::signals2 (UDP)
* libmavconn `#543 <https://github.com/mavlink/mavros/issues/543>`_: remove boost.signals2 (serial)
* libmavconn: uncrustify all
* mavconn: Import Simple Signal library (with some minor modifications).
  Source file can be found here:
  https://testbit.eu/cpp11-signal-system-performance/
* Contributors: Vladimir Ermakov

0.17.3 (2016-05-20)
-------------------
* libmavconn `#543 <https://github.com/mavlink/mavros/issues/543>`_: support build with mavlink 2.0 capable mavgen
* Contributors: Vladimir Ermakov

0.17.2 (2016-04-29)
-------------------

0.17.1 (2016-03-28)
-------------------
* MAVConnSerial: Stop io_service before closing serial device (Fixes `#130 <https://github.com/mavlink/mavros/issues/130>`_)
  The serial device was closed before calling io_service.stop() so io_service::run() never returned, leading to hang on join in MAVConnSerial::close()

  .. code-block::

    Backtrace:
    #0  0x00007f80217e966b in pthread_join (threadid=140188059690752, thread_return=0x0) at pthread_join.c:92
    #1  0x00007f80215602d7 in std::thread::join() ()
    #2  0x00007f8020ccc674 in mavconn::MAVConnSerial::close() ()
    #3  0x00007f8020ccc6f5 in mavconn::MAVConnSerial::~MAVConnSerial() ()
    #4  0x00007f8020cc7b2e in boost::detail::sp_counted_impl_pd<mavconn::MAVConnSerial*, boost::detail::sp_ms_deleter<mavconn::MAVConnSerial> >::dispose() ()
    #5  0x000000000040ee0a in boost::detail::sp_counted_base::release() [clone .part.27] [clone .constprop.472] ()
    #6  0x000000000041eb22 in mavros::MavRos::~MavRos() ()
    #7  0x000000000040eb38 in main ()
* Contributors: Kartik Mohta

0.17.0 (2016-02-09)
-------------------
* rebased with master
* Contributors: francois

0.16.6 (2016-02-04)
-------------------

0.16.5 (2016-01-11)
-------------------

0.16.4 (2015-12-14)
-------------------
* libmavconn `#452 <https://github.com/mavlink/mavros/issues/452>`_: remove pixhawk, add paparazzi dialects.
  Mavlink package provide information about known dialects,
  so we do not touch mavlink_dialect.h selection ifs.
* Contributors: Vladimir Ermakov

0.16.3 (2015-11-19)
-------------------

0.16.2 (2015-11-17)
-------------------

0.16.1 (2015-11-13)
-------------------

0.16.0 (2015-11-09)
-------------------

0.15.0 (2015-09-17)
-------------------

0.14.2 (2015-08-20)
-------------------

0.14.1 (2015-08-19)
-------------------

0.14.0 (2015-08-17)
-------------------

0.13.1 (2015-08-05)
-------------------

0.13.0 (2015-08-01)
-------------------
* libmavconn: simpify exception code.
* Contributors: Vladimir Ermakov

0.12.0 (2015-07-01)
-------------------
* libmavconn: UDP: Do not exit on Network unreachable error.
  Requested by @mhkabir, idea given by @adamantivm in
  https://github.com/algron/mavros/commit/48fa19f58786387b4aee804e0687d6d39a127806
* Contributors: Vladimir Ermakov

0.11.2 (2015-04-26)
-------------------
* libmavconn fix `#269 <https://github.com/vooon/mavros/issues/269>`_: override default channel getter helpers
  Default inlined mavlink getter helpers cause issue, when each
  plugin has it's own sequence number.
* libmavconn `#269 <https://github.com/vooon/mavros/issues/269>`_: add seq number to debug
* Contributors: Vladimir Ermakov

0.11.1 (2015-04-06)
-------------------

0.11.0 (2015-03-24)
-------------------
* readme: fix links
* license `#242 <https://github.com/vooon/mavros/issues/242>`_: add license files
* license `#242 <https://github.com/vooon/mavros/issues/242>`_: update libmavconn headers
* libmavconn: Fix logging (now all connections use same log name)
  Before i got several names: URL, serial0..
  But severity only changes if i changed first registered tag (URL).
  Now all debug will be enabled by one tag: `ros.rosconsole_bridge.mavconn`
  And because its only used for debugging that was ok.
* Contributors: Vladimir Ermakov

0.10.2 (2015-02-25)
-------------------
* mavconn: fix readme link
* mavconn: Licensed under BSD 3-clause too, update headers for LGPLv3.
  PX4 team asked me to support BSD license.
* Contributors: Vladimir Ermakov

0.10.1 (2015-02-02)
-------------------
* libmavconn: Workaround for gcc 4.6 <chrono>.
* libmavconn: Use C++11 for lists for_each
* Contributors: Vladimir Ermakov

0.10.0 (2015-01-24)
-------------------
* libmavconn `#154 <https://github.com/vooon/mavros/issues/154>`_: Stat sum for tcp server mode.
* libmavconn `#154 <https://github.com/vooon/mavros/issues/154>`_: Add IO usage statistics.
  TODO: tcp-l.
* libmavconn: Fix coverity CID 85784 (use of freed object)
* Contributors: Vladimir Ermakov

0.9.4 (2015-01-06)
------------------

0.9.3 (2014-12-30)
------------------
* mavconn: Add ASLUAV dialect selection.
* Contributors: Vladimir Ermakov

0.9.2 (2014-11-04)
------------------
* Fix libmavconn include destination.
  Before that change headers installed in include/libmavconn (package name)
  and it broke release builds for 0.9.1 and 0.8.4.
  Strange that prerelease build runs without errors.
  Issue `#162 <https://github.com/vooon/mavros/issues/162>`_.
* Contributors: Vladimir Ermakov

0.9.1 (2014-11-03)
------------------
* Fix libmavconn deps.
  Releases 0.9 and 0.8.3 ar broken because i forgot to add mavlink dep.
* Contributors: Vladimir Ermakov

0.9.0 (2014-11-03)
------------------

0.8.2 (2014-11-03)
------------------
* REP140: update package.xml format.
  Hydro don't accept this format correctly,
  but after split i can update.
* Contributors: Vladimir Ermakov

0.8.1 (2014-11-02)
------------------
* mavconn `#161 <https://github.com/vooon/mavros/issues/161>`_: try to fix hydro build
* mavconn `#161 <https://github.com/vooon/mavros/issues/161>`_: Move mavconn tests.
* mavconn `#161 <https://github.com/vooon/mavros/issues/161>`_: Fix headers used in mavros. Add readme.
* mavconn `#161 <https://github.com/vooon/mavros/issues/161>`_: Fix mavros build.
* mavconn `#161 <https://github.com/vooon/mavros/issues/161>`_: Move library to its own package
  Also rosconsole replaced by console_bridge, so now library can be used
  without ros infrastructure.
* Contributors: Vladimir Ermakov
