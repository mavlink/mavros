MAVCONN library
===============

It is mavlink connection and communication library used in [MAVROS][mr].
Since 2014-11-02 it adopted to use outside from ROS environment
by splitting to individual package and removing dependencies to rosconsole.

See the [MAVROS documentation](https://mavros.readthedocs.io/) and the
[libmavconn API reference](https://docs.ros.org/en/rolling/p/libmavconn/)
for more details.


Connection URL
--------------

Connection defined by URL.
Just pass one of that URL to `MAVConnInterface::open_url()` and get connection object.

Supported schemas:

  - Serial: `/path/to/serial/device[:baudrate]`
  - Serial: `serial:///path/to/serial/device[:baudrate][?ids=sysid,compid]`
  - Serial with hardware flow control: `serial-hwfc:///path/to/serial/device[:baudrate][?ids=sysid,compid]`
  - UDP: `udp://[bind_host][:port]@[remote_host][:port][/?ids=sysid,compid]`
  - UDP broadcast until GCS discovery: `udp-b://[bind_host][:port]@[:port][/?ids=sysid,compid]`
  - UDP broadcast (permanent): `udp-pb://[bind_host][:port]@[:port][/?ids=sysid,compid]`
  - TCP client: `tcp://[server_host][:port][/?ids=sysid,compid]`
  - TCP server: `tcp-l://[bind_host][:port][/?ids=sysid,compid]`
  - WebSocket client: `ws://[server_host][:port][/path][?ids=sysid,compid]`
  - WebSocket server: `ws-l://[bind_host][:port][/?ids=sysid,compid]`
  - WebSocket over TLS client: `wss://[server_host][:port][/path][?ca=file&cert=file&key=file&verify=peer|none&ids=sysid,compid]`
  - WebSocket over TLS server: `wss-l://[bind_host][:port]/?cert=file&key=file[&ca=file&verify=peer|none&ids=sysid,compid]`

Note: ids from URL overrides ids given by system\_id & component\_id parameters.

`wss` and `wss-l` need libmavconn built with OpenSSL (`-DMAVCONN_ENABLE_TLS=ON`, the default
when OpenSSL is found). See [connection URLs](../docs/connection_urls.md) for the TLS
arguments, the other options (`max_peers`, `batch`, `signing_key`,
`signing_link_id`, `accept_unsigned`), IPv6 addresses, and for how peers,
reconnects and WebSocket framing work.

MAVLink v2 signing can also be configured through the URL query (`signing_key`
is a path to a 64-hex-character key file; never put the key itself in a URL).
`open_url_no_connect()` accepts `SigningOptions` defaults for callers such as
the Router; URL options override those defaults field by field.


Dependencies
------------

Same as for mavros:

  - Linux host
  - Asio library ( https://think-async.com/Asio/ )
  - console-bridge library
  - compiler with C++20 support


Shared io_context (optional)
----------------------------

By default each connection owns and runs its own `asio::io_context` thread.
For multi-connection setups you can provide a shared `asio::io_context` and
run it from your own thread pool.

```cpp
#include <asio.hpp>
#include <mavconn/interface.hpp>

asio::io_context shared_io;
auto work = asio::make_work_guard(shared_io);
std::jthread io_thread([&]() { shared_io.run(); });

auto conn = mavconn::MAVConnInterface::open_url(
  "udp://0.0.0.0:14555@127.0.0.1:14550",
  1, mavconn::MAV_COMP_ID_UDP_BRIDGE,
  [](const mavlink::mavlink_message_t *, mavconn::Framing) {},
  {},
  &shared_io);

conn->close();
work.reset();
shared_io.stop();
```


License
-------

Licensed under terms of [*LGPLv3*][lgpllic], [*BSD*][bsdlic], or [*GPLv3*][gpllic].


[mr]: https://github.com/mavlink/mavros
[lgpllic]: https://www.gnu.org/licenses/lgpl.html
[gpllic]: https://www.gnu.org/licenses/gpl.html
[bsdlic]: https://github.com/mavlink/mavros/blob/ros2/LICENSE-BSD.txt
