Connection URLs
===============

Both MAVROS and the underlying [libmavconn](https://github.com/mavlink/mavros/blob/ros2/libmavconn/README.md) transport
describe a link to an autopilot or ground station with a single URL. You can use
any supported type for the FCU and GCS connections.


Supported schemas
-----------------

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


Examples
--------

**UDP to a local SITL autopilot** (bind anywhere, send to SITL on 14550):

```
udp://0.0.0.0:14555@127.0.0.1:14550
```

**UDP, only bind the loopback port** (remotes are learned from incoming
packets - the classic "GCS discovers FCU" setup):

```
udp://127.0.0.1:14555@
```

**UDP broadcast** - we do not know the peer yet, so we broadcast to a port:

```
udp-b://0.0.0.0:14555@:14550
```

**TCP client** - MAVROS dials out to the autopilot (the autopilot is the server):

```
tcp://192.168.60.192:5760
```

**TCP server** - MAVROS listens and waits for the autopilot to connect:

```
tcp-l://0.0.0.0:5760
```

**Serial autopilot** on `/dev/ttyUSB0` at 57600 baud:

```
/dev/ttyUSB0:57600
```
or, with explicit MAVLink ids
```
serial:///dev/ttyUSB0:57600?ids=1,190
```

**Serial with hardware flow control**:

```
serial-hwfc:///dev/ttyTHS1:921600
```

**WebSocket client** - same as the TCP client, MAVLink in WebSocket frames:

```
ws://192.168.60.192:5760/
```

**WebSocket server with TLS** - certificate and key are files on the host:

```
wss-l://0.0.0.0:5770/?cert=/etc/mavros/fullchain.pem&key=/etc/mavros/privkey.pem
```


Peers
-----

A link talks to one or more *peers*:

| Link | Peers |
|------|-------|
| Serial | one, the port. A radio modem behind it may carry many systems |
| TCP / WebSocket client | one, the server |
| TCP / WebSocket server | one per connected client |
| UDP | one per remote address |

The Router remembers which peer each MAVLink system and component was heard
from. A message addressed to a system goes only to the peer that has it; a
broadcast goes to all peers. Peers of one endpoint do not get each other's
messages. What was heard from a peer is forgotten when the peer goes away or
stays silent, see the Router's `stale_remote_period` parameter.


UDP remotes
-----------

  - The remote given in the URL is a peer from the start, and stays one.
  - A sender becomes a peer once it delivers a valid MAVLink frame (a correctly
    signed one, if signing is set up). It is added next to the peers already
    known, it does not replace them. Datagrams that are not MAVLink never make
    their sender a destination.
  - Up to 16 senders are learned; `?max_peers=N` changes that. The remote from
    the URL does not count. The Router drops a learned peer that stays silent;
    it becomes a peer again with its next packet.
  - `udp-b` broadcasts while no peer is known, `udp-pb` only ever broadcasts.

There is a limit because a peer is cheap to create from outside (one valid
datagram from a new address), and each one adds state and one more copy of
every broadcast:

```
udp://0.0.0.0:14550@/?max_peers=64
tcp-l://0.0.0.0:5760/?max_peers=4
```

`?batch=on` lets a UDP link put several messages into one datagram:

```
udp://0.0.0.0:14555@192.168.1.10:14550/?batch=on
```

- Only messages that are already waiting to be sent to the same peer are
  packed; nothing is delayed to fill a datagram. An idle link behaves as
  without the option, a busy one makes fewer system calls and spends less
  on IP/UDP headers.
- A datagram is at most 1232 bytes (the IPv6 minimum MTU of 1280 less the
  headers), so it is not fragmented on the way. `?batch=<bytes>` sets a
  smaller limit, down to one full frame (280).
- It is off by default: the receiver has to parse a datagram as a stream of
  messages. PX4, ArduPilot, QGroundControl, pymavlink and MAVROS do; a
  receiver that expects one message per datagram does not.

Binding to `0.0.0.0` accepts senders from any network the host is attached to.
Bind to a specific address when that network is not trusted: anyone who can
send a valid frame to the port becomes a peer.


TCP and WebSocket
-----------------

  - A client (`tcp`, `ws`, `wss`) connects in background and keeps the link up:
    when the server is not there yet, or the connection drops, it tries again
    after 1 second, then 2, 4 and so on up to 30. Messages sent meanwhile are
    dropped. MAVROS starts without waiting for the connection; the endpoint
    diagnostics show `not connected` until it is up.
  - A server (`tcp-l`, `ws-l`, `wss-l`) accepts up to 64 clients;
    `?max_peers=N` changes that.
  - WebSocket links carry the MAVLink byte stream in binary frames
    (RFC 6455, no extensions). A frame does not have to hold exactly one
    MAVLink message. The client offers the `mavlink` subprotocol; the server
    confirms it when offered and also accepts clients that do not offer it.
  - A `ws-l` port speaks WebSocket only, a `tcp-l` port raw MAVLink only.
  - A client of a server that stops reading is disconnected once 1000
    messages wait for it; the other clients are not affected.
  - Connections use TCP keepalive and no-delay. A peer that vanished without
    closing (power, cable, NAT timeout) is noticed in about 30 seconds.
  - A `ws-l` server does not check the `Origin` header, so a web page opened
    in a browser that can reach the port can connect to it like any other
    client. Do not expose a `ws-l` port to machines where that matters; put
    a reverse proxy (nginx) in front of it for origin checks, authentication
    and rate limits.


MAVLink v2 signing
------------------

A link can authenticate MAVLink 2 frames with a 32-byte secret key. The key is
never put in a URL or a parameter: both take a path to a file that contains 64
hex characters (upper or lower case; surrounding whitespace is ignored). The
file should only be readable by the MAVROS user. Errors name the file, never
its contents.

| URL argument | Meaning |
|--------------|---------|
| `signing_key=file` | path to the key file |
| `signing_link_id=0..255` | link id in outgoing signatures, default `0` |
| `accept_unsigned` | accept valid-CRC unsigned frames; takes `on`/`true`/`1` or `off`/`false`/`0`, default `off` |

A link that sets `signing_link_id` or `accept_unsigned` without a key from the
URL or Router defaults is rejected. A link with no signing options stays
unsigned.

```
udp://0.0.0.0:14550@127.0.0.1:14500?signing_key=/etc/mavros/fcu.key&signing_link_id=1
tcp-l://0.0.0.0:5760/?signing_key=/etc/mavros/fcu.key&accept_unsigned=on
```

Strict mode (`accept_unsigned=off`) needs every inbound frame to carry a valid
signature. Unsigned `RADIO_STATUS` is still accepted because SiK radios inject
it into the stream. `accept_unsigned=on` accepts frames that are really
unsigned (valid CRC, no signed flag), but a frame with a wrong signature is
still rejected. Outgoing frames are always signed on a signed link.

MAVLink 1 frames cannot carry a signature. On a signed link an incoming
MAVLink 1 frame is treated as unsigned (accepted only with
`accept_unsigned=on`, or for the `RADIO_STATUS` exception); a MAVLink 1 frame
forwarded through a signed link is re-finalized as MAVLink 2 and signed.
MAVLink 1 cannot be selected on a signed link.

The Router parameters `signing_key`, `signing_link_id` and `accept_unsigned`
set defaults for links (see [Nodes and Launch](nodes.md#mavrosrouterrouter)).
URL options override them field by field. To leave one link unsigned while
others are signed, put `signing_key=<file>` in the signed URLs and leave the
Router parameter empty.

Each link has its own link id, timestamp and replay state; messages generated by
the link use its own sequence, while a forwarded frame keeps its original
sequence number. A forwarded frame is finalized again for each signed
destination link, so its header signed flag, CRC and signature are redone.
Frames that failed a signature check are dropped and not routed. A frame with a
bad CRC is dropped when it arrives on a signed link, and is not re-signed for a
signed destination link; unsigned links keep forwarding bad-CRC frames as
before. The parser reports an unknown message id as a bad CRC, so a signed link
also drops custom-dialect frames with ids it does not know, while an unsigned
link forwards them. A link tracks at most 16 signing streams (`sysid`, `compid`
and link id; `MAVLINK_MAX_SIGNING_STREAMS`), shared by all UDP peers of that
link; frames from further streams are rejected. On a TCP/WebSocket server every
accepted client gets its own copy of the signing configuration.

The signature timestamp comes from the system clock (10 us units since
2015-01-01 UTC). Before each signed send it is moved forward to the current
time, and the receive timestamp also follows the clock; a valid signed frame
received can raise the send timestamp. A companion computer without an RTC or
with a wrong clock can still have its frames rejected by the peer as too old
until its clock or a received signed frame advances the timestamp. Signing
authenticates frames; it does not encrypt them.


IPv6
----

An IPv6 address goes in brackets, with the port after them:

```
udp://[::]:14550@
udp://[fd00::10]:14555@[fd00::20]:14550
tcp://[fd00::20]:5760
ws-l://[::1]:5770
```

  - The bind and the remote address of a UDP link must be of the same family.
    `udp-b` and `udp-pb` are IPv4 only.
  - A host name is resolved to IPv4 when it has such an address, to IPv6
    otherwise. Use the address to pick one.
  - `[::]` listens on IPv6 and, where the system allows it, on IPv4 as well.


TLS arguments
-------------

`wss` and `wss-l` take file names in the URL query. Only paths go into the URL,
never the certificate or key itself: the URL shows up in parameters and logs.

| Argument | `wss-l` (server) | `wss` (client) |
|----------|------------------|----------------|
| `cert`   | certificate chain, PEM. Required | client certificate, if the server asks for one |
| `key`    | private key for `cert`, PEM. Required | private key for `cert` |
| `ca`     | CA that client certificates are checked against, used with `verify=peer` | CA to verify the server with. Default: the system trust store. For a self-signed server certificate, that certificate itself |
| `verify` | `none` (default): clients are not asked for a certificate. `peer`: a client must present one signed by `ca` (mutual TLS) | `peer` (default) verifies the server certificate and host name. `none` turns that off and logs a warning |
| `server_name` | - | name the server certificate must be issued for, and sent as SNI. Default: the host of the URL. For connecting by address to a server whose certificate has a name |

```
wss://gcs.example.org:5770/mavlink?ca=/etc/mavros/ca.pem
wss://192.168.1.10:5770/?verify=none

# mutual TLS
wss-l://0.0.0.0:5770/?cert=server.pem&key=server.key&ca=clients-ca.pem&verify=peer
wss://gcs.example.org:5770/?ca=server-ca.pem&cert=client.pem&key=client.key
```

With a self-signed certificate the name still matters: `ca=` says which
certificate to trust, the name check says it was issued for this server.
When that certificate is the only one the CA file holds, the name adds
little; with a CA that signed several, it is what tells them apart.

When a link opens, the subject, key type and size, expiry and SHA-256
fingerprint of its own certificate are logged, and after each handshake those
of the other side. Compare with
`openssl x509 -noout -fingerprint -sha256 -in cert.pem`. A private key
protected by a pass phrase is not supported.

TLS needs libmavconn built with OpenSSL. Without it a `wss` URL is rejected
with an error when the link is opened. Certificate files are read once, when
the link is opened.


Notes
-----

  - Ids from URL override the value given by `system_id` & `component_id` parameters.
  - `bind_host` - default `0.0.0.0` - i.e. IPv4 ANY (bind to all local interfaces).
  - UDP default ports: 14555 @ 14550 (bind port 14555, remote 14550).
  - UDP remotes are learned from incoming packets and kept side by side, see [UDP remotes](#udp-remotes).
  - TCP default port: 5760.


How to read a URL
-----------------

A connection URL describes **two sockets at once**: where *we* sit (`bind`) and
where *the other side* sits (`remote`). It looks like this:

```
  udp://  0.0.0.0:14555   @   127.0.0.1:14550
  ──┬───  ──────┬──────   │   ──────┬────────
  scheme      bind       sep      remote
 (protocol)  (our end)           (their end)
```

Break it down:

- **`scheme`** - the transport protocol (`udp`, `tcp`, `udp-b`, …). This decides
  which type of Berkeley socket gets created.
- **`bind`** - the address *our* socket is bound to. This is the end where we
  `bind()` and listen for / receive from the other side. If you leave it empty or
  use `0.0.0.0`, we bind to **any** local interface (so we accept traffic from
  everywhere).
- **`@`** - the separator between *our* end and *their* end. Everything before it
  is the local endpoint, everything after is the remote endpoint.
- **`remote`** - the address of the *other* socket we send to. This is the end the
  `sendto()`/`connect()` target.

So the line above means: *"UDP socket bound on port 14555 of every local
interface, talking to the peer at 127.0.0.1:14550."*

The `[brackets]` in the schema mean **optional** and `:port` means there is a
default if you omit it. See the defaults in the [notes](#notes) above.


The optional `?ids=` tail
-------------------------

Everything after the `?` is a set of query options. `ids` sets the MAVLink
addresses; the others are `max_peers` and `batch` (see [UDP remotes](#udp-remotes),
[TCP and WebSocket](#tcp-and-websocket)), the [signing](#mavlink-v2-signing)
options and the [TLS arguments](#tls-arguments). An unknown option is reported
with a warning.

```
udp://0.0.0.0:14555@127.0.0.1:14550?ids=1,190
                                    └───┬───┘
                               system_id, component_id
```

- `system_id` - MAVLink system id of this side (default 1).
- `component_id` - MAVLink component id of this side (default 190).
- Ids given in the URL override the `system_id` & `component_id` parameters.
