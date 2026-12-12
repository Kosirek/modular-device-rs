# Network module

This module implements the firmware's Ethernet and IPv4 networking logic in
testable Rust, operating on byte buffers rather than hardware register
structures. It includes address resolution, dynamic configuration, ping,
time synchronization, and UDP telemetry/command traffic; it does not provide
a general-purpose TCP stack.

Protocol helpers build and inspect wire-format bytes directly, making header
lengths, byte order, and checksums explicit. The integrated `NetworkStack`
owns the Ethernet device and protocol state; callers provide elapsed ticks to
drive time-based work and use its send/poll APIs rather than calling device
registers directly.

| Source module | Responsibility |
| --- | --- |
| [`common.rs`](common.rs) | Shared MAC/IPv4 helpers, byte-order conversion, and Internet checksum. |
| [`arp.rs`](arp.rs) | ARP frame parsing/building, fixed-capacity address cache, and resolution state. |
| [`dhcp.rs`](dhcp.rs) | DHCP client state machine, frame/options handling, and lease updates. |
| [`icmp.rs`](icmp.rs) | IPv4 ICMP Echo Request parsing and Echo Reply construction. |
| [`sntp.rs`](sntp.rs) | SNTPv4 request/response handling and timestamp conversion for RTC synchronization. |
| [`udp.rs`](udp.rs) | Ethernet/IPv4/UDP frame construction, validation, filtering, and payload access. |
| [`stack.rs`](stack.rs) | Integrates the Ethernet device and protocol modules; dispatches received traffic and manages UDP packets. |

`NetworkStack` is the integration point used by the application coordinator.
The physical Ethernet MAC interface is supplied by the HAL and implemented
for the LPC1768 in
[`platform/lpc17xx/emac.rs`](../platform/lpc17xx/emac.rs).

## Receive and transmit flow

On startup and during polling, the stack advances DHCP and ARP state using the
provided tick count, receives Ethernet frames, and dispatches supported
protocols. ARP resolves next-hop MAC addresses; DHCP can populate the current
IP lease; ICMP Echo Requests can be answered; valid SNTP replies can be
exposed to the application as RTC updates; and accepted UDP datagrams are
queued for command or telemetry handling.

UDP frame parsing validates the Ethernet/IPv4/UDP structure and checksum
rules before exposing payload bytes. The receive queue has a fixed capacity
of 16 packets, and each packet is bounded by the frame buffer size; packets
received when the queue is full are dropped. These bounds avoid unbounded
growth in firmware. Callers should drain the queue regularly and handle
payloads as bytes unless the protocol explicitly requires UTF-8 text.

The protocol modules can be tested independently with byte arrays and
state-machine inputs. Use `NetworkStack` tests when validating integration
between a protocol and the Ethernet device abstraction.
