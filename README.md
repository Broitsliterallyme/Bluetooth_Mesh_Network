# BLE Mesh on ESP32 (ESP-IDF, native Bluedroid GAP)

Real firmware implementing the proposal's design directly on ESP-IDF's
native BLE GAP API (`esp_gap_ble_api.h`) — no ESP-MESH, no Bluetooth Mesh.
Every board flashes the exact same image.

## Build

```
idf.py set-target esp32
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

Flash it onto 4-6 boards. Each derives its node ID from the low byte of
its own BT MAC address (`esp_read_mac`), so no per-board configuration
is needed.

**Heads up:** I don't have the Xtensa/ESP-IDF toolchain available to
compile-test this in the sandbox where I wrote it, so treat this as a
carefully-written skeleton rather than a guaranteed first-try build.
The Bluedroid GAP struct/enum names (`esp_ble_adv_data_t`,
`ESP_GAP_BLE_SCAN_RESULT_EVT`, etc.) have shifted slightly across IDF
v4.x → v5.x. If `idf.py build` complains about a missing field or enum,
check `esp_gap_ble_api.h` for your installed IDF version — the
structure and logic of the code will still be right, just possibly a
field name or two.

## How it maps onto the proposal

| Proposal concept | Where it lives |
|---|---|
| Periodic BLE discovery beacon | `ble_task` in `mesh_tasks.c`, sent via `ble_transport_send_discovery()` |
| Controlled flooding | `discovery_task`: dedups by sequence number (`mesh_state_seq_is_fresh`), re-floods anything new |
| Routing table + path-cost metric | `mesh_state.c` — hop-count and RSSI-weighted metrics, selected in `app_main.c` |
| Multi-hop data forwarding | `forwarding_task`, TTL-limited, `mesh_tasks_send_app_data()` for locally-originated traffic |
| Fault detection / self-healing | `housekeeping_task` ages out stale routes every `MESH_HOUSEKEEPING_MS`; rediscovery is just the next beacon round |
| FreeRTOS tasks/queues/mutex | 4 tasks in `mesh_tasks.c`; `xSemaphoreCreateMutex` guarding the route table in `mesh_state.c`; `xQueueCreate` queues wiring it all together |
| Hop-by-hop reliability (ack) | `ble_task` blocks on `s_ack_rx_q` after each data send, retries up to `MESH_ACK_MAX_RETRIES`; `forwarding_task` acks every packet addressed to it via `s_ack_tx_q` |
| Payload confidentiality | `mesh_crypto.c` - AES-128-CTR over the payload only, keyed by `MESH_NET_KEY` in `mesh_config.h` |

## Ack behavior (added on top of the original design)

BLE advertising has no link-layer ack - a lost packet just silently
vanishes. `MESH_PKT_ACK` is a small (7-byte) application-layer ack that
closes that gap, but only **hop-by-hop**: it confirms the immediate
`next_hop` received a packet, not that the final `dst_id` did. Each
data packet also now carries `prev_hop` (who transmitted this specific
hop), so the receiver knows who to ack back to.

`ble_task` sends one data packet, then blocks waiting for that ack (up
to `MESH_ACK_TIMEOUT_MS`), retrying up to `MESH_ACK_MAX_RETRIES` times
before giving up and moving to the next queued item - this is what
serializes "wait for the ack before sending the next thing." A node
re-acks a packet it's already handled (its own ack was probably lost)
without re-delivering or re-forwarding it, via the dedup cache in
`mesh_state_msg_is_fresh()`.

Discovery beacons are deliberately not acked - they're meant to be
overheard by everyone in range, and their own periodic re-transmission
already covers loss.

**Extending to end-to-end acks** (source learns the *final* destination
received it, not just the first hop) would mean either the ack itself
gets relayed hop-by-hop back along the reverse path, or a separate
higher-level "delivery receipt" message sent by `dst_id` back through
`mesh_tasks_send_app_data()` once it decrypts and accepts a packet -
neither is implemented here.

## Payload encryption (added on top of the original design)

Payload bytes are encrypted with AES-128-CTR under a single shared
`MESH_NET_KEY`, applied once at the originating node
(`mesh_tasks_send_app_data`) and decrypted once at the final
destination (`forwarding_task`, only when `dst_id == my_id`). Routing
fields (`src_id`, `dst_id`, `next_hop`, `prev_hop`) stay in cleartext,
since relays need them to route.

This keeps payload content out of reach of anyone scanning without the
key, and keeps the forwarding code itself payload-blind by
construction (it never calls decrypt unless it's the final recipient).
It does **not** provide secrecy from another node running this same
firmware, since every board shares one key - that's an inherent
consequence of flashing identical firmware everywhere. Real per-node
secrecy would need pairwise keys or public-key crypto.

## Design notes worth knowing before you extend this

**One radio, one task.** `esp_ble_gap_config_adv_data()` /
`start_advertising()` / `stop_advertising()` are asynchronous and must
be serialized — you can't have two tasks racing to reconfigure the
radio. `ble_task` owns all of that; `discovery_task` and
`forwarding_task` never touch the radio directly, they just drop a
`tx_request_t` on `s_tx_req_q` and `ble_task` drains it, falling back
to its own periodic self-beacon whenever the queue's been idle for
`MESH_ADV_INTERVAL_MS`.

**Data packets carry a `next_hop` field.** BLE advertising is a
broadcast — every node in range hears every packet, not just the one
you meant to relay through. Without `next_hop`, every node with *any*
route to the final destination would try to forward the same packet
independently, causing duplicate storms. `forwarding_task` only acts
on a data packet if it's either the final destination or the named
`next_hop`; everyone else silently ignores it.

**Adv payload budget is tight.** Legacy BLE advertising data is capped
at 31 bytes total, shared with the flags AD structure and the
manufacturer-data AD header. `MESH_PAYLOAD_MAX` is set to 12 bytes to
leave comfortable headroom — raise it cautiously and recount bytes in
`mesh_config.h`'s wire-layout comments if you do.

**Company ID `0xFFFF` is a placeholder.** It's reserved by the
Bluetooth SIG for testing only. Fine for a class project on your own
hardware; swap it (or use Espressif's `0x02E5`) before this goes
anywhere near production or other people's BLE scanners.

**RSSI is noisy in practice.** The RSSI-weighted metric in
`mesh_state.c` uses a single reading per hop with no smoothing, per
the proposal's anticipated-challenges section. If it thrashes between
routes on real hardware, that's the place to add an exponential moving
average.

## Suggested build-up order (mirrors the proposal's methodology)

1. Flash two boards, confirm `discovery_task` logs each other as a
   1-hop route (`mesh_route_print_table()` runs every second via
   `housekeeping_task`).
2. Add a third board out of direct range of one of the first two —
   confirm the 2-hop route appears.
3. Send test traffic with `mesh_tasks_send_app_data()` and watch
   `forwarding_task`'s logs trace the hop-by-hop path.
4. Power off an intermediate board mid-run and confirm routes through
   it age out and, if an alternate physical path exists, get replaced.
