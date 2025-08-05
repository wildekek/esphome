# CANBus Packet Transport with Extended ID Support

This component extends ESPHome's packet transport system to work over CAN bus networks with optimized extended CAN ID usage for efficient packet fragmentation.

## Extended CAN ID Layout

The component uses 29-bit extended CAN IDs to encode packet fragmentation information:

```
Bits 28-20 (9 bits): Base Transport ID (up to 512 unique transports)
Bits 19-12 (8 bits): Fragment Sequence Number (up to 256 fragments)
Bits 11-8  (4 bits): Packet Type & Flags
  - Bit 11: START flag (first fragment)
  - Bit 10: END flag (last fragment)
  - Bit 9:  SINGLE flag (single-frame packet)
  - Bit 8:  Reserved for future use
Bits 7-0   (8 bits): Session/Rolling ID (for packet grouping)
```

## Benefits over Standard Implementation

1. **Full Payload Utilization**: 8 bytes per CAN frame vs 6 bytes (no in-payload headers)
2. **Better Debugging**: Fragment information visible in CAN traces
3. **Natural Ordering**: CAN bus arbitration automatically orders fragments
4. **Session Tracking**: Built-in packet separation and loss detection
5. **Scalability**: Supports up to 2048 byte packets (256 fragments × 8 bytes)

## Configuration

```yaml
canbus:
  - platform: esp32_can
    id: my_canbus
    rx_pin: GPIO21
    tx_pin: GPIO22
    can_id: 0x123
    bit_rate: 250KBPS

packet_transport:
  platform: canbus
  canbus_id: my_canbus
  can_id: 0x01234567  # Extended ID - base transport ID extracted from upper bits
  use_extended_id: true
  update_interval: 10s
  # ... standard packet transport options
```

## CAN ID Examples

- Base Transport ID 0x048 (from 0x01234567):
  - Single packet: 0x09000200 (START|SINGLE flags, session 0x00)
  - First fragment: 0x09000800 (START flag, seq 0, session 0x00)
  - Second fragment: 0x09001000 (seq 1, session 0x00)
  - Last fragment: 0x09002400 (END flag, seq 2, session 0x00)

## Backward Compatibility

The component automatically detects standard vs extended ID usage:
- Standard IDs (≤ 0x7FF): Use lower 9 bits as base transport ID
- Extended IDs: Extract base transport ID from upper 9 bits

This allows seamless integration with existing CAN networks while providing optimization benefits when extended IDs are available.
