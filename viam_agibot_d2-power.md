# Model viam:agibot:d2-power

Viam `power_sensor` for the D2 Max's battery, from the robot's state snapshot
(`/aima/control_center/robot_state_json`, once a second).

| Method        | Source |
|---------------|--------|
| `get_voltage` | Battery voltage (V) |
| `get_current` | Current drawn from the battery (A). The robot reports charging as positive; this flips it so discharge is positive, like the G2 and X2 |
| `get_power`   | Voltage times current (W) |
| `GetBatteryPercent` | Remaining capacity (%) and whether a charger (dock or cable) is connected. Shown on the app's power sensor card. |

The robot has up to three packs and reports a total for them. Where the total is missing or zero, the
first pack in place stands in for it, as in AgiBot's own SDK.

The snapshot repeats the last value it had from each source, so a battery reading can be stale without
looking it.

## Readings

`get_readings` also reports `battery_percent`, `charging`, `charge_input` (`CHARGE_INPUT_STATE_NONE`,
`_PILE_ONLY`, `_WIRED_ONLY` or `_BOTH`), `battery_remaining_mah`, `battery_temperature_c`, and `packs`:
each pack's percent, volts, amps, temperature and whether it is in place.

## Configuration

```json
{}
```

## DoCommand

`{"command": "raw"}` returns the battery and charger parts of the snapshot as the robot sends them.
