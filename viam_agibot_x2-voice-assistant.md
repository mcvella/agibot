# Model viam:agibot:x2-voice-assistant

Switch for AgiBot's voice assistant on the X2 Ultra. The assistant listens for its wake word (with AgiBot's
external microphone, to anything said) and answers through AgiBot's large language model. It is part of AgiBot's
voice agent, which runs on the robot's interaction computer (PC3). The switch sets the agent's run mode through
the AimDK's `SetAgentPropertiesRequest` service:

| Position | Mode         | What the agent does |
|----------|--------------|---------------------|
| 0        | `no_voice`   | Nothing: it is off and captures no audio. |
| 1        | `only_voice` | No voice assistant. It only provides noise-reduced microphone audio (`/agent/process_audio_output`, 16 kHz mono, once someone says the wake word). |
| 2        | `normal`     | The voice assistant and speech recognition are on. This is AgiBot's factory setting. |

`get_number_of_positions` labels each position with its mode.

When the switch is configured, and whenever its configuration changes, it sets `default_mode`: `only_voice` unless
configured, so the robot doesn't answer people while Viam runs it. The agent saves the mode in its own settings,
so it stays after the module stops. To give the robot its assistant back, set the switch to position 2, or
`default_mode` to `normal`.

AgiBot's FAQ restarts the agent after changing its mode. The module can't, because the agent runs on PC3. If the
assistant still answers after the switch turns it off, restart the robot.

`get_position` is the mode the agent last accepted from this switch, since the agent can't report it. Until it has
accepted one, `get_position` fails and says why. The X2 EDU has no voice agent, so there it always fails.

The switch doesn't stop the robot's own announcements, which don't listen to anyone: AgiBot's task manager speaks
safety and fault warnings, and its interaction service announces charging.

## Configuration

```json
{
  "default_mode": "only_voice"
}
```

| Name           | Type   | Inclusion | Description |
|----------------|--------|-----------|-------------|
| `default_mode` | string | Optional  | The mode to set when the switch is configured: `no_voice`, `only_voice` (default) or `normal`. |
