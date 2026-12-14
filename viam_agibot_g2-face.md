# Model viam:agibot:g2-face

Generic component for the G2's face screen. Send it text, an image, a set of images or a video through
`DoCommand`, and it turns that into a video and loops it on the face.

The face screen isn't connected to the G2's main computer. AgiBot's interaction computer, the "speech box"
(`10.42.0.111` inside the robot), drives it with `mpv`. So this model must run on the speech box: install
viam-server there as its own part (for example `G2-Genie-speech`) and add the module and this component to that
part. The component renders videos with Pillow and ffmpeg on the speech box and tells mpv to loop them, the same
way AgiBot's own `Interaction.play_video` does.

The screen is 2670x1200. Anything you send is scaled to fit and centered on a black background.

## Configuration

No attributes.

```json
{}
```

## DoCommand

Send one of these. Each one replaces what the face shows and loops until something else is shown. The answer is
`{"playing": "<file on the speech box>", "kind": "..."}`.

| Command | What it shows |
|---------|---------------|
| `{"text": "Hello!"}` | Text, as big as fits in up to three lines. Text too long for that scrolls right to left. Optional `color` and `background`, such as `"white"` or `"#00ff88"`. |
| `{"image": "<base64>"}` | One image (PNG, JPEG or anything Pillow reads). A `data:` URL works too. Optional `background`. |
| `{"images": ["<base64>", ...], "seconds_per_image": 3}` | A slideshow, each image held for `seconds_per_image` (default 3). |
| `{"video": "<base64 mp4>"}` | A video file you made yourself. Best at 2670x1200 H.264. |
| `{"file": "/path/on/speech/box.mp4"}` | A video already on the speech box. |
| `{"logo": true}` | The Viam logo dancing, then scrolling. |
| `{"reset": true}` | AgiBot's own face again (`/dev/shm/boot_video.mp4`), and stops keeping a face (see below). |
| `{"status": true}` | What's playing now (`path`, `time_pos`, `duration`, `loop_file`), `rendering`: what is still being rendered, if anything, and `kept` / `keeping_paused` (see below). |

Add `"keep": false` to any of the shows to show it once without keeping it (see [Keeping the face on screen](#keeping-the-face-on-screen)).

Rendered videos are kept in the module's data directory (the newest five), so showing the same thing again starts
right away. Text and images render in about a second and the answer comes once they play. Scrolling text and the
logo move every frame, so they render at half size (mpv scales them up) in the background: the answer comes at once
as `{"rendering": true, "kind": "...", "file": "..."}`, and the video plays when it's ready (on the speech box, about 20 seconds for the logo and 35 for a
long sentence), unless something else was shown in the meantime. `{"status": true}` says what is still rendering.

## Keeping the face on screen

AgiBot's own software plays its videos on the same player: a charging animation when the robot is plugged in,
low power, listening, speaking and so on. After each one it goes back to its idle face (`default.mp4`), and after
a restart of its player, to its boot face. The component watches the player and, when AgiBot goes back to its idle
or boot face, shows the face you chose again. AgiBot's own states still show first: plugging in plays the charging
animation for about five seconds, then your face comes back.

- Every show keeps its face, and the choice is saved, so it comes back after a restart of the module or the robot.
- `"keep": false` on any show (for example `{"text": "Back in 5 minutes", "keep": false}`) shows it once; the kept
  face comes back the next time AgiBot goes back to its idle face.
- `{"reset": true}` stops keeping a face and leaves the face to AgiBot's software.
- If AgiBot's software puts its own face back more than five times in a minute, the component leaves it for five
  minutes rather than fight it. Showing a face again starts keeping it again.
- `{"status": true}` also answers `kept` (the face being kept, or `null`) and `keeping_paused`.

The component holds one connection to mpv and is told about each change (`observe_property`); it does not poll.
