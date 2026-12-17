# Models viam:agibot:g2-ultrasonic and viam:agibot:g2-ultrasonic-camera

One of the ultrasonic radars around the G2's chassis, from the GDK's
`UltrasonicRadar.get_latest_ultrasonic_radar`. G2-Genie has eight, ids 0 to 7. Like the
`viam:ultrasonic` module, configure one component per radar:

- `viam:agibot:g2-ultrasonic` is a `sensor` that reports the radar's distance.
- `viam:agibot:g2-ultrasonic-camera` is a `camera` whose point cloud holds one point, the distance
  out along the camera frame's +z. Give it a frame on the base, pointing where the radar points, and
  obstacle avoidance (for example `viam-labs:avoidance-base`, or the nav stack) can use it as a range
  sensor. With no echo the cloud is empty.

## Where each radar is

AgiBot's navigation perception config on the robot
(`/home/agi/app/bin/navigation/bin/g02/quark_perception_node.yaml`, `us_sensors`) gives each radar's
pose in `base_link`. Its list order, clockwise from the front left, is taken as the GDK id order;
on G2-Genie, ids 0 and 1 both saw a bin just ahead of the chassis, the rest are unchecked. In the
Viam base frame (+y forward, +x right):

| id | Name (AgiBot's) | Position x, y, z (mm) | Faces |
|----|-----------------|-----------------------|-------|
| 0 | front-left (`front_ultrasonic1`) | -124.4, 361.5, 181.7 | forward, 11.5° left |
| 1 | front-right (`front_ultrasonic2`) | 124.4, 361.5, 181.7 | forward, 11.5° right |
| 2 | right-front (`right_ultrasonic1`) | 299.5, 189.0, 182.2 | right, 9.6° forward |
| 3 | right-back (`right_ultrasonic2`) | 299.2, -189.0, 182.0 | right, 9.6° back |
| 4 | back-right (`back_ultrasonic2`) | 147.8, -350.9, 184.8 | back, 9.6° right |
| 5 | back-left (`back_ultrasonic1`) | -147.8, -350.9, 184.8 | back, 9.6° left |
| 6 | left-back (`left_ultrasonic2`) | -299.2, -189.0, 182.0 | left, 9.6° back |
| 7 | left-front (`left_ultrasonic1`) | -299.5, 189.0, 182.2 | left, 9.6° forward |

`g2_fragment_example.json` has a camera with this frame for each. Other G2 variants (`g02h`, `g02s`,
`g02x` in that directory) may place them differently.

## Configuration

Both models take the same attribute:

| Attribute | Type | Required | Description |
|-----------|------|----------|-------------|
| `id`      | int  | Yes      | The radar's id in the GDK, 0 to 7 on G2-Genie |

The camera for radar 0. The frame's orientation vector (`ov_degrees` x, y, z) is the direction the
radar faces in the base frame:

```json
{
  "name": "ultrasonic-front-left",
  "api": "rdk:component:camera",
  "model": "viam:agibot:g2-ultrasonic-camera",
  "attributes": { "id": 0 },
  "frame": {
    "parent": "base",
    "translation": { "x": -124.4, "y": 361.5, "z": 181.7 },
    "orientation": { "type": "ov_degrees", "value": { "x": -0.199, "y": 0.98, "z": 0, "th": 0 } }
  }
}
```

## Readings (sensor)

| Reading    | Meaning |
|------------|---------|
| `distance` | Distance to the nearest object, in meters. `null` when the radar has no echo (the GDK reports 65535 mm) or reports a fault. |
| `fault`    | The radar's fault state; 0 is normal |

## Point cloud (camera)

`GetPointCloud` returns a PCD with the point `(0, 0, distance)` in meters, or no points when the radar
has no echo or reports a fault. The camera has no images.
