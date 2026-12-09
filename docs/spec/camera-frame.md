# Camera-frame sensor specification

A camera-frame sensor returns several images of one capture together: colour, depth and segmentation of the same moment and pose. Its implementation may draw a world of its own (lens, exposure, weather, materials), so the host passes the moving objects of the step with the truth.

Interface: `ICameraFrameSensorAdapter` in [camera_frame_sensor_adapter.hpp](../../include/hakoniwa/sensor_adapter/camera_frame_sensor_adapter.hpp). The single-image cameras ([RGB camera](rgb-camera.md), [depth camera](depth-camera.md)) are unchanged. They remain the simpler choice when one kind of image is enough.

The common rules apply as written in the [common specification](README.md): time and sample period (RIS-COM-050 to 080), random numbers and reset (RIS-COM-090 to 110), configuration errors and log columns (RIS-COM-180, 190). RIS-COM-040 applies. RIS-COM-030 does not: a camera-frame adapter may use a graphics API and a rendering world of its own (RIS-CFR-080).

| ID | Requirement |
|---|---|
| RIS-CFR-010 | The configuration chooses which images the sensor produces, as `RenderOutput` bits (1 colour, 2 depth, 4 segmentation). Asking for an image the adapter cannot produce (not in `capabilities().outputs`) makes creation fail (nullptr and an error string) |
| RIS-CFR-020 | A capture gives one `CameraFrame` per camera of the rig. A frame's `outputs` is the configured set. The images in it are filled; the others are empty (data nullptr, `updated` false) |
| RIS-CFR-030 | All images of all frames of one capture show the physics state of the capture step and have its sample time. On steps without a capture, every image has `updated` false and keeps its last data and sample time (RIS-COM-080) |
| RIS-CFR-040 | The rig has 1..N cameras, with the same camera-pose convention as the RGB camera (RIS-RGB-060): each camera's pose in the rig is composed with the rig pose of the step. More cameras than `capabilities().max_cameras` makes creation fail |
| RIS-CFR-050 | Images: colour as `RgbImage` (rgb8, width × 3 bytes per row, rows from the top). Depth as `DepthImage` (float metres, `depth_type` planar or perspective, REP 117 ±inf). Segmentation as `SegmentationImage` (int32 per pixel, rows from the top, −1 where nothing is drawn). `label` says whether the values are object ids or class ids. The adapter owns the arrays. They stay valid until its next `step` |
| RIS-CFR-060 | Each image carries the `CameraInfo` of its camera. A camera with lens distortion or a non-pinhole projection gives its model in `distortion_model` and `d`. `sensor_to_optical` is the value fixed by the interface. Images of one camera have the same `CameraInfo` when they have the same size |
| RIS-CFR-070 | `CameraSceneTruth` carries the moving objects and joint positions of the step (world NWU, objects as in `SensorPoseTruth`). The arrays belong to the host and are valid during `step` only. The adapter copies what it keeps. The vehicle that carries the camera is not among the objects. An adapter with `scene_objects` false ignores the objects, and one with `scene_joints` false ignores the joints. An object whose `model` the implementation does not know is never dropped silently: `step` fails with an error naming it, or the adapter counts it in a log column, as the implementation documents |
| RIS-CFR-080 | The adapter measures the world through the scene truth, its own rendering world, and the host parts it declares (`requires_ray_caster`, `requires_renderer`). If the host does not pass a declared part, creation fails (RIS-COM-040) |
| RIS-CFR-090 | Noise uses a separate random stream per camera and per image kind (derived as in RIS-COM-090 from the seed, the vehicle, the sensor, the camera name and the image kind). The same seed, configuration and truth give the same images in one implementation (`deterministic_with_seed`) |
| RIS-CFR-100 | Different instances may run on different threads only when `thread_safe_across_instances` is true. Handing work to a thread that owns a graphics context is the implementation's business. Through the external sensor plugin, it uses `needs_main_thread` and `main_thread_poll` |

## Configuration

One JSON file, as for the other sensors. `type` is `camera_frame`, `update_rate` follows RIS-COM-060, and `outputs` lists the images. Everything else (camera model, lens, exposure, weather, the model catalogue for the scene objects) belongs to the implementation, which documents its own items. The JSON Schema entry is added with the first implementation.

```json
{
  "type": "camera_frame",
  "update_rate": 25,
  "outputs": ["rgb", "depth", "segmentation"]
}
```

## Not covered yet

- Ground-truth images beyond segmentation (instances, boxes, optical and scene flow, surface normals).
- A delivery delay between the capture step and the step that publishes the images.
- Obtaining a camera-frame adapter from an implementation descriptor (`SensorAdapterImplementation`) and the external sensor plugin kind name.
