# Messages - Typed Data Structures for Module Communication

This package defines the message types exchanged between Modules through
`In[T]` and `Out[T]` ports. Each module specifies its port types explicitly;
messages provide structured, validated data containers.

## Ownership

`runtime.msgs` is the canonical package for in-process Python module message
contracts. `src/message` is the wire-contract registry for cross-process typed
DDS topics, including the matching IDL, Python, and Rust type bindings.

Messages describe data. They do not choose whether data moves by local callback,
SHM, LCM, DDS, or a future protobuf envelope.

## Wire Format Rule

Keep Python module ports typed with these message classes. Serialization is an
adapter concern:

- In-process module graph: pass the Python objects directly.
- Dictionary payload checks consume the payload directly; there is no generic
  message envelope or separate envelope schema to maintain.
- Recording/replay tools use MCAP and do not define a second message model.
- DDS product topics: use `src/message/topics.py` and native Rust topic
  contracts from `src/kernels/transport/zenoh_bus/src/generated/topics.rs`.
- Native DDS payload conversion: use `runtime.endpoints.dds.adapters`; Module
  implementations must not duplicate field-by-field wire decoding.
- Protobuf: add only for a real non-Python/non-DDS boundary that needs generated
  language bindings.

## Files

- `geometry.py` - Pose, Transform, Twist, Point, Quaternion, and Vector3 message
  types for spatial data exchange.
- `map.py` - Map data-plane messages such as `MapCloudFrame` for full,
  keyframe, and incremental map-cloud updates.
- `nav.py` - Navigation messages: Path, Waypoint, GoalStatus, OccupancyGrid, and
  MapMetaData for planning and control.
- `sensor.py` - Sensor data messages: Image, PointCloud2, Imu, LaserScan,
  CompressedImage, and the decoded Livox frame shared by real and sim sources.
- `semantic.py` - Semantic messages: Detection, SceneGraph, ObjectLabel, and
  SemanticClass for perception output.
- `scene.py` - Scene graph messages: SceneNode, Relationship, Room, and Topology
  for spatial-semantic hybrid maps.
- `gnss.py` - GNSS messages: GpsFix, UtmPose, and NavSatFix for outdoor global
  positioning.
