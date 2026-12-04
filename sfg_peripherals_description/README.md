# SFG Peripherals Description

## Mesh orientation

The meshes are glTF (`.glb`) files. The source CAD models are Z-up, but glTF defines the Y axis as up, so the export rotates each model into Y-up. ROS uses Z up, so without a correction every mesh would appear lying on its side.

Every `<visual>` therefore applies a 90° roll:

```xml
<origin xyz="0 0 0" rpy="${0.5 * pi} 0 0" />
```

This makes each link frame coincide with the origin of the CAD model the mesh was exported from. Transforms measured in the CAD tool between frames of these models can then be used as joint origins without conversion.
