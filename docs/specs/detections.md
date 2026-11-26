# Object detections specification

What `object_detector` publishes on `~/detections`, for its consumers (RViz, and a SLAM or tracking
back end). How the node works, its parameters and its debug outputs are in
[object_detector.md](../guides/object_detector.md).

Everything is published with the **cloud's header**: frame `zed_x_front` (the adapter's
`output_frame`) and the cloud stamp. A detection is what the sensor saw at that instant. It is not
a world estimate, so a SLAM back end gets observations relative to the robot without the current
pose estimate baked in. RViz places them with TF.

## `~/detections`: `vision_msgs/Detection3DArray` (the detection list)

`Detection3DArray` is the standard ROS message for 3D detections and needs no custom types.
It lists static and moving objects alike: **a landmark or SLAM back end must ignore the
[dynamic classes](cloud_in.md#dynamic-classes)** (`person`), because they move.
It carries a per-detection class, score, pose **with covariance**, and a box. Each `Detection3D`:

| Field | Content |
|---|---|
| `header` | cloud header |
| `id` | `""`: no tracking yet; data association is the tracker's / SLAM's job |
| `results[0].hypothesis.class_id` | class name from the cloud's `categories` (`tree`, `grapevine`, `person`, …) |
| `results[0].hypothesis.score` | mean class score of the cluster's points. 1.0 with ground-truth labels; the mean bin confidence with the adapter's `confidence_topic` encoding |
| `results[0].pose.pose.position` | **cluster centroid** (mean of the downsampled points): the point to use as the object's position |
| `results[0].pose.pose.orientation` | box orientation |
| `results[0].pose.covariance` | 6×6 row-major. The xyz block is the **spread** of the cluster's points (population covariance), rotated into the sensor frame. It describes the object's extent, not sensor noise; a back end should combine it with its own measurement model. The rotation block is 0. |
| `bbox.center` | box centre and orientation: yaw about **world up**, expressed in the sensor frame |
| `bbox.size` | full side lengths; `size.x ≥ size.y`, so the box x axis is the long horizontal side |

Box convention: the same as spark_dsg / the farm DSG RAABB (centre, dimensions, yaw about z). To
get the world box, apply the sensor pose: `world_T_sensor · bbox.center`. The box's z axis is then
world z, and its yaw is `atan2(R[1,0], R[0,0])` of the result.
