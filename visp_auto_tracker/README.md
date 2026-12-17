# visp_auto_tracker


visp_auto_tracker wraps model-based trackers provided by ViSP visual 
servoing library into a ROS package. The tracked object should have a 
QRcode, Flash code or April tag pattern. Based on the pattern, the object is 
automaticaly detected. The detection allows then to initialise the 
model-based trackers. When lost of tracking achieves a new detection 
is performed that will be used to re-initialize the tracker.

This computer vision algorithm computes the pose (i.e. position and
orientation) of an object in an image. It is fast enough to allow
object online tracking using a camera.

This package is composed of one node called 'visp_auto_tracker'. The 
node tries first to detect the QRcode, the Flash or the April tag code associated to 
the object. Once the detection is performed, the node tracks the object. 
When a lost of tracking occurs the node tries to detect once again the 
object and then restart a tracking.

The viewer comming with visp_tracker package can be used to monitor the 
tracking result.

* [Project webpage on ros.org: tutorial and API reference] [ros-homepage]
* [Project webpage: source code download, bug report] [github-homepage]


## Setup

This package contains submodules. It can be compiled like any other ROS package using `catkin_make`. 

### Prerequisities

visp_auto_tracker depends on visp_bridge and visp_tracker packages available from <https://github.com/lagadic/vision_visp> (indigo-devel branches).

visp_auto_tracker depends also on libdmtx-dev and libzbar-dev system dependencies. To install them run:

	$ sudo apt-get install libdmtx-dev libzbar-dev

### How to get and build visp_tracker 

Supposed you have a catkin work space just run:

	$ cd ~/catkin_ws/src 
	$ git clone -b indigo-devel https://github.com/lagadic/vision_visp.git
	$ cd ..
	$ catkin_make --pkg visp_auto_tracker

## Documentation

The documentation is available on the project [ROS homepage]
[ros-homepage].

For more information, refer to the [ROS tutorial]
[ros-tutorial-building-pkg].

[github-homepage]: https://github.com/lagadic/visp_auto_tracker
[ros-homepage]: http://www.ros.org/wiki/visp_auto_tracker
[ros-tutorial-building-pkg]: http://www.ros.org/wiki/ROS/Tutorials/BuildingPackages "Building a ROS Package"

## Overview

This package wraps an automated pattern barcode based tracker using
[ViSP](https://visp.inria.fr) library. The tracker estimates the pattern
position and orientation with respect to the camera. It requires the
pattern 3d model and a configuration file.

The algorithm allows first to detect automatically the barcode using one
of the following detectors:

- QR-code detection
- flashcode detection

Then from the location of the 4 barcode corners it computes an initial
pose using a PnP algorithm. This pose allows to initialize the model
based tracker that is dedicated to track the two squares defining the
black area arround the barcode. For the tracking we use an hybrid
approach that considers moving-edges and keypoint features that are
mainly located on the barcode. Finally, the tracker is also able to
detect loss of tracking and recover from it entering in a new barcode
detection and localization stage.

The package is composed of one node called `visp_auto_tracker`. This
node tries to track the object as fast as possible. The viewer coming
with [visp_tracker](https://index.ros.org/p/visp_tracker) package can be
used to monitor the tracking result.

The next video shows how to track a specific pattern textured with a
QRcode. ViSP model-based tracker detects when it fails and recover the
object position thanks to QRcode detection.

[Youtube](https://www.youtube.com/watch?v=_dFF0_vWRcA)

## Reference

- [A.I. Comport, E. Marchand, M. Pressigout, F. Chaumette. Real-time markerless tracking for augmented reality: the virtual visual servoing framework. IEEE Trans. on Visualization and Computer Graphics, 12(4):615-628, July 2006](http://www.irisa.fr/lagadic/publi/publi/Comport06b-eng.html)
- [E. Marchand, H. Uchiyama, F. Spindler. Pose estimation for augmented reality: a hands-on survey. IEEE Trans. on Visualization and Computer Graphics, 2016](http://www.irisa.fr/lagadic/publi/publi/Marchand16a-eng.html)

## Calibration Requirements

Currently the visp_auto_tracker
package requires calibration information from a camera_info topic. To
this end
[visp_camera_calibration](https://index.ros.org/p/visp_camera_calibration)
package can be used.

## Features

The package purpose is to provide the 3D pose of an object in a sequence
of images. The object has to be textured with a pattern on one face. The
pattern has to be included into a white box, itself included in a black
box.

This is an example of a valid QR-code pattern that can be downloaded
[here](https://github.com/lagadic/vision_visp/releases/download/vision_visp-0.5.0/template-qr-code.pdf).

![attachment:template-qr-code-small.png](doc/template-qr-code-small.png)

This is an example of a valid flash-code pattern that can be downloaded
[here](https://github.com/lagadic/vision_visp/releases/download/vision_visp-0.5.0/template-flash-code.pdf).

![attachment:template-flash-code-small.png](doc/template-flash-code-small.png)

## Installation

visp_auto_tracker is part of
[vision_visp](https://index.ros.org/p/vision_visp) stack.

- To install visp_auto_tracker package
  run 

```
sudo apt-get install ros-$ROS_DISTRO-visp-auto-tracker
```



<!-- -->

- Or to install the complete stack run 

```
sudo apt-get install ros-$ROS_DISTRO-vision-visp
```



## Examples

You can run visp_auto_tracker on a
pre-recorded bag file that comes with the package, or on a live video
from a camera.

### Pre-recorded example

To run visp_auto_tracker on a
pre-recorded image sequence, just run:



```
roslaunch launch/tutorial.launch
```

 The pattern used in this example can be
downloaded
[here](http://cloud.github.com/downloads/lagadic/visp_auto_tracker/QRPattern.png).

### Live video examples

You have a ready-to-use roslaunch file in
`launch/tracklive_firewire.launch`. This works with a firewire (1394)
camera. If you have an usb camera (like a webcam) you can use
`launch/tracklive_usb.launch` launch file.

You can launch with the following command line:



```
roslaunch launch/tracklive_firewire.launch
```



## Config file

visp_auto_tracker centralises most of
its parameters inside a configuration file following the
[boost::program_options](http://www.boost.org/doc/libs/1_52_0/doc/html/program_options.html)
default format.

The basic configuration file would look like this:



```
#set the detector type: "zbar" to detect QR code, "dmtx" to detect flashcode
detector-type= zbar
#enable recovery mode when the tracker fails
ad-hoc-recovery= 1

#point 1
flashcode-coordinates= -0.024
flashcode-coordinates= -0.024
flashcode-coordinates= 0.000
#point 2
flashcode-coordinates= 0.024
flashcode-coordinates= -0.024
flashcode-coordinates= 0.000
#point 3
flashcode-coordinates= 0.024
flashcode-coordinates= 0.024
flashcode-coordinates= 0.000
#point 4
flashcode-coordinates= -0.024
flashcode-coordinates= 0.024
flashcode-coordinates= 0.000

#point 1
inner-coordinates= -0.038
inner-coordinates= -0.038
inner-coordinates= 0.000
#point 2
inner-coordinates= 0.038
inner-coordinates= -0.038
inner-coordinates= 0.000
#point 3
inner-coordinates= 0.038
inner-coordinates= 0.038
inner-coordinates= 0.000
#point 4
inner-coordinates= -0.038
inner-coordinates= 0.038
inner-coordinates= 0.000

#point 1
outer-coordinates= -0.0765
outer-coordinates= -0.0765
outer-coordinates= 0.000
#point 2
outer-coordinates= 0.0765
outer-coordinates= -0.0765
outer-coordinates= 0.000
#point 3
outer-coordinates= 0.0765
outer-coordinates= 0.0765
outer-coordinates= 0.000
#point 4
outer-coordinates= -0.0765
outer-coordinates= 0.0765
outer-coordinates= 0.000
```



### Common parameters

#### detector-type

The following detectors are supported

- `detector-type= zbar`: uses libzbar to detect QRcodes
- `detector-type= dmtx`: uses libdmtx to detect flashcodes

#### flashcode-coordinates

3D-coordinates in meters of the box delimiting the pattern (QRcode or
flashcode).

#### inner-coordinates

3D-coordinates in meters of the white box containing the pattern.

#### outer-coordinates

3D-coordinates in meters of the black box containing the pattern.

#### ad-hoc-recovery

When set (`tracker-type= 1`) this parameter activates the tracking
lost detection and recovery using `flashcode-coordinates`,
`inner-coordinates` and `outer-coordinates` point coordinates.

## Tracker states

The tracker is a state machine whose states vary during the tracking
process. The process includes tracking, loss and recovery. These are the
states used:

- Waiting For Input (id: 0) : Not detecting any pattern, just recieving
  images

<!-- -->

- Detect Flashcode (id: 1) : Pattern detected.

<!-- -->

- Detect Model (id: 2) : Model successfully initialized (from wrl & xml
  files).

<!-- -->

- Track Model (id: 3) : Tracking model.

<!-- -->

- Re Detect Flashcode (id: 4) : Detecting pattern in a small region
  around where the pattern was last seen.

<!-- -->

- Detect Flash code (id: 5) : Detecting pattern in a the whole frame.

## Viewer

When you track a model, you probably want a visual feedback. You can get
one by connecting rviz to the outputed `/object_position` topic.
visp_auto_tracker does not have a
dedicated viewer. It can use the viewer provided with
[visp_tracker](https://index.ros.org/p/visp_tracker) package,
specifically `visp_tracker/visp_tracker_viewer` node.

Without connecting another node, you can also open a debug graphical
output directly from the `visp_auto_tracker` node by setting the
`debug_display` parameter.

The following figure shows the debug output (left) next to the external
[visp_tracker](https://index.ros.org/p/visp_tracker)/viewer (right) in
the case of the hybrid model-based tracker with QR-code initialisation:

![attachment:tracker_viewer-small.png](doc/tracker_viewer-small.png)

## Nodes

### visp_auto_tracker

Subscribes to a camera and publishes pose.

#### Subscribed Topics

- `image_raw`
  ([sensor_msgs/msg/Image](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/Image.html)):
  The image topic. Should be remapped to the name of the real image
  topic.
- `camera_info`
  ([sensor_msgs/msg/CameraInfo](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/CameraInfo.html)):
  The camera parameters.

#### Published Topics

- `object_position`
  ([geometry_msgs/msg/PoseStamped](https://docs.ros.org/en/rolling/p/geometry_msgs/msg/PoseStamped.html)):
  3D pose of the model.
- `object_position_covariance`
  ([geometry_msgs/msg/PoseWithCovarianceStamped](https://docs.ros.org/en/rolling/p/geometry_msgs/msg/PoseWithCovarianceStamped.html)):
  3D pose of the model. The covariance part is unused
- `status`
  ([std_msgs/msg/Int8](https://docs.ros.org/en/rolling/p/std_msgs/msg/Int8.html)):
  Status of the automatic tracker. See tracker states for more
  information.
- `moving_edge_sites`
  ([visp_tracker/msg/MovingEdgeSites](https://docs.ros.org/en/rolling/p/visp_tracker/msg/MovingEdgeSites.html)):
  Moving edge sites information (stamped). For debugging/monitoring
  purpose.
- `klt_points_positions`
  ([visp_tracker/msg/KltPoints](https://docs.ros.org/en/rolling/p/visp_tracker/msg/KltPoints.html)):
  Position and id of the keypoints (stamped). For debugging/monitoring
  purpose.

#### Parameters

- `model_path` (`string`): path to where the models are stored.
- `model_name` (`string`): model name. Name of the cfg, wrl and xml
  files. If model_path is /path/ and model_name is model then
  /path/model.wrl, /path/model.xml and /path/model.cfg will be loaded.
  The content of the cfg file is described in "Config file" section.
- `debug_display` (`boolean`): display debug information about tracking

## Report a bug

Use !GitHub to
[report a bug or submit an enhancement](https://github.com/lagadic/vision_visp/issues).
