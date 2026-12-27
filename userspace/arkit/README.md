# Hands for apps

`arkitd.m` stands in for Apple's `arkitd`, which cannot run on the puck (it waits for camera hardware that is not there). It uses the server classes
of Apple's own ARKitDaemon.framework, so apps use ARKitSession and HandTrackingProvider as on any device.

- The hand tracker (`../hands`) finds the joints, `../glassesd` puts them in the room and writes them to `handspace.h`'s memory, `arkitd.m`
  hands them to each app that asked and was allowed: 90 updates a second, moved on between the tracker's results.
- visionOS asks its own question before an app gets hands. An app gets them only while it has an ImmersiveSpace open.
- An app's origin is where visionOS puts its space: at the wearer's feet when it opens, and anew when they recenter. backboardd's library
  (UniXNU-axrpuck, `xr/AxrpuckOrigin.h`) reads it there, and it comes along with the joints.
- `arhand.h` turns our joints (OpenXR's order and axes) into ARKit's.
- `answer.h`: all other services say that they are absent, but answer every question. Clients wait forever for a missing answer.

Not there: world tracking (the head's pose for apps, anchors), planes, meshes, and the withdrawal of data from apps in the background.

`build.sh` builds and tests it; `probe/` is a small app that shows what ARKit gives. The hand tracker's made-up hand
(`../hands/build.sh madeup`) tests it all without anyone wearing the glasses.
